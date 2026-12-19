/*
 * EfeDeadline I/O Scheduler
 * Flash/eMMC optimized, EfeThermal & EfeGOV aware, NAND wear-reducing scheduler.
 * Based on Jens Axboe's deadline-iosched.
 */
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/blkdev.h>
#include <linux/elevator.h>
#include <linux/bio.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/init.h>
#include <linux/compiler.h>
#include <linux/rbtree.h>
#include <linux/atomic.h>

/* EfeThermal & EfeGOV Atomic Bridge (fallback defaults if exported elsewhere) */
atomic_t efe_thermal_io_level = ATOMIC_INIT(0);
EXPORT_SYMBOL(efe_thermal_io_level);

atomic_t efe_cpu_load_index = ATOMIC_INIT(0);
EXPORT_SYMBOL(efe_cpu_load_index);

/* eMMC & NAND Wear-Protection Defaults */
static const int read_expire = HZ / 8;		/* 125 ms: Ultra-low read latency */
static const int write_expire = 8 * HZ;		/* 8000 ms: Coalesce writes to extend eMMC life */
static const int writes_starved = 4;		/* Prioritize reads over writes */
static const int fifo_batch = 12;		/* Optimal sequential burst for eMMC 5.0 */

struct efedeadline_data {
	struct rb_root sort_list[2];
	struct list_head fifo_list[2];

	struct request *next_rq[2];
	unsigned int batching;
	unsigned int starved;

	int fifo_expire[2];
	int fifo_batch;
	int writes_starved;
	int thermal_throttle;
	int cpu_aware;
};

static inline struct rb_root *
efedeadline_rb_root(struct efedeadline_data *dd, struct request *rq)
{
	return &dd->sort_list[rq_data_dir(rq)];
}

static inline struct request *
efedeadline_latter_request(struct request *rq)
{
	struct rb_node *node = rb_next(&rq->rb_node);

	return node ? rb_entry_rq(node) : NULL;
}

static void
efedeadline_add_rq_rb(struct efedeadline_data *dd, struct request *rq)
{
	elv_rb_add(efedeadline_rb_root(dd, rq), rq);
}

static inline void
efedeadline_del_rq_rb(struct efedeadline_data *dd, struct request *rq)
{
	const int data_dir = rq_data_dir(rq);

	if (dd->next_rq[data_dir] == rq)
		dd->next_rq[data_dir] = efedeadline_latter_request(rq);

	elv_rb_del(efedeadline_rb_root(dd, rq), rq);
}

static void
efedeadline_add_request(struct request_queue *q, struct request *rq)
{
	struct efedeadline_data *dd = q->elevator->elevator_data;
	const int data_dir = rq_data_dir(rq);

	efedeadline_add_rq_rb(dd, rq);

	/* Sync requests (UI, app launch) get immediate front-of-line priority */
	if (data_dir == READ && (rq->cmd_flags & REQ_SYNC)) {
		rq_set_fifo_time(rq, jiffies);
		list_add(&rq->queuelist, &dd->fifo_list[READ]);
	} else {
		rq_set_fifo_time(rq, jiffies + dd->fifo_expire[data_dir]);
		list_add_tail(&rq->queuelist, &dd->fifo_list[data_dir]);
	}
}

static void
efedeadline_remove_request(struct request_queue *q, struct request *rq)
{
	struct efedeadline_data *dd = q->elevator->elevator_data;

	rq_fifo_clear(rq);
	efedeadline_del_rq_rb(dd, rq);
}

static void
efedeadline_merged_requests(struct request_queue *q, struct request *req,
			    struct request *next)
{
	if (!list_empty(&req->queuelist) && !list_empty(&next->queuelist)) {
		if (time_before(rq_fifo_time(next), rq_fifo_time(req))) {
			list_move(&req->queuelist, &next->queuelist);
			rq_set_fifo_time(req, rq_fifo_time(next));
		}
	}

	efedeadline_remove_request(q, next);
}

static inline void
efedeadline_move_to_dispatch(struct efedeadline_data *dd, struct request *rq)
{
	struct request_queue *q = rq->q;

	efedeadline_remove_request(q, rq);
	elv_dispatch_add_tail(q, rq);
}

static void
efedeadline_move_request(struct efedeadline_data *dd, struct request *rq)
{
	const int data_dir = rq_data_dir(rq);

	dd->next_rq[READ] = NULL;
	dd->next_rq[WRITE] = NULL;
	dd->next_rq[data_dir] = efedeadline_latter_request(rq);

	efedeadline_move_to_dispatch(dd, rq);
}

static inline int
efedeadline_check_fifo(struct efedeadline_data *dd, int ddir)
{
	struct request *rq = rq_entry_fifo(dd->fifo_list[ddir].next);

	return time_after_eq(jiffies, rq_fifo_time(rq)) ? 1 : 0;
}

static int
efedeadline_dispatch_requests(struct request_queue *q, int force)
{
	struct efedeadline_data *dd = q->elevator->elevator_data;
	const int reads = !list_empty(&dd->fifo_list[READ]);
	const int writes = !list_empty(&dd->fifo_list[WRITE]);
	struct request *rq;
	int data_dir;
	int eff_batch = dd->fifo_batch;
	int eff_starved = dd->writes_starved;
	int therm_lvl = dd->thermal_throttle ? atomic_read(&efe_thermal_io_level) : 0;
	int cpu_load = dd->cpu_aware ? atomic_read(&efe_cpu_load_index) : 0;

	/* Dynamic scaling via EfeThermal & EfeGOV */
	if (therm_lvl >= 2) {
		/* High SoC temp (>75C): Brake writes to protect eMMC & cool down */
		eff_batch = 2;
		eff_starved = 24;
	} else if (therm_lvl == 1) {
		/* Warm SoC (65-75C): Moderate write pacing */
		eff_batch = 4;
		eff_starved = 12;
	} else if (cpu_load >= 60) {
		/* Heavy CPU / App launch: Fast small batches, prioritize reads */
		eff_batch = 4;
		eff_starved = 8;
	}

	if (dd->next_rq[WRITE])
		rq = dd->next_rq[WRITE];
	else
		rq = dd->next_rq[READ];

	if (rq && dd->batching < eff_batch)
		goto dispatch_request;

	if (reads) {
		BUG_ON(RB_EMPTY_ROOT(&dd->sort_list[READ]));

		if (writes && (dd->starved++ >= eff_starved))
			goto dispatch_writes;

		data_dir = READ;
		goto dispatch_find_request;
	}

	if (writes) {
dispatch_writes:
		BUG_ON(RB_EMPTY_ROOT(&dd->sort_list[WRITE]));

		dd->starved = 0;
		data_dir = WRITE;
		goto dispatch_find_request;
	}

	return 0;

dispatch_find_request:
	if (efedeadline_check_fifo(dd, data_dir) || !dd->next_rq[data_dir])
		rq = rq_entry_fifo(dd->fifo_list[data_dir].next);
	else
		rq = dd->next_rq[data_dir];

	dd->batching = 0;

dispatch_request:
	dd->batching++;
	efedeadline_move_request(dd, rq);

	return 1;
}

static void efedeadline_exit_queue(struct elevator_queue *e)
{
	struct efedeadline_data *dd = e->elevator_data;

	BUG_ON(!list_empty(&dd->fifo_list[READ]));
	BUG_ON(!list_empty(&dd->fifo_list[WRITE]));

	kfree(dd);
}

static void *efedeadline_init_queue(struct request_queue *q)
{
	struct efedeadline_data *dd;

	dd = kmalloc_node(sizeof(*dd), GFP_KERNEL | __GFP_ZERO, q->node);
	if (!dd)
		return NULL;

	INIT_LIST_HEAD(&dd->fifo_list[READ]);
	INIT_LIST_HEAD(&dd->fifo_list[WRITE]);
	dd->sort_list[READ] = RB_ROOT;
	dd->sort_list[WRITE] = RB_ROOT;
	dd->fifo_expire[READ] = read_expire;
	dd->fifo_expire[WRITE] = write_expire;
	dd->writes_starved = writes_starved;
	dd->fifo_batch = fifo_batch;
	dd->thermal_throttle = 1;
	dd->cpu_aware = 1;
	return dd;
}

/* Sysfs tunables */
static ssize_t efedeadline_var_show(int var, char *page)
{
	return sprintf(page, "%d\n", var);
}

static ssize_t efedeadline_var_store(int *var, const char *page, size_t count)
{
	char *p = (char *)page;
	*var = simple_strtol(p, &p, 10);
	return count;
}

#define SHOW_FUNCTION(__FUNC, __VAR, __CONV)				\
static ssize_t __FUNC(struct elevator_queue *e, char *page)		\
{									\
	struct efedeadline_data *dd = e->elevator_data;			\
	int __data = __VAR;						\
	if (__CONV)							\
		__data = jiffies_to_msecs(__data);			\
	return efedeadline_var_show(__data, (page));			\
}
SHOW_FUNCTION(efedeadline_read_expire_show, dd->fifo_expire[READ], 1);
SHOW_FUNCTION(efedeadline_write_expire_show, dd->fifo_expire[WRITE], 1);
SHOW_FUNCTION(efedeadline_writes_starved_show, dd->writes_starved, 0);
SHOW_FUNCTION(efedeadline_fifo_batch_show, dd->fifo_batch, 0);
SHOW_FUNCTION(efedeadline_thermal_throttle_show, dd->thermal_throttle, 0);
SHOW_FUNCTION(efedeadline_cpu_aware_show, dd->cpu_aware, 0);
#undef SHOW_FUNCTION

#define STORE_FUNCTION(__FUNC, __PTR, MIN, MAX, __CONV)			\
static ssize_t __FUNC(struct elevator_queue *e, const char *page, size_t count) \
{									\
	struct efedeadline_data *dd = e->elevator_data;			\
	int __data;							\
	int ret = efedeadline_var_store(&__data, (page), count);	\
	if (__data < (MIN))						\
		__data = (MIN);						\
	else if (__data > (MAX))					\
		__data = (MAX);						\
	if (__CONV)							\
		*(__PTR) = msecs_to_jiffies(__data);			\
	else								\
		*(__PTR) = __data;					\
	return ret;							\
}
STORE_FUNCTION(efedeadline_read_expire_store, &dd->fifo_expire[READ], 0, INT_MAX, 1);
STORE_FUNCTION(efedeadline_write_expire_store, &dd->fifo_expire[WRITE], 0, INT_MAX, 1);
STORE_FUNCTION(efedeadline_writes_starved_store, &dd->writes_starved, 1, INT_MAX, 0);
STORE_FUNCTION(efedeadline_fifo_batch_store, &dd->fifo_batch, 1, INT_MAX, 0);
STORE_FUNCTION(efedeadline_thermal_throttle_store, &dd->thermal_throttle, 0, 1, 0);
STORE_FUNCTION(efedeadline_cpu_aware_store, &dd->cpu_aware, 0, 1, 0);
#undef STORE_FUNCTION

#define EFE_DD_ATTR(name) \
	__ATTR(name, S_IRUGO|S_IWUSR, efedeadline_##name##_show, \
				      efedeadline_##name##_store)

static struct elv_fs_entry efedeadline_attrs[] = {
	EFE_DD_ATTR(read_expire),
	EFE_DD_ATTR(write_expire),
	EFE_DD_ATTR(writes_starved),
	EFE_DD_ATTR(fifo_batch),
	EFE_DD_ATTR(thermal_throttle),
	EFE_DD_ATTR(cpu_aware),
	__ATTR_NULL
};

static struct elevator_type iosched_efedeadline = {
	.ops = {
		.elevator_merge_req_fn =	efedeadline_merged_requests,
		.elevator_dispatch_fn =		efedeadline_dispatch_requests,
		.elevator_add_req_fn =		efedeadline_add_request,
		.elevator_former_req_fn =	elv_rb_former_request,
		.elevator_latter_req_fn =	elv_rb_latter_request,
		.elevator_init_fn =		efedeadline_init_queue,
		.elevator_exit_fn =		efedeadline_exit_queue,
	},

	.elevator_attrs = efedeadline_attrs,
	.elevator_name = "efedeadline",
	.elevator_owner = THIS_MODULE,
};

static int __init efedeadline_init(void)
{
	return elv_register(&iosched_efedeadline);
}

static void __exit efedeadline_exit(void)
{
	elv_unregister(&iosched_efedeadline);
}

module_init(efedeadline_init);
module_exit(efedeadline_exit);

MODULE_AUTHOR("EfeTech");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("EfeDeadline Flash/Thermal/CPU-Aware IO Scheduler");
