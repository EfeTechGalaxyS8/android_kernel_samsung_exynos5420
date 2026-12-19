/*
 * EfeIO - Flash/eMMC Optimized, EfeThermal & EfeGOV Aware I/O Scheduler
 * Features REQ_SYNC priority, CPU load scaling, and NAND wear protection.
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

/* EfeThermal & EfeGOV Atomic Bridge */
atomic_t efe_thermal_io_level = ATOMIC_INIT(0);
EXPORT_SYMBOL(efe_thermal_io_level);

atomic_t efe_cpu_load_index = ATOMIC_INIT(0);
EXPORT_SYMBOL(efe_cpu_load_index);

/* eMMC & NAND Wear-Protection Defaults */
static const int read_expire = HZ / 8;		/* 125 ms: Ultra-low read latency */
static const int write_expire = 8 * HZ;		/* 8000 ms: Coalesce writes to extend eMMC life */
static const int writes_starved = 4;		/* Prioritize reads over writes */
static const int fifo_batch = 12;		/* Optimal sequential burst for eMMC 5.0 */

struct efeio_data {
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
efeio_rb_root(struct efeio_data *dd, struct request *rq)
{
	return &dd->sort_list[rq_data_dir(rq)];
}

static inline struct request *
efeio_latter_request(struct request *rq)
{
	struct rb_node *node = rb_next(&rq->rb_node);

	return node ? rb_entry_rq(node) : NULL;
}

static void
efeio_add_rq_rb(struct efeio_data *dd, struct request *rq)
{
	elv_rb_add(efeio_rb_root(dd, rq), rq);
}

static inline void
efeio_del_rq_rb(struct efeio_data *dd, struct request *rq)
{
	const int data_dir = rq_data_dir(rq);

	if (dd->next_rq[data_dir] == rq)
		dd->next_rq[data_dir] = efeio_latter_request(rq);

	elv_rb_del(efeio_rb_root(dd, rq), rq);
}

static void
efeio_add_request(struct request_queue *q, struct request *rq)
{
	struct efeio_data *dd = q->elevator->elevator_data;
	const int data_dir = rq_data_dir(rq);

	efeio_add_rq_rb(dd, rq);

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
efeio_remove_request(struct request_queue *q, struct request *rq)
{
	struct efeio_data *dd = q->elevator->elevator_data;

	rq_fifo_clear(rq);
	efeio_del_rq_rb(dd, rq);
}

static void
efeio_merged_requests(struct request_queue *q, struct request *req,
		      struct request *next)
{
	if (!list_empty(&req->queuelist) && !list_empty(&next->queuelist)) {
		if (time_before(rq_fifo_time(next), rq_fifo_time(req))) {
			list_move(&req->queuelist, &next->queuelist);
			rq_set_fifo_time(req, rq_fifo_time(next));
		}
	}

	efeio_remove_request(q, next);
}

static inline void
efeio_move_to_dispatch(struct efeio_data *dd, struct request *rq)
{
	struct request_queue *q = rq->q;

	efeio_remove_request(q, rq);
	elv_dispatch_add_tail(q, rq);
}

static void
efeio_move_request(struct efeio_data *dd, struct request *rq)
{
	const int data_dir = rq_data_dir(rq);

	dd->next_rq[READ] = NULL;
	dd->next_rq[WRITE] = NULL;
	dd->next_rq[data_dir] = efeio_latter_request(rq);

	efeio_move_to_dispatch(dd, rq);
}

static inline int
efeio_check_fifo(struct efeio_data *dd, int ddir)
{
	struct request *rq = rq_entry_fifo(dd->fifo_list[ddir].next);

	return time_after_eq(jiffies, rq_fifo_time(rq)) ? 1 : 0;
}

static int
efeio_dispatch_requests(struct request_queue *q, int force)
{
	struct efeio_data *dd = q->elevator->elevator_data;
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
		eff_batch = 2;
		eff_starved = 24;
	} else if (therm_lvl == 1) {
		eff_batch = 4;
		eff_starved = 12;
	} else if (cpu_load >= 60) {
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
	if (efeio_check_fifo(dd, data_dir) || !dd->next_rq[data_dir])
		rq = rq_entry_fifo(dd->fifo_list[data_dir].next);
	else
		rq = dd->next_rq[data_dir];

	dd->batching = 0;

dispatch_request:
	dd->batching++;
	efeio_move_request(dd, rq);

	return 1;
}

static void efeio_exit_queue(struct elevator_queue *e)
{
	struct efeio_data *dd = e->elevator_data;

	BUG_ON(!list_empty(&dd->fifo_list[READ]));
	BUG_ON(!list_empty(&dd->fifo_list[WRITE]));

	kfree(dd);
}

static void *efeio_init_queue(struct request_queue *q)
{
	struct efeio_data *dd;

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
static ssize_t efeio_var_show(int var, char *page)
{
	return sprintf(page, "%d\n", var);
}

static ssize_t efeio_var_store(int *var, const char *page, size_t count)
{
	char *p = (char *)page;
	*var = simple_strtol(p, &p, 10);
	return count;
}

#define SHOW_FUNCTION(__FUNC, __VAR, __CONV)				\
static ssize_t __FUNC(struct elevator_queue *e, char *page)		\
{									\
	struct efeio_data *dd = e->elevator_data;			\
	int __data = __VAR;						\
	if (__CONV)							\
		__data = jiffies_to_msecs(__data);			\
	return efeio_var_show(__data, (page));			\
}
SHOW_FUNCTION(efeio_read_expire_show, dd->fifo_expire[READ], 1);
SHOW_FUNCTION(efeio_write_expire_show, dd->fifo_expire[WRITE], 1);
SHOW_FUNCTION(efeio_writes_starved_show, dd->writes_starved, 0);
SHOW_FUNCTION(efeio_fifo_batch_show, dd->fifo_batch, 0);
SHOW_FUNCTION(efeio_thermal_throttle_show, dd->thermal_throttle, 0);
SHOW_FUNCTION(efeio_cpu_aware_show, dd->cpu_aware, 0);
#undef SHOW_FUNCTION

#define STORE_FUNCTION(__FUNC, __PTR, MIN, MAX, __CONV)			\
static ssize_t __FUNC(struct elevator_queue *e, const char *page, size_t count) \
{									\
	struct efeio_data *dd = e->elevator_data;			\
	int __data;							\
	int ret = efeio_var_store(&__data, (page), count);	\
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
STORE_FUNCTION(efeio_read_expire_store, &dd->fifo_expire[READ], 0, INT_MAX, 1);
STORE_FUNCTION(efeio_write_expire_store, &dd->fifo_expire[WRITE], 0, INT_MAX, 1);
STORE_FUNCTION(efeio_writes_starved_store, &dd->writes_starved, 1, INT_MAX, 0);
STORE_FUNCTION(efeio_fifo_batch_store, &dd->fifo_batch, 1, INT_MAX, 0);
STORE_FUNCTION(efeio_thermal_throttle_store, &dd->thermal_throttle, 0, 1, 0);
STORE_FUNCTION(efeio_cpu_aware_store, &dd->cpu_aware, 0, 1, 0);
#undef STORE_FUNCTION

#define EFEIO_ATTR(name) \
	__ATTR(name, S_IRUGO|S_IWUSR, efeio_##name##_show, \
				      efeio_##name##_store)

static struct elv_fs_entry efeio_attrs[] = {
	EFEIO_ATTR(read_expire),
	EFEIO_ATTR(write_expire),
	EFEIO_ATTR(writes_starved),
	EFEIO_ATTR(fifo_batch),
	EFEIO_ATTR(thermal_throttle),
	EFEIO_ATTR(cpu_aware),
	__ATTR_NULL
};

static struct elevator_type iosched_efeio = {
	.ops = {
		.elevator_merge_req_fn =	efeio_merged_requests,
		.elevator_dispatch_fn =		efeio_dispatch_requests,
		.elevator_add_req_fn =		efeio_add_request,
		.elevator_former_req_fn =	elv_rb_former_request,
		.elevator_latter_req_fn =	elv_rb_latter_request,
		.elevator_init_fn =		efeio_init_queue,
		.elevator_exit_fn =		efeio_exit_queue,
	},

	.elevator_attrs = efeio_attrs,
	.elevator_name = "efeio",
	.elevator_owner = THIS_MODULE,
};

static int __init efeio_init(void)
{
	return elv_register(&iosched_efeio);
}

static void __exit efeio_exit(void)
{
	elv_unregister(&iosched_efeio);
}

module_init(efeio_init);
module_exit(efeio_exit);

MODULE_AUTHOR("EfeTech");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("EfeIO Flash/Thermal/CPU-Aware IO Scheduler");
