/* drivers/misc/lowmemorykiller.c
 *
 * The lowmemorykiller driver lets user-space specify a set of memory thresholds
 * where processes with a range of oom_score_adj values will get killed. Specify
 * the minimum oom_score_adj values in
 * /sys/module/lowmemorykiller/parameters/adj and the number of free pages in
 * /sys/module/lowmemorykiller/parameters/minfree. Both files take a comma
 * separated list of numbers in ascending order.
 *
 * For example, write "0,8" to /sys/module/lowmemorykiller/parameters/adj and
 * "1024,4096" to /sys/module/lowmemorykiller/parameters/minfree to kill
 * processes with a oom_score_adj value of 8 or higher when the free memory
 * drops below 4096 pages and kill processes with a oom_score_adj value of 0 or
 * higher when the free memory drops below 1024 pages.
 *
 * The driver considers memory used for caches to be free, but if a large
 * percentage of the cached memory is locked this can be very inaccurate
 * and processes may not get killed until the normal oom killer is triggered.
 *
 * Copyright (C) 2007-2008 Google, Inc.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/oom.h>
#include <linux/sched.h>
#include <linux/rcupdate.h>
#include <linux/notifier.h>
#include <linux/mutex.h>
#include <linux/delay.h>
#include <linux/swap.h>
#include <linux/zcache.h>
#include <linux/signal.h>

#ifdef CONFIG_ZSWAP
#include <linux/fs.h>
#endif

static uint32_t lmk_count = 0;
static uint32_t stop_count = 0;
static uint32_t lowmem_debug_level = 0;

static int lowmem_adj[6] = {
	0,
	100,
	200,
	300,
	900,
	906,
};
static int lowmem_adj_size = 6;

/* 3GB SM-P600 icin dengeli, panik onleyici minfree esikleri (sayfa cinsinden: 256 sayfa = 1MB) */
static int lowmem_minfree[6] = {
	12 * 1024,	/* 48MB */
	18 * 1024,	/* 72MB */
	24 * 1024,	/* 96MB */
	36 * 1024,	/* 144MB */
	52 * 1024,	/* 208MB */
	68 * 1024,	/* 272MB */
};
static int lowmem_minfree_size = 6;

/* Ozel Hibrit SIGSTOP & Panik Onleyici Ayarlar */
static int enable_sigstop = 1;
static int stop_threshold_mb = 380;
static int stop_min_adj = 500;
static int kill_cooldown_ms = 120;

static unsigned long lowmem_deathpending_timeout;
static unsigned long last_kill_jiffies;

#define lowmem_print(level, x...)			\
	do {						\
		if (lowmem_debug_level >= (level))	\
			pr_info(x);			\
	} while (0)

static int test_task_flag(struct task_struct *p, int flag)
{
	struct task_struct *t = p;

	do {
		task_lock(t);
		if (test_tsk_thread_flag(t, flag)) {
			task_unlock(t);
			return 1;
		}
		task_unlock(t);
	} while_each_thread(p, t);

	return 0;
}

static DEFINE_MUTEX(scan_mutex);

#if defined(CONFIG_ZSWAP)
extern atomic_t zswap_pool_pages;
extern atomic_t zswap_stored_pages;
#endif

static int lowmem_shrink(struct shrinker *s, struct shrink_control *sc)
{
	struct task_struct *tsk;
	struct task_struct *selected = NULL;
	struct task_struct *stop_candidate = NULL;
	int rem = 0;
	int tasksize;
	int i;
	int min_score_adj = OOM_SCORE_ADJ_MAX + 1;
	int minfree = 0;
	int selected_tasksize = 0;
	int selected_oom_score_adj;
	int stop_candidate_size = 0;
	int stop_candidate_adj = 0;
	int array_size = ARRAY_SIZE(lowmem_adj);
	int other_free;
	int other_file;
	int free_mb;
	int stop_threshold_pages;
	struct reclaim_state *reclaim_state;

	if (sc->nr_to_scan > 0) {
		if (mutex_lock_interruptible(&scan_mutex) < 0)
			return 0;
	}

	other_free = global_page_state(NR_FREE_PAGES);
	other_file = global_page_state(NR_FILE_PAGES) -
			global_page_state(NR_SHMEM) + zcache_pages();
	reclaim_state = current->reclaim_state;
#if defined(CONFIG_ZSWAP)
	other_file -= total_swapcache_pages();
#endif

	if (lowmem_adj_size < array_size)
		array_size = lowmem_adj_size;
	if (lowmem_minfree_size < array_size)
		array_size = lowmem_minfree_size;

	for (i = 0; i < array_size; i++) {
		minfree = lowmem_minfree[i];
		if (other_free < minfree && other_file < minfree) {
			min_score_adj = lowmem_adj[i];
			break;
		}
	}

	rem = global_page_state(NR_ACTIVE_ANON) +
		global_page_state(NR_ACTIVE_FILE) +
		global_page_state(NR_INACTIVE_ANON) +
		global_page_state(NR_INACTIVE_FILE);

	if (sc->nr_to_scan <= 0)
		return rem;

	free_mb = (other_free + other_file) >> (20 - PAGE_SHIFT);
	stop_threshold_pages = stop_threshold_mb << (20 - PAGE_SHIFT);

	/*
	 * Eger kritik oldurme esigine (min_score_adj) inilmediyse VE
	 * SIGSTOP esigi (stop_threshold_mb) uzerindeysek cikis yap.
	 */
	if (min_score_adj == OOM_SCORE_ADJ_MAX + 1 &&
	    (!enable_sigstop || (other_free + other_file) >= stop_threshold_pages)) {
		mutex_unlock(&scan_mutex);
		return rem;
	}

	/* Panik oldurme dalgasini engellemek icin bekleme penceresi kontrolu */
	if (min_score_adj != OOM_SCORE_ADJ_MAX + 1 &&
	    time_before(jiffies, last_kill_jiffies + msecs_to_jiffies(kill_cooldown_ms))) {
		mutex_unlock(&scan_mutex);
		return 0;
	}

	selected_oom_score_adj = min_score_adj;

	rcu_read_lock();
	for_each_process(tsk) {
		struct task_struct *p;
		int oom_score_adj;
		bool is_stopped;

		if (tsk->flags & PF_KTHREAD || is_global_init(tsk))
			continue;

		if (test_task_flag(tsk, TIF_MM_RELEASED))
			continue;

		if (time_before_eq(jiffies, lowmem_deathpending_timeout)) {
			if (test_task_flag(tsk, TIF_MEMDIE)) {
				rcu_read_unlock();
				msleep_interruptible(20);
				mutex_unlock(&scan_mutex);
				return 0;
			}
		}

		p = find_lock_task_mm(tsk);
		if (!p)
			continue;

		oom_score_adj = p->signal->oom_score_adj;
		is_stopped = (p->state & __TASK_STOPPED) != 0;

		/*
		 * 1. Otomatik Uyandirma (SIGCONT):
		 * Dondurulmus bir uygulama on plana veya yuksek oncelige ciktiysa
		 * (oom_score_adj < stop_min_adj) aninda uyandir.
		 */
		if (is_stopped && oom_score_adj < stop_min_adj) {
			task_unlock(p);
			send_sig(SIGCONT, p, 0);
			lowmem_print(1, "SIGCONT woke '%s' (%d), adj %d\n",
				     p->comm, p->pid, oom_score_adj);
			continue;
		}

		tasksize = get_mm_rss(p->mm);
#if defined(CONFIG_ZSWAP)
		if (atomic_read(&zswap_stored_pages)) {
			tasksize += atomic_read(&zswap_pool_pages) *
				get_mm_counter(p->mm, MM_SWAPENTS) /
				atomic_read(&zswap_stored_pages);
		}
#endif
		task_unlock(p);

		if (tasksize <= 0)
			continue;

		/*
		 * 2. Akilli Dondurma Adayi Secimi (SIGSTOP):
		 * Henuz dondurulmamis ve arka plan esiginin (stop_min_adj)
		 * uzerindeki en agir uygulamayi belirle.
		 */
		if (enable_sigstop && !is_stopped && oom_score_adj >= stop_min_adj) {
			if (!stop_candidate ||
			    oom_score_adj > stop_candidate_adj ||
			    (oom_score_adj == stop_candidate_adj &&
			     tasksize > stop_candidate_size)) {
				stop_candidate = p;
				stop_candidate_size = tasksize;
				stop_candidate_adj = oom_score_adj;
			}
		}

		/*
		 * 3. Cerrahi Oldurme Adayi Secimi (SIGKILL):
		 * Yalnizca kritik minfree esigine inildiyse aday sec.
		 */
		if (min_score_adj != OOM_SCORE_ADJ_MAX + 1 &&
		    oom_score_adj >= min_score_adj) {
			if (!selected ||
			    oom_score_adj > selected_oom_score_adj ||
			    (oom_score_adj == selected_oom_score_adj &&
			     tasksize > selected_tasksize)) {
				selected = p;
				selected_tasksize = tasksize;
				selected_oom_score_adj = oom_score_adj;
			}
		}
	}

	/* Oncelik 1: Kritik esige inildiyse tek bir agir sureci cerrahi olarak kapat */
	if (selected) {
		lowmem_print(1, "Killing '%s' (%d), adj %d, size %ldkB (free ~%dMB)\n",
			     selected->comm, selected->pid,
			     selected_oom_score_adj,
			     selected_tasksize * (long)(PAGE_SIZE / 1024),
			     free_mb);
		lowmem_deathpending_timeout = jiffies + HZ;
		last_kill_jiffies = jiffies;
		send_sig(SIGKILL, selected, 0);
		set_tsk_thread_flag(selected, TIF_MEMDIE);
		rem -= selected_tasksize;
		lmk_count++;
		rcu_read_unlock();

		msleep_interruptible(25);
		if (reclaim_state)
			reclaim_state->reclaimed_slab += selected_tasksize;
	}
	/* Oncelik 2: Kritik esige inilmediyse ama RAM daraldiysa arka plan uygulamasini dondur */
	else if (stop_candidate) {
		lowmem_print(1, "Freezing (SIGSTOP) '%s' (%d), adj %d, size %ldkB (free ~%dMB)\n",
			     stop_candidate->comm, stop_candidate->pid,
			     stop_candidate_adj,
			     stop_candidate_size * (long)(PAGE_SIZE / 1024),
			     free_mb);
		send_sig(SIGSTOP, stop_candidate, 0);
		stop_count++;
		rcu_read_unlock();
	} else {
		rcu_read_unlock();
	}

	mutex_unlock(&scan_mutex);
	return rem;
}

static struct shrinker lowmem_shrinker = {
	.shrink = lowmem_shrink,
	.seeks = DEFAULT_SEEKS * 16
};

static int __init lowmem_init(void)
{
	register_shrinker(&lowmem_shrinker);
	return 0;
}

static void __exit lowmem_exit(void)
{
	unregister_shrinker(&lowmem_shrinker);
}

#ifdef CONFIG_ANDROID_LOW_MEMORY_KILLER_AUTODETECT_OOM_ADJ_VALUES
static int lowmem_oom_adj_to_oom_score_adj(int oom_adj)
{
	if (oom_adj == OOM_ADJUST_MAX)
		return OOM_SCORE_ADJ_MAX;
	else
		return (oom_adj * OOM_SCORE_ADJ_MAX) / -OOM_DISABLE;
}

static void lowmem_autodetect_oom_adj_values(void)
{
	int i;
	int oom_adj;
	int oom_score_adj;
	int array_size = ARRAY_SIZE(lowmem_adj);

	if (lowmem_adj_size < array_size)
		array_size = lowmem_adj_size;

	if (array_size <= 0)
		return;

	oom_adj = lowmem_adj[array_size - 1];
	if (oom_adj > OOM_ADJUST_MAX)
		return;

	oom_score_adj = lowmem_oom_adj_to_oom_score_adj(oom_adj);
	if (oom_score_adj <= OOM_ADJUST_MAX)
		return;

	for (i = 0; i < array_size; i++) {
		oom_adj = lowmem_adj[i];
		oom_score_adj = lowmem_oom_adj_to_oom_score_adj(oom_adj);
		lowmem_adj[i] = oom_score_adj;
	}
}

static int lowmem_adj_array_set(const char *val, const struct kernel_param *kp)
{
	int ret;

	ret = param_array_ops.set(val, kp);
	lowmem_autodetect_oom_adj_values();

	return ret;
}

static int lowmem_adj_array_get(char *buffer, const struct kernel_param *kp)
{
	return param_array_ops.get(buffer, kp);
}

static void lowmem_adj_array_free(void *arg)
{
	param_array_ops.free(arg);
}

static struct kernel_param_ops lowmem_adj_array_ops = {
	.set = lowmem_adj_array_set,
	.get = lowmem_adj_array_get,
	.free = lowmem_adj_array_free,
};

static const struct kparam_array __param_arr_adj = {
	.max = ARRAY_SIZE(lowmem_adj),
	.num = &lowmem_adj_size,
	.ops = &param_ops_int,
	.elemsize = sizeof(lowmem_adj[0]),
	.elem = lowmem_adj,
};
#endif

module_param_named(cost, lowmem_shrinker.seeks, int, S_IRUGO | S_IWUSR);
#ifdef CONFIG_ANDROID_LOW_MEMORY_KILLER_AUTODETECT_OOM_ADJ_VALUES
__module_param_call(MODULE_PARAM_PREFIX, adj,
		    &lowmem_adj_array_ops,
		    .arr = &__param_arr_adj,
		    S_IRUGO | S_IWUSR, -1);
__MODULE_PARM_TYPE(adj, "array of int");
#else
module_param_array_named(adj, lowmem_adj, int, &lowmem_adj_size,
			 S_IRUGO | S_IWUSR);
#endif
module_param_array_named(minfree, lowmem_minfree, uint, &lowmem_minfree_size,
			 S_IRUGO | S_IWUSR);
module_param_named(debug_level, lowmem_debug_level, uint, S_IRUGO | S_IWUSR);
module_param_named(enable_sigstop, enable_sigstop, int, S_IRUGO | S_IWUSR);
module_param_named(stop_threshold_mb, stop_threshold_mb, int, S_IRUGO | S_IWUSR);
module_param_named(stop_min_adj, stop_min_adj, int, S_IRUGO | S_IWUSR);

module_param_named(kill_cooldown_ms, kill_cooldown_ms, int, S_IRUGO | S_IWUSR);
module_param_named(lmkcount, lmk_count, uint, S_IRUGO);
module_param_named(stopcount, stop_count, uint, S_IRUGO);
module_init(lowmem_init);
module_exit(lowmem_exit);
MODULE_LICENSE("GPL");
