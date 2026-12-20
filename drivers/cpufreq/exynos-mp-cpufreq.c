/*
 * Copyright (c) 2013 Samsung Electronics Co., Ltd.
 * EXYNOS5420 Multi-Processing (HMP) CPUFreq Driver
 * Adapted for EfeHMP & Exynos 5420 Rev3 Silicon
 */

#include <linux/kernel.h>
#include <linux/err.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/slab.h>
#include <linux/regulator/consumer.h>
#include <linux/cpufreq.h>
#include <linux/suspend.h>
#include <linux/module.h>
#include <linux/reboot.h>
#include <linux/delay.h>
#include <linux/cpu.h>
#include <linux/pm_qos.h>
#include <linux/kobject.h>
#include <linux/sysfs.h>
#include <linux/cpumask.h>
#include <linux/fb.h>

#include <asm/cputype.h>
#include <mach/cpufreq.h>
#include <mach/regs-pmu.h>
#include <mach/tmu.h>
#include <mach/asv-exynos.h>
#include <plat/cpu.h>

/* EfeHMP Hooks (Will be connected to EfeHMP scheduler module) */
static inline int get_hmp_boost(void) { return 0; }
static inline int set_hmp_boost(bool enable) { return 0; }
static inline int big_cores_hotplug(bool enable) { return 0; }
static inline void event_hotplug_in(void) { }

static unsigned int freq_min[CA_END] __read_mostly;
static unsigned int freq_max[CA_END] __read_mostly;

#define COLD_VOLT_OFFSET	37500
#define ENABLE_MIN_COLD		1
#define LIMIT_COLD_VOLTAGE	1250000
#define MIN_COLD_VOLTAGE	950000

#define ARM_INT_SKEW_FREQ	1600000
#define ARM_INT_SKEW_FREQ_H	1800000

static struct exynos_dvfs_info *exynos_info[CA_END];
static struct exynos_dvfs_info exynos_info_CA7;
static struct exynos_dvfs_info exynos_info_CA15;

static struct regulator *arm_regulator;
static struct regulator *kfc_regulator;
static unsigned int volt_offset;
static int volt_powerdown[CA_END];

static struct cpufreq_freqs *freqs[CA_END];

DEFINE_MUTEX(cpufreq_lock);
static DEFINE_MUTEX(cpufreq_scale_lock);

static bool exynos_cpufreq_init_done;
static cluster_type boot_cluster;

DEFINE_PER_CPU(cluster_type, cpu_cur_cluster);
DEFINE_PER_CPU(struct cpumask, cpu_cluster_mask);

static struct pm_qos_request boot_min_cpu_qos;
static struct pm_qos_request boot_max_cpu_qos;
static struct pm_qos_request min_cpu_qos;
static struct pm_qos_request max_cpu_qos;
#ifdef CONFIG_ARM_EXYNOS5420_BUS_DEVFREQ
static struct pm_qos_request min_int_qos;
#endif
struct pm_qos_request max_cpu_qos_blank;
static struct work_struct blank_qos_change;

static unsigned int get_limit_voltage(unsigned int voltage)
{
	if (!voltage)
		return 0;
	if (voltage > LIMIT_COLD_VOLTAGE)
		return voltage;
	if (voltage + volt_offset > LIMIT_COLD_VOLTAGE)
		return LIMIT_COLD_VOLTAGE;
	if (ENABLE_MIN_COLD && volt_offset && (voltage + volt_offset) < MIN_COLD_VOLTAGE)
		return MIN_COLD_VOLTAGE;
	return voltage + volt_offset;
}

static cluster_type get_cur_cluster(unsigned int cpu)
{
	return per_cpu(cpu_cur_cluster, cpu);
}

static void init_cpumask_cluster_set(unsigned int cluster)
{
	unsigned int i;

	for_each_possible_cpu(i) {
		if (i < 4) {
			per_cpu(cpu_cur_cluster, i) = cluster;
			cpumask_set_cpu(i, &per_cpu(cpu_cluster_mask, cluster));
		} else {
			per_cpu(cpu_cur_cluster, i) = !cluster;
			cpumask_set_cpu(i, &per_cpu(cpu_cluster_mask, !cluster));
		}
	}
}

static bool is_alive(unsigned int cluster)
{
	unsigned int tmp;
	tmp = __raw_readl(cluster == CA15 ? EXYNOS54XX_ARM_COMMON_STATUS :
					EXYNOS54XX_KFC_COMMON_STATUS) & 0x3;
	return tmp ? true : false;
}

static void set_boot_freq(void)
{
	int i;
	for (i = 0; i < CA_END; i++) {
		if (exynos_info[i])
			exynos_info[i]->boot_freq = clk_get_rate(exynos_info[i]->cpu_clk) / 1000;
	}
}

static unsigned int get_boot_freq(unsigned int cluster)
{
	return exynos_info[cluster] ? exynos_info[cluster]->boot_freq : 0;
}

static unsigned int get_boot_volt(int cluster)
{
	int boot_freq = get_boot_freq(cluster);
	int i;
	struct cpufreq_frequency_table *table = exynos_info[cluster]->freq_table;

	for (i = 0; (table[i].frequency != CPUFREQ_TABLE_END); i++) {
		if (table[i].frequency == CPUFREQ_ENTRY_INVALID)
			continue;
		if (boot_freq == table[i].frequency)
			return exynos_info[cluster]->volt_table[i];
	}
	return exynos_info[cluster]->volt_table[exynos_info[cluster]->pll_safe_idx];
}

int exynos_verify_speed(struct cpufreq_policy *policy)
{
	unsigned int cur = get_cur_cluster(policy->cpu);
	return cpufreq_frequency_table_verify(policy, exynos_info[cur]->freq_table);
}

unsigned int exynos_getspeed_cluster(cluster_type cluster)
{
	return clk_get_rate(exynos_info[cluster]->cpu_clk) / 1000;
}

unsigned int exynos_getspeed(unsigned int cpu)
{
	return exynos_getspeed_cluster(get_cur_cluster(cpu));
}

static unsigned int exynos_get_safe_volt(unsigned int old_index,
					unsigned int new_index,
					unsigned int cur)
{
	struct cpufreq_frequency_table *freq_table = exynos_info[cur]->freq_table;
	unsigned int *volt_table = exynos_info[cur]->volt_table;

	if (exynos_info[cur]->need_apll_change != NULL) {
		if (exynos_info[cur]->need_apll_change(old_index, new_index) &&
			(freq_table[new_index].frequency < exynos_info[cur]->mpll_freq_khz) &&
			(freq_table[old_index].frequency < exynos_info[cur]->mpll_freq_khz)) {
			return volt_table[exynos_info[cur]->pll_safe_idx];
		}
	}
	return 0;
}

static int exynos_cpufreq_scale(unsigned int target_freq,
				unsigned int curr_freq, unsigned int cpu)
{
	unsigned int cur = get_cur_cluster(cpu);
	struct cpufreq_frequency_table *table = exynos_info[cur]->freq_table;
	unsigned int *volt_table = exynos_info[cur]->volt_table;
	struct cpufreq_policy *policy = cpufreq_cpu_get(cpu);
	struct regulator *regulator = exynos_info[cur]->regulator;
	unsigned int new_index, old_index;
	unsigned int volt, safe_volt = 0;
	int ret = 0;

	if (!policy)
		return ret;

	if (!is_alive(cur))
		goto out;

	freqs[cur]->cpu = cpu;
	freqs[cur]->new = target_freq;

	if (cpufreq_frequency_table_target(policy, table, curr_freq, CPUFREQ_RELATION_L, &old_index)) {
		ret = -EINVAL;
		goto out;
	}

	if (cpufreq_frequency_table_target(policy, table, freqs[cur]->new, CPUFREQ_RELATION_L, &new_index)) {
		ret = -EINVAL;
		goto out;
	}

#ifdef CONFIG_ARM_EXYNOS5420_BUS_DEVFREQ
	if (cur == CA15 && target_freq >= ARM_INT_SKEW_FREQ) {
		if (pm_qos_request_active(&min_int_qos)) {
			if (target_freq >= ARM_INT_SKEW_FREQ_H)
				pm_qos_update_request(&min_int_qos, 400000);
			else
				pm_qos_update_request(&min_int_qos, 222000);
		}
	}
#endif

	if (old_index == new_index)
		goto out;

	safe_volt = exynos_get_safe_volt(old_index, new_index, cur);
	if (safe_volt)
		safe_volt = get_limit_voltage(safe_volt);

	volt = get_limit_voltage(volt_table[new_index]);

	cpufreq_notify_transition(freqs[cur], CPUFREQ_PRECHANGE);

	if ((freqs[cur]->new > freqs[cur]->old) && !safe_volt) {
		regulator_set_voltage(regulator, volt, volt);
		if (exynos_info[cur]->set_ema)
			exynos_info[cur]->set_ema(volt);
	}

	if (safe_volt) {
		regulator_set_voltage(regulator, safe_volt, safe_volt);
		if (exynos_info[cur]->set_ema)
			exynos_info[cur]->set_ema(safe_volt);
	}

	exynos_info[cur]->set_freq(old_index, new_index);

	cpufreq_notify_transition(freqs[cur], CPUFREQ_POSTCHANGE);

	if ((freqs[cur]->new < freqs[cur]->old) ||
	   ((freqs[cur]->new > freqs[cur]->old) && safe_volt)) {
		if (exynos_info[cur]->set_ema)
			exynos_info[cur]->set_ema(volt);
		regulator_set_voltage(regulator, volt, volt);
	}

#ifdef CONFIG_ARM_EXYNOS5420_BUS_DEVFREQ
	if (cur == CA15 && target_freq < ARM_INT_SKEW_FREQ) {
		if (pm_qos_request_active(&min_int_qos))
			pm_qos_update_request(&min_int_qos, 0);
	}
#endif

out:
	cpufreq_cpu_put(policy);
	return ret;
}

static int exynos_target(struct cpufreq_policy *policy,
			  unsigned int target_freq,
			  unsigned int relation)
{
	cluster_type cur = get_cur_cluster(policy->cpu);
	struct cpufreq_frequency_table *table = exynos_info[cur]->freq_table;
	unsigned int index;
	int count, ret = 0;

	mutex_lock(&cpufreq_lock);

	if (exynos_info[cur]->blocked)
		goto out;

	freqs[cur]->old = exynos_getspeed(policy->cpu);

	if (cur == CA15) {
		target_freq = max((unsigned int)pm_qos_request(PM_QOS_CPU_FREQ_MIN), target_freq);
		target_freq = min((unsigned int)pm_qos_request(PM_QOS_CPU_FREQ_MAX), target_freq);
		count = num_online_cpus();
		if (count <= NR_CPUS)
			target_freq = min(target_freq, exynos_info[cur]->max_op_freqs[count]);
	}

	if (cpufreq_frequency_table_target(policy, table, target_freq, relation, &index)) {
		ret = -EINVAL;
		goto out;
	}

	target_freq = table[index].frequency;
	ret = exynos_cpufreq_scale(target_freq, freqs[cur]->old, policy->cpu);

out:
	mutex_unlock(&cpufreq_lock);
	return ret;
}

#ifdef CONFIG_PM
static int exynos_cpufreq_suspend(struct cpufreq_policy *policy)
{
	return 0;
}

static int exynos_cpufreq_resume(struct cpufreq_policy *policy)
{
	freqs[CA7]->old = get_boot_freq(CA7);
	freqs[CA15]->old = get_boot_freq(CA15);
	return 0;
}
#endif

void exynos_lowpower_for_cluster(cluster_type cluster, bool on)
{
	int volt;

	mutex_lock(&cpufreq_lock);
	if (cluster == CA15) {
		if (on) {
			volt_powerdown[CA15] = regulator_get_voltage(arm_regulator);
			volt = get_limit_voltage(max(get_boot_volt(CA15),
				get_match_volt(ID_ARM, freq_min[CA15])));
			regulator_set_voltage(arm_regulator, volt, volt);
		} else {
			volt = get_limit_voltage(volt_powerdown[CA15]);
			regulator_set_voltage(arm_regulator, volt, volt);
		}
	} else {
		if (on) {
			volt_powerdown[CA7] = regulator_get_voltage(kfc_regulator);
			volt = get_limit_voltage(max(get_boot_volt(CA7),
				get_match_volt(ID_KFC, freq_min[CA7])));
			regulator_set_voltage(kfc_regulator, volt, volt);
		} else {
			volt = get_limit_voltage(volt_powerdown[CA7]);
			regulator_set_voltage(kfc_regulator, volt, volt);
		}
	}
	mutex_unlock(&cpufreq_lock);
}

static int exynos_cpufreq_pm_notifier(struct notifier_block *notifier,
				       unsigned long pm_event, void *v)
{
	int volt;

	switch (pm_event) {
	case PM_SUSPEND_PREPARE:
		mutex_lock(&cpufreq_lock);
		exynos_info[CA7]->blocked = true;
		exynos_info[CA15]->blocked = true;
		mutex_unlock(&cpufreq_lock);

		volt = get_limit_voltage(max(get_boot_volt(CA7),

      get_match_volt(ID_KFC, exynos_getspeed_cluster(CA7))));
regulator_set_voltage(kfc_regulator, volt, volt);
volt = get_limit_voltage(max(get_boot_volt(CA15),
get_match_volt(ID_ARM, exynos_getspeed_cluster(CA15))));
regulator_set_voltage(arm_regulator, volt, volt);
break;
case PM_POST_SUSPEND:
mutex_lock(&cpufreq_lock);
exynos_info[CA7]->blocked = false;
exynos_info[CA15]->blocked = false;
mutex_unlock(&cpufreq_lock);
break;
}
return NOTIFY_OK;
}
static struct notifier_block exynos_cpufreq_nb = {
.notifier_call = exynos_cpufreq_pm_notifier,
};
static int exynos_cpufreq_tmu_notifier(struct notifier_block *notifier,
unsigned long event, void *v)
{
int volt;
int *on = v;
if (event != TMU_COLD)
return NOTIFY_OK;
mutex_lock(&cpufreq_lock);
if (*on) {
if (volt_offset)
goto out;
volt_offset = COLD_VOLT_OFFSET;
volt = get_limit_voltage(regulator_get_voltage(arm_regulator));
regulator_set_voltage(arm_regulator, volt, volt);
volt = get_limit_voltage(regulator_get_voltage(kfc_regulator));
regulator_set_voltage(kfc_regulator, volt, volt);
} else {
if (!volt_offset)
goto out;
volt_offset = 0;
volt = get_limit_voltage(regulator_get_voltage(arm_regulator) - COLD_VOLT_OFFSET);
regulator_set_voltage(arm_regulator, volt, volt);
volt = get_limit_voltage(regulator_get_voltage(kfc_regulator) - COLD_VOLT_OFFSET);
regulator_set_voltage(kfc_regulator, volt, volt);
}
out:
mutex_unlock(&cpufreq_lock);
return NOTIFY_OK;
}
static struct notifier_block exynos_tmu_nb = {
.notifier_call = exynos_cpufreq_tmu_notifier,
};
static int exynos_cpufreq_cpu_init(struct cpufreq_policy *policy)
{
unsigned int cur = get_cur_cluster(policy->cpu);
policy->cur = policy->min = policy->max = exynos_getspeed(policy->cpu);
freqs[cur]->old = policy->cur;
cpufreq_frequency_table_get_attr(exynos_info[cur]->freq_table, policy->cpu);
policy->cpuinfo.transition_latency = 100000;
cpumask_and(policy->cpus, &per_cpu(cpu_cluster_mask, cur), cpu_online_mask);
cpumask_copy(policy->related_cpus, &per_cpu(cpu_cluster_mask, cur));
return cpufreq_frequency_table_cpuinfo(policy, exynos_info[cur]->freq_table);
}
static struct cpufreq_driver exynos_driver = {
.flags		= CPUFREQ_STICKY,
.verify		= exynos_verify_speed,
.target		= exynos_target,
.get		= exynos_getspeed,
.init		= exynos_cpufreq_cpu_init,
.name		= "exynos_cpufreq",
#ifdef CONFIG_PM
.suspend	= exynos_cpufreq_suspend,
.resume		= exynos_cpufreq_resume,
#endif

  };
static int exynos_cpufreq_reboot_notifier_call(struct notifier_block *this,
unsigned long code, void *_cmd)
{
int volt;
mutex_lock(&cpufreq_lock);
exynos_info[CA7]->blocked = true;
exynos_info[CA15]->blocked = true;
mutex_unlock(&cpufreq_lock);
volt = get_limit_voltage(max(get_boot_volt(CA7),
get_match_volt(ID_KFC, exynos_getspeed_cluster(CA7))));
regulator_set_voltage(kfc_regulator, volt, volt);
volt = get_limit_voltage(max(get_boot_volt(CA15),
get_match_volt(ID_ARM, exynos_getspeed_cluster(CA15))));
regulator_set_voltage(arm_regulator, volt, volt);
return NOTIFY_DONE;
}
static struct notifier_block exynos_cpufreq_reboot_notifier = {
.notifier_call = exynos_cpufreq_reboot_notifier_call,
};
static int __init exynos_cpufreq_init(void)
{
int ret = -EINVAL;
exynos_info[CA7] = kzalloc(sizeof(struct exynos_dvfs_info), GFP_KERNEL);
if (!exynos_info[CA7])
return -ENOMEM;
exynos_info[CA15] = kzalloc(sizeof(struct exynos_dvfs_info), GFP_KERNEL);
if (!exynos_info[CA15])
goto err_alloc_info_CA15;
freqs[CA7] = kzalloc(sizeof(struct cpufreq_freqs), GFP_KERNEL);
if (!freqs[CA7])
goto err_alloc_freqs_CA7;
freqs[CA15] = kzalloc(sizeof(struct cpufreq_freqs), GFP_KERNEL);
if (!freqs[CA15])
goto err_alloc_freqs_CA15;
boot_cluster = !(read_cpuid(CPUID_MPIDR) >> 8 & 0xf);
init_cpumask_cluster_set(boot_cluster);
ret = exynos5_cpufreq_CA7_init(&exynos_info_CA7);
if (ret)
goto err_init_cpufreq;
ret = exynos5_cpufreq_CA15_init(&exynos_info_CA15);
if (ret)
goto err_init_cpufreq;
arm_regulator = regulator_get(NULL, "vdd_arm");
if (IS_ERR(arm_regulator)) {
pr_err("%s: failed to get resource vdd_arm\n", func);
goto err_vdd_arm;
}
kfc_regulator = regulator_get(NULL, "vdd_kfc");
if (IS_ERR(kfc_regulator)) {
pr_err("%s: failed to get resource vdd_kfc\n", func);
goto err_vdd_kfc;
}
memcpy(exynos_info[CA7], &exynos_info_CA7, sizeof(struct exynos_dvfs_info));
exynos_info[CA7]->regulator = kfc_regulator;
memcpy(exynos_info[CA15], &exynos_info_CA15, sizeof(struct exynos_dvfs_info));
exynos_info[CA15]->regulator = arm_regulator;
freq_max[CA15] = exynos_info[CA15]->freq_table[exynos_info[CA15]->max_support_idx].frequency;
freq_min[CA15] = exynos_info[CA15]->freq_table[exynos_info[CA15]->min_support_idx].frequency;
freq_max[CA7] = exynos_info[CA7]->freq_table[exynos_info[CA7]->max_support_idx].frequency;
freq_min[CA7] = exynos_info[CA7]->freq_table[exynos_info[CA7]->min_support_idx].frequency;
set_boot_freq();
register_pm_notifier(&exynos_cpufreq_nb);
register_reboot_notifier(&exynos_cpufreq_reboot_notifier);
exynos_tmu_add_notifier(&exynos_tmu_nb);
  if (cpufreq_register_driver(&exynos_driver)) {
pr_err("%s: failed to register cpufreq driver\n", func);
goto err_cpufreq;
}
pm_qos_add_request(&min_cpu_qos, PM_QOS_CPU_FREQ_MIN, freq_min[CA7]);
pm_qos_add_request(&max_cpu_qos, PM_QOS_CPU_FREQ_MAX, freq_max[CA15]);
#ifdef CONFIG_ARM_EXYNOS5420_BUS_DEVFREQ
pm_qos_add_request(&min_int_qos, PM_QOS_DEVICE_THROUGHPUT, 0);
#endif
exynos_cpufreq_init_done = true;
#ifdef CONFIG_EXYNOS5_DYNAMIC_CPU_HOTPLUG
dm_cpu_hotplug_init();
#endif
return 0;
err_cpufreq:
unregister_pm_notifier(&exynos_cpufreq_nb);
regulator_put(kfc_regulator);
err_vdd_kfc:
regulator_put(arm_regulator);
err_vdd_arm:
err_init_cpufreq:
kfree(freqs[CA15]);
err_alloc_freqs_CA15:
kfree(freqs[CA7]);
err_alloc_freqs_CA7:
kfree(exynos_info[CA15]);
err_alloc_info_CA15:
kfree(exynos_info[CA7]);
return -EINVAL;
}
late_initcall(exynos_cpufreq_init);
