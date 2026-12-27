/* linux/arch/arm/mach-exynos/asv-exynos.c
 *
 * EfeASV - Ultra-Light O(1) Load-Adaptive Race-to-Sleep Voltage Engine
 * Based on Samsung Electronics EXYNOS5 ASV Driver (GPL v2)
 */

#include <linux/init.h>
#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/moduleparam.h>

#include <mach/asv-exynos.h>

#define SAFE_MIN_VOLT_UV	750000	/* 750mV absolute hardware floor */
#define MAX_SAFE_UV_CAP		50000	/* 50mV max total reduction cap */
#define MAX_ASV_MEMBERS		16

extern unsigned int efe_cpu_load;

static int efeasv_enable = 1;
static unsigned int arm_uv_uv = 6250;
static unsigned int race_to_sleep_uv = 6250;
static unsigned int race_load_thresh = 65;
static unsigned int gpu_uv_uv = 6250;
static unsigned int mif_uv_uv = 0;
static unsigned int race_sleep_hits = 0;

static struct asv_info *asv_members[MAX_ASV_MEMBERS];
static LIST_HEAD(asv_list);

void add_asv_member(struct asv_info *exynos_asv_info)
{
	if ((unsigned int)exynos_asv_info->asv_type < MAX_ASV_MEMBERS)
		asv_members[exynos_asv_info->asv_type] = exynos_asv_info;
	list_add_tail(&exynos_asv_info->node, &asv_list);
}

struct asv_info *asv_get(enum asv_type_id target_type)
{
	if (likely((unsigned int)target_type < MAX_ASV_MEMBERS))
		return asv_members[target_type];
	return NULL;
}

static inline unsigned int apply_efeasv_voltage(enum asv_type_id target_type,
						unsigned int target_freq,
						unsigned int base_volt)
{
	unsigned int total_uv = 0;

	if (unlikely(!efeasv_enable || base_volt <= SAFE_MIN_VOLT_UV))
		return base_volt;

	if (target_type == ID_ARM) {
		total_uv = arm_uv_uv;
		if (target_freq < 1900000 && efe_cpu_load < race_load_thresh) {
			total_uv += race_to_sleep_uv;
			race_sleep_hits++;
		}
	} else if (target_type == ID_G3D) {
		total_uv = gpu_uv_uv;
	} else if (target_type == ID_MIF) {
		total_uv = mif_uv_uv;
	}

	if (unlikely(total_uv > MAX_SAFE_UV_CAP))
		total_uv = MAX_SAFE_UV_CAP;

	return (base_volt > total_uv + SAFE_MIN_VOLT_UV) ?
		(base_volt - total_uv) : SAFE_MIN_VOLT_UV;
}

unsigned int get_match_volt(enum asv_type_id target_type, unsigned int target_freq)
{
	struct asv_info *info = asv_get(target_type);
	unsigned int i;

	if (unlikely(!info))
		return 0;

	for (i = 0; i < info->dvfs_level_nr; i++) {
		if (info->asv_volt[i].asv_freq == target_freq)
			return apply_efeasv_voltage(target_type, target_freq,
					info->asv_volt[i].asv_value);
	}

	return apply_efeasv_voltage(target_type, target_freq,
			info->max_volt_value);
}

unsigned int get_match_abb(enum asv_type_id target_type, unsigned int target_freq)
{
	struct asv_info *info = asv_get(target_type);
	unsigned int i;

	if (unlikely(!info || !info->asv_abb))
		return ABB_X100;

	for (i = 0; i < info->dvfs_level_nr; i++) {
		if (info->asv_abb[i].asv_freq == target_freq)
			return info->asv_abb[i].asv_value;
	}

	return ABB_X100;
}

unsigned int set_match_abb(enum asv_type_id target_type, unsigned int target_abb)
{
	struct asv_info *info = asv_get(target_type);

	if (likely(info && info->abb_info)) {
		info->abb_info->target_abb = target_abb;
		info->abb_info->set_target_abb(info);
	}
	return 0;
}

static int __init asv_init(void)
{
	struct asv_common *common;
	struct asv_info *info;
	int ret;

	common = kzalloc(sizeof(struct asv_common), GFP_KERNEL);
	if (!common)
		return -ENOMEM;

	ret = exynos5420_init_asv(common);
	if (ret || (common->init && common->init()) ||
	    !common->regist_asv_member || common->regist_asv_member()) {
		kfree(common);
		return -EINVAL;
	}

	list_for_each_entry(info, &asv_list, node) {
		info->result_asv_grp = info->ops->get_asv_group(common);
		pr_info("EfeASV: %s silicon group is %d\n",
			info->name, info->result_asv_grp);
		info->ops->set_asv_info(info, false);
		if (info->abb_info)
			info->abb_info->set_target_abb(info);
	}

	pr_info("EfeASV: O(1) Race-to-Sleep voltage engine active\n");
	kfree(common);
	return 0;
}
arch_initcall_sync(asv_init);

module_param_named(efeasv_enable, efeasv_enable, int, S_IRUGO | S_IWUSR);
module_param_named(arm_uv_uv, arm_uv_uv, uint, S_IRUGO | S_IWUSR);
module_param_named(race_to_sleep_uv, race_to_sleep_uv, uint, S_IRUGO | S_IWUSR);
module_param_named(race_load_thresh, race_load_thresh, uint, S_IRUGO | S_IWUSR);
module_param_named(gpu_uv_uv, gpu_uv_uv, uint, S_IRUGO | S_IWUSR);
module_param_named(mif_uv_uv, mif_uv_uv, uint, S_IRUGO | S_IWUSR);
module_param_named(race_sleep_hits, race_sleep_hits, uint, S_IRUGO);
