/* linux/arch/arm/mach-exynos4/platsmp.c
 *
 * Copyright (c) 2010-2011 Samsung Electronics Co., Ltd.
 *		http://samsung.com
 *
 * Cloned from linux/arch/arm/mach-vexpress/platsmp.c
 *
 *  Copyright (C) 2002 ARM Ltd.
 *  All Rights Reserved
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
*/

#include <linux/init.h>
#include <linux/errno.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/jiffies.h>
#include <linux/smp.h>
#include <linux/io.h>
#include <linux/clk.h>
#include <linux/err.h>

#include <asm/cacheflush.h>
#include <asm/hardware/gic.h>
#include <asm/smp_plat.h>
#include <asm/smp_scu.h>
#include <asm/bL_entry.h>

#include <mach/hardware.h>
#include <mach/regs-clock.h>
#include <mach/regs-pmu.h>
#include <mach/smc.h>

#include <plat/cpu.h>
#ifdef CONFIG_WATCHDOG
#include <plat/regs-watchdog.h>
#endif

extern void exynos4_secondary_startup(void);

struct _cpu_boot_info {
	void __iomem *boot_base;
	void __iomem *power_base;
};

struct _cpu_boot_info cpu_boot_info[NR_CPUS];

volatile int pen_release = -1;

static void write_pen_release(int val)
{
	pen_release = val;
	smp_wmb();
	__cpuc_flush_dcache_area((void *)&pen_release, sizeof(pen_release));
	outer_clean_range(__pa(&pen_release), __pa(&pen_release + 1));
}

static void __iomem *scu_base_addr(void)
{
	return (void __iomem *)(S5P_VA_SCU);
}

static DEFINE_SPINLOCK(boot_lock);

void __cpuinit platform_secondary_init(unsigned int cpu)
{
	gic_secondary_init(0);
	write_pen_release(-1);

#ifdef CONFIG_ARM_TRUSTZONE
		if (!soc_is_exynos5420())
		clear_boot_flag(cpu, HOTPLUG);
#endif

	spin_lock(&boot_lock);
	spin_unlock(&boot_lock);
}

void change_power_base(unsigned int cpu, void __iomem *base)
{
	cpu_boot_info[cpu].power_base = base;
}

void change_all_power_base_to(unsigned int cluster)
{
	int i;
	int offset = 0;

	if (!soc_is_exynos5410() && !soc_is_exynos5420())
		return;

	if (soc_is_exynos5410()) {
		if (samsung_rev() < EXYNOS5410_REV_1_0) {
			if (cluster == 0)
				offset = 4;
		} else {
			if (cluster != 0)
				offset = 4;
		}
	} else {
		if (cluster)
			offset = 4;
	}

	for (i = 0; i < 4; i++) {
		cpu_boot_info[i].power_base =
			EXYNOS_ARM_CORE_CONFIGURATION(offset + i);
	}
}

static int exynos_power_up_cpu(unsigned int cpu)
{
	unsigned int timeout;
	unsigned int val;
	void __iomem *power_base;
	unsigned int target_cluster = (cpu_logical_map(cpu) >> 8) & 0xf;

	power_base = cpu_boot_info[cpu].power_base;
	if (power_base == 0)
		return -EPERM;

#ifndef CONFIG_BL_SWITCHER
	/* Release KFC (Cortex-A7) ACE/ATB bus isolation and enable Common & L2 domains */
	if (soc_is_exynos5420() && cpu == 4) {
		void __iomem *common_cfg = EXYNOS_COMMON_CONFIGURATION(target_cluster);
		void __iomem *l2_cfg = EXYNOS_L2_CONFIGURATION(target_cluster);
		unsigned int lpi = __raw_readl(EXYNOS5420_LPI_MASK0);
		unsigned int cgdis1 = __raw_readl(EXYNOS5420_SFR_AXI_CGDIS1_REG);

		if (cgdis1 & EXYNOS5420_ACE_KFC) {
			cgdis1 &= ~EXYNOS5420_ACE_KFC;
			__raw_writel(cgdis1, EXYNOS5420_SFR_AXI_CGDIS1_REG);
		}

		if (lpi & (EXYNOS5420_ACE_KFC | EXYNOS5420_ATB_KFC)) {
			lpi &= ~(EXYNOS5420_ACE_KFC | EXYNOS5420_ATB_KFC);
			__raw_writel(lpi, EXYNOS5420_LPI_MASK0);
			mdelay(1);
		}

		__raw_writel(EXYNOS5_USE_SC_FEEDBACK, EXYNOS_COMMON_OPTION(target_cluster));
		__raw_writel(EXYNOS5_USE_SC_FEEDBACK, EXYNOS_L2_OPTION(target_cluster));

		if ((__raw_readl(common_cfg + 0x4) & EXYNOS_CORE_LOCAL_PWR_EN) !=
		    EXYNOS_CORE_LOCAL_PWR_EN) {
			__raw_writel(EXYNOS_CORE_LOCAL_PWR_EN, common_cfg);
			mdelay(1);
		}
		if ((__raw_readl(l2_cfg + 0x4) & EXYNOS_L2_COMMON_PWR_EN) !=
		    EXYNOS_L2_COMMON_PWR_EN) {
			__raw_writel(EXYNOS_L2_COMMON_PWR_EN, l2_cfg);
			mdelay(1);
		}
	}
#endif

	val = __raw_readl(power_base + 0x4);
	if (!(val & EXYNOS_CORE_LOCAL_PWR_EN)) {
		if (soc_is_exynos5420() && cpu >= 4) {
			__raw_writel(EXYNOS5_USE_SC_FEEDBACK, power_base + 0x8);
#ifdef CONFIG_ARM_TRUSTZONE
			__raw_writel(virt_to_phys(exynos4_secondary_startup), S5P_VA_SYSRAM_NS + 0x1C);
			__raw_writel(virt_to_phys(exynos4_secondary_startup), S5P_VA_SYSRAM_NS + 0xE0);
#endif
		}
		__raw_writel(EXYNOS_CORE_LOCAL_PWR_EN, power_base);

		/* wait max 10 ms until cpu is on */
		timeout = 10;
		while (timeout) {
			val = __raw_readl(power_base + 0x4);

			if ((val & EXYNOS_CORE_LOCAL_PWR_EN) ==
			     EXYNOS_CORE_LOCAL_PWR_EN)
				break;

			mdelay(1);
			timeout--;
		}

		if (timeout == 0) {
			printk(KERN_ERR "cpu%d power up failed", cpu);
			return -ETIMEDOUT;
		}
	}

	return 0;
}

int __cpuinit boot_secondary(unsigned int cpu, struct task_struct *idle)
{
	unsigned long timeout;
	int ret;

	spin_lock(&boot_lock);

#ifdef CONFIG_WATCHDOG
	if (soc_is_exynos5250())
		watchdog_save();
#endif

	ret = exynos_power_up_cpu(cpu);
	if (ret) {
		spin_unlock(&boot_lock);
		return ret;
	}

	write_pen_release(cpu_logical_map(cpu));

	timeout = jiffies + (1 * HZ);
	while (time_before(jiffies, timeout)) {
		smp_rmb();

#ifdef CONFIG_ARM_TRUSTZONE
		if (soc_is_exynos4210() || soc_is_exynos4212() ||
			soc_is_exynos5250())
			exynos_smc(SMC_CMD_CPU1BOOT, 0, 0, 0);
		else if (soc_is_exynos4412())
			exynos_smc(SMC_CMD_CPU1BOOT, cpu, 0, 0);
#endif
		__raw_writel(virt_to_phys(exynos4_secondary_startup),
			cpu_boot_info[cpu].boot_base);
		if (soc_is_exynos5420() && cpu >= 4) {
			unsigned int intr_spread;

			__raw_writel(virt_to_phys(exynos4_secondary_startup),
				S5P_VA_SYSRAM_NS + 0x24);
			__raw_writel(0xFCBA0D10,
				S5P_VA_SYSRAM_NS + 0x20);

			intr_spread = __raw_readl(EXYNOS5410_ARM_INTR_SPREAD_ENABLE);
			intr_spread |= (0x1 << cpu);
			__raw_writel(intr_spread, EXYNOS5410_ARM_INTR_SPREAD_ENABLE);
		}

#ifdef CONFIG_WATCHDOG
		if (soc_is_exynos5250())
			watchdog_restore();
#endif

		if (soc_is_exynos5410() || soc_is_exynos5420())
			dsb_sev();
		else
			arm_send_ping_ipi(cpu);

		if (pen_release == -1)
			if (soc_is_exynos5420() && cpu >= 4)
				__raw_writel(0x0, S5P_VA_SYSRAM_NS + 0x20);
			break;

		udelay(10);
	}

	spin_unlock(&boot_lock);

	return pen_release != -1 ? -ENOSYS : 0;
}

void __init smp_init_cpus(void)
{
	void __iomem *scu_base = scu_base_addr();
	unsigned int i, ncores;

	if (soc_is_exynos4210() || soc_is_exynos4212() ||
	    soc_is_exynos5250())
		ncores = 2;
	else if (soc_is_exynos4412() || soc_is_exynos5410())
		ncores = 4;
	else if (soc_is_exynos5420()) {
#ifdef CONFIG_BL_SWITCHER
		ncores = 4;
#else
		unsigned int boot_cluster = (read_cpuid_mpidr() >> 8) & 0xf;
		ncores = 8;
		for (i = 0; i < 8; i++) {
			unsigned int cl = (i < 4) ? boot_cluster : !boot_cluster;
			cpu_logical_map(i) = (cl << 8) | (i & 0x3);
		}
#endif
	} else
		ncores = scu_base ? scu_get_core_count(scu_base) : 1;

	/* sanity check */
	if (ncores > nr_cpu_ids) {
		pr_warn("SMP: %u cores greater than maximum (%u), clipping\n",
			ncores, nr_cpu_ids);
		ncores = nr_cpu_ids;
	}

	for (i = 0; i < ncores; i++)
		set_cpu_possible(i, true);

	set_smp_cross_call(gic_raise_softirq);
}

void __init platform_smp_prepare_cpus(unsigned int max_cpus)
{
	int i;

	if (soc_is_exynos4210() || soc_is_exynos4212() || soc_is_exynos4412())
		scu_enable(scu_base_addr());

	for (i = 1; i < max_cpus; i++) {
		int pwr_offset = 0;

#ifdef CONFIG_ARM_TRUSTZONE
		cpu_boot_info[i].boot_base = S5P_VA_SYSRAM_NS + 0x1C;
#else
		if (soc_is_exynos4210() &&
			(samsung_rev() >= EXYNOS4210_REV_1_1))
			cpu_boot_info[i].boot_base = EXYNOS_INFORM5;
		else
			cpu_boot_info[i].boot_base = S5P_VA_SYSRAM;
#endif
		if (soc_is_exynos4412())
			cpu_boot_info[i].boot_base += (0x4 * i);
		else if (soc_is_exynos5410()) {
			int cluster_id = read_cpuid_mpidr() & 0x100;
			if (samsung_rev() < EXYNOS5410_REV_1_0) {
				if (cluster_id == 0)
					pwr_offset = 4;
			} else {
				if (cluster_id != 0)
					pwr_offset = 4;
			}
		} else if (soc_is_exynos5420()) {
			int cluster_id = read_cpuid_mpidr() & 0x100;
#ifndef CONFIG_ARM_TRUSTZONE
			cpu_boot_info[i].boot_base += (0x4 * i);
#endif
#ifdef CONFIG_BL_SWITCHER
			if (cluster_id != 0)
				pwr_offset = 4;
#else
			if (cluster_id != 0)
				pwr_offset = (i < 4) ? 4 : -4;
			else
				pwr_offset = 0;
#endif
		}

		cpu_boot_info[i].power_base =
			EXYNOS_ARM_CORE_CONFIGURATION(i + pwr_offset);
	}
}
