// SPDX-License-Identifier: GPL-2.0-only
/*
 * CPU clock of the Samsung Exynos5515 (Exynos W920), and with it the memory
 * clock (MIF) and, if wanted, the bus clock (INT)
 *
 * Copyright (c) 2026 Vicy-DE <maier_victor@web.de>
 *
 * All clocks are set by the ACPM firmware, which sets the voltage from its own
 * table, too. This driver only asks for levels of that table, and for none
 * above those the bootloader has set (START_*). It never touches a voltage.
 *
 * The memory clock is held at the level that Samsung's kernel wants at least
 * for a CPU clock: it goes up before the CPU does, and down after it.
 *
 * After the first request without an answer nothing is sent any more, until the
 * next restart. The order above makes sure that the clocks fit then, too.
 *
 * Before a restart, a power off and kexec, and when the module is removed, all
 * clocks go back to where the bootloader had them. A panic does not do that.
 *
 * There is no alias: load it by hand after exynos-mailbox and acpm-protocol.
 */

#include <linux/cpufreq.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/reboot.h>
#include <linux/sizes.h>
#include <linux/units.h>
#include <linux/workqueue.h>

#define ACPM_DVFS_CHANNEL	0

/* clocks as left by the bootloader, in kHz: the upper limits of this driver */
#define START_CPU		1000000
#define START_MIF		2093000
#define START_INT		533000

/* the lowest CPU clock used here; it needs only the lowest memory clock */
#define CPU_LOWEST		533000
#define CPU_LOW			667000

/* table of the firmware in the SRAM of the ACPM */
#define TABLE_OFFSET		0x20000
#define TABLE_SIZE		SZ_8K
#define TABLE_HEADER		24
#define MAX_LEVELS		16

enum domain_id { D_CPU, D_MIF, D_INT, D_COUNT };

struct domain {
	const char *name;
	unsigned int id;		/* number in the firmware */
	unsigned int start;
	bool announce;			/* wants to be told the start level */
	bool announced;
	unsigned int now;
	unsigned int num;
	unsigned int levels[MAX_LEVELS]; /* falling, from start on */
};

enum mode { MODE_AUTO, MODE_LOW, MODE_FULL, MODE_OFF };
static const char * const mode_names[] = { "auto", "low", "full", "off" };

enum state { ST_LOADING, ST_RUNNING, ST_NOT_RUNNING };

static struct {
	struct device *dev;
	struct acpm_handle *handle;
	struct mutex mode_lock;		/* mode, state; taken before @lock */
	struct mutex lock;		/* clocks and requests */
	struct domain dom[D_COUNT];
	struct cpufreq_frequency_table table[MAX_LEVELS + 1];
	struct freq_qos_request min_req, max_req;
	struct work_struct dead_work;
	enum mode mode;
	enum state state;
	bool dead;			/* a request had no answer */
	bool stopped;			/* restart, or the module goes */
	unsigned int requests;
	unsigned int longest_us;
} l7 = {
	.mode_lock = __MUTEX_INITIALIZER(l7.mode_lock),
	.lock = __MUTEX_INITIALIZER(l7.lock),
	.dom = {
		[D_CPU] = { .name = "CPU", .id = 2, .start = START_CPU },
		[D_MIF] = { .name = "MIF", .id = 0, .start = START_MIF, .announce = true },
		[D_INT] = { .name = "INT", .id = 1, .start = START_INT, .announce = true },
	},
};

static unsigned int mif_min;
module_param(mif_min, uint, 0444);
MODULE_PARM_DESC(mif_min, "lowest memory clock in kHz (default: only what the CPU clock wants)");

static unsigned int int_low;
module_param(int_low, uint, 0444);
MODULE_PARM_DESC(int_low, "bus clock in kHz while the CPU is at 667 MHz or below, 0 = never touch it (default)");

static unsigned int assume_mhz;
module_param(assume_mhz, uint, 0444);
MODULE_PARM_DESC(assume_mhz, "virtual machine only: CPU clock at the start, not measured");

static int l7_request(struct domain *d, unsigned int khz)
{
	const struct acpm_dvfs_ops *ops = &l7.handle->ops->dvfs;
	ktime_t t = ktime_get();
	int ret = 0;

	if (d->announce && !d->announced) {
		l7.requests++;
		ret = acpm_dvfs_init_rate(l7.handle, ACPM_DVFS_CHANNEL, d->id,
					  (unsigned long)d->start * HZ_PER_KHZ);
		d->announced = true;
		t = ktime_get();
	}
	if (!ret) {
		l7.requests++;
		ret = ops->set_rate(l7.handle, ACPM_DVFS_CHANNEL, d->id,
				    (unsigned long)khz * HZ_PER_KHZ);
	}
	if (ret) {
		l7.dead = true;
		dev_err(l7.dev, "%s %u -> %u kHz: no answer (%d), the clocks stay as they are until the next restart\n",
			d->name, d->now, khz, ret);
		schedule_work(&l7.dead_work);
		return ret;
	}

	l7.longest_us = max_t(unsigned int, l7.longest_us, ktime_us_delta(ktime_get(), t));
	WRITE_ONCE(d->now, khz);
	return 0;
}

/* the lowest level of the table that is not below khz */
static unsigned int l7_level(const struct domain *d, unsigned int khz)
{
	unsigned int i, level = d->start;

	for (i = 0; i < d->num && d->levels[i] >= khz; i++)
		level = d->levels[i];

	return level;
}

/* Samsung's device tree, dm-table: memory clock for a CPU clock */
static unsigned int l7_mif_for_cpu(unsigned int cpu)
{
	if (cpu > 1000000)
		return START_MIF;
	if (cpu > 800000)
		return 1014000;
	if (cpu > CPU_LOW)
		return 676000;
	return 421000;
}

/* memory and bus go up before the CPU and down after it */
static int l7_set(unsigned int cpu)
{
	bool full = l7.mode == MODE_FULL;
	unsigned int want[D_COUNT];
	int i, ret;

	lockdep_assert_held(&l7.lock);

	if (l7.dead)
		return -EIO;
	if (l7.stopped)
		return -ESHUTDOWN;

	want[D_CPU] = cpu;
	want[D_MIF] = full ? START_MIF :
		      l7_level(&l7.dom[D_MIF], max(l7_mif_for_cpu(cpu), mif_min));
	want[D_INT] = full || !int_low || cpu > CPU_LOW ? START_INT : int_low;

	for (i = D_MIF; i <= D_INT; i++) {
		if (want[i] <= l7.dom[i].now)
			continue;
		ret = l7_request(&l7.dom[i], want[i]);
		if (ret)
			return ret;
	}

	if (want[D_CPU] != l7.dom[D_CPU].now) {
		ret = l7_request(&l7.dom[D_CPU], want[D_CPU]);
		if (ret)
			return ret;
	}

	for (i = D_MIF; i <= D_INT; i++) {
		if (want[i] >= l7.dom[i].now)
			continue;
		ret = l7_request(&l7.dom[i], want[i]);
		if (ret)
			return ret;
	}

	return 0;
}

/* everything as the bootloader had it, and then nothing more */
static void l7_back_and_stop(const char *why)
{
	guard(mutex)(&l7.lock);

	l7.mode = MODE_FULL;
	if (l7_set(START_CPU))
		dev_err(l7.dev, "%s: clocks NOT back at the start levels\n", why);
	else
		dev_info(l7.dev, "%s: clocks back at the start levels\n", why);
	l7.stopped = true;
}

static void l7_limits(unsigned int lowest, unsigned int highest)
{
	if (!freq_qos_request_active(&l7.min_req) || !freq_qos_request_active(&l7.max_req))
		return;

	freq_qos_update_request(&l7.min_req, lowest);
	freq_qos_update_request(&l7.max_req, highest);
	/* the requests alone would act some time later */
	cpufreq_update_policy(0);
}

static int l7_use_mode(enum mode mode)
{
	bool ok;

	lockdep_assert_held(&l7.mode_lock);

	scoped_guard(mutex, &l7.lock) {
		if (l7.dead)
			return -EIO;
		l7.mode = mode;
	}

	l7_limits(mode == MODE_FULL ? START_CPU : CPU_LOWEST,
		  mode == MODE_LOW ? CPU_LOWEST : START_CPU);

	/* the memory clock depends on the mode, even if the CPU clock stays */
	guard(mutex)(&l7.lock);
	l7_set(l7.dom[D_CPU].now);
	if (l7.dead)
		return -EIO;

	/* limits of somebody else can be in the way */
	ok = mode == MODE_AUTO ||
	     l7.dom[D_CPU].now == (mode == MODE_LOW ? CPU_LOWEST : START_CPU);
	return ok ? 0 : -EBUSY;
}

/* Hold the CPU clock, so that the governor does not ask in vain for ever. */
static void l7_dead_work(struct work_struct *work)
{
	guard(mutex)(&l7.mode_lock);

	if (l7.state == ST_RUNNING)
		l7_limits(l7.dom[D_CPU].now, l7.dom[D_CPU].now);
}

static int l7_mode_set(const char *val, const struct kernel_param *kp)
{
	int mode = sysfs_match_string(mode_names, val);

	if (mode < 0)
		return mode;

	guard(mutex)(&l7.mode_lock);

	switch (l7.state) {
	case ST_LOADING:
		l7.mode = mode;
		return 0;
	case ST_RUNNING:
		/* "off" is for loading only, "full" does the same later */
		return mode == MODE_OFF ? -EINVAL : l7_use_mode(mode);
	default:
		return -ENODEV;
	}
}

static int l7_mode_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%s\n", mode_names[l7.mode]);
}

static const struct kernel_param_ops l7_mode_ops = {
	.set = l7_mode_set,
	.get = l7_mode_get,
};
module_param_cb(mode, &l7_mode_ops, NULL, 0644);
MODULE_PARM_DESC(mode, "auto: the governor decides (default), low: 533 MHz, full: clocks of the bootloader, off: do nothing (only when loading)");

static int l7_status_get(char *buf, const struct kernel_param *kp)
{
	guard(mutex)(&l7.lock);

	return sysfs_emit(buf, "%s cpu %u mif %u int %u requests %u longest %u us%s\n",
			  l7.state == ST_RUNNING ? "running" : "not running",
			  l7.dom[D_CPU].now, l7.dom[D_MIF].now, l7.dom[D_INT].now,
			  l7.requests, l7.longest_us, l7.dead ? " NO ANSWER" : "");
}

static const struct kernel_param_ops l7_status_ops = { .get = l7_status_get };
module_param_cb(status, &l7_status_ops, NULL, 0444);
MODULE_PARM_DESC(status, "clocks in kHz and number of requests");

static int l7_reboot(struct notifier_block *nb, unsigned long event, void *data)
{
	guard(mutex)(&l7.mode_lock);

	/* first the limits, so that the governor does not ask any more */
	if (l7.state == ST_RUNNING) {
		l7_use_mode(MODE_FULL);
		l7_back_and_stop("restart");
	}

	return NOTIFY_DONE;
}

/* before all others: some of them may switch parts of the system off */
static struct notifier_block l7_reboot_nb = {
	.notifier_call = l7_reboot,
	.priority = INT_MAX,
};

static int l7_cpufreq_init(struct cpufreq_policy *policy)
{
	int ret;

	/* one clock for both cores */
	cpumask_copy(policy->cpus, cpu_possible_mask);
	policy->freq_table = l7.table;
	policy->cpuinfo.transition_latency = NSEC_PER_MSEC;
	/* the memory clock takes 0.6 ms, and the CPU waits for it */
	policy->transition_delay_us = 20 * USEC_PER_MSEC;

	ret = freq_qos_add_request(&policy->constraints, &l7.min_req, FREQ_QOS_MIN,
				   l7.mode == MODE_FULL ? START_CPU : CPU_LOWEST);
	if (ret < 0)
		return ret;

	ret = freq_qos_add_request(&policy->constraints, &l7.max_req, FREQ_QOS_MAX,
				   l7.mode == MODE_LOW ? CPU_LOWEST : START_CPU);
	if (ret < 0) {
		freq_qos_remove_request(&l7.min_req);
		return ret;
	}

	return 0;
}

static void l7_cpufreq_exit(struct cpufreq_policy *policy)
{
	freq_qos_remove_request(&l7.max_req);
	freq_qos_remove_request(&l7.min_req);
}

static int l7_cpufreq_target_index(struct cpufreq_policy *policy, unsigned int index)
{
	guard(mutex)(&l7.lock);

	return l7_set(policy->freq_table[index].frequency);
}

static unsigned int l7_cpufreq_get(unsigned int cpu)
{
	return READ_ONCE(l7.dom[D_CPU].now);
}

static struct cpufreq_driver l7_cpufreq_driver = {
	.name = "exynos5515",
	.init = l7_cpufreq_init,
	.exit = l7_cpufreq_exit,
	.verify = cpufreq_generic_frequency_table_verify,
	.target_index = l7_cpufreq_target_index,
	.get = l7_cpufreq_get,
};

/*
 * Additions that depend on each other take one cycle each. Time from the kernel
 * clock, because the bootloader leaves CNTFRQ_EL0 unset.
 */
static unsigned int __init l7_measure_mhz(void)
{
#ifdef CONFIG_ARM64
	u64 t, best = U64_MAX;
	unsigned long flags, x = 0;
	int i, j;

	for (i = 0; i < 20; i++) {
		local_irq_save(flags);
		t = ktime_get_ns();
		isb();
		/* 16 KB of code, so that it stays in the instruction cache */
		for (j = 0; j < 4; j++)
			asm volatile(".rept 4000\n add %0, %0, #1\n .endr" : "+r" (x));
		isb();
		t = ktime_get_ns() - t;
		local_irq_restore(flags);
		best = min(best, t);
	}

	return best ? div64_u64(16000ULL * NSEC_PER_USEC, best) : 0;
#else
	return 0;
#endif
}

static int __init l7_read_levels(void __iomem *base, struct domain *d)
{
	void __iomem *head = base + d->id * TABLE_HEADER;
	unsigned int num = (readl(head) >> 8) & 0xff;
	unsigned int init = readl(head + 8) & 0xff;
	unsigned int off = readl(head + 20) & 0xffff;
	unsigned int i, khz, last = UINT_MAX;

	if (!num || num > MAX_LEVELS || init >= num || !IS_ALIGNED(off, 4) ||
	    off + num * 8 > TABLE_SIZE)
		return dev_err_probe(l7.dev, -EINVAL, "%s: no valid table\n", d->name);

	/* pairs of kHz and uV */
	khz = readl(base + off + init * 8);
	if (khz != d->start)
		return dev_err_probe(l7.dev, -EINVAL, "%s: starts at %u kHz, not at %u\n",
				     d->name, khz, d->start);

	d->num = 0;
	for (i = init; i < num; i++) {
		khz = readl(base + off + i * 8);
		if (!khz || khz >= last)
			return dev_err_probe(l7.dev, -EINVAL, "%s: table not in order\n", d->name);
		d->levels[d->num++] = khz;
		last = khz;
	}

	d->now = d->start;
	return 0;
}

static int __init l7_read_table(struct device_node *np)
{
	struct device_node *sram __free(device_node) = of_parse_phandle(np, "shmem", 0);
	void __iomem *base;
	struct resource res;
	int i, ret;

	ret = sram ? of_address_to_resource(sram, 0, &res) : -ENODEV;
	if (ret)
		return ret;
	if (resource_size(&res) < TABLE_OFFSET + TABLE_SIZE)
		return -EINVAL;

	base = ioremap(res.start + TABLE_OFFSET, TABLE_SIZE);
	if (!base)
		return -ENOMEM;

	for (i = 0; i < D_COUNT && !ret; i++)
		ret = l7_read_levels(base, &l7.dom[i]);

	iounmap(base);
	return ret;
}

static int __init l7_check(void)
{
	const struct domain *cpu = &l7.dom[D_CPU];
	unsigned int mhz = assume_mhz ?: l7_measure_mhz();
	unsigned int i, n = 0;

	/* e.g. another module has changed the clocks already */
	if (abs((int)mhz - START_CPU / 1000) > START_CPU / 1000 / 25)
		return dev_err_probe(l7.dev, -EBUSY,
				     "the CPU runs at %u MHz, not at %u, nothing changed\n",
				     mhz, START_CPU / 1000);

	if (mif_min && (mif_min > START_MIF || l7_level(&l7.dom[D_MIF], mif_min) != mif_min))
		return dev_err_probe(l7.dev, -EINVAL, "mif_min=%u is not a level\n", mif_min);
	if (int_low && (int_low > START_INT || l7_level(&l7.dom[D_INT], int_low) != int_low))
		return dev_err_probe(l7.dev, -EINVAL, "int_low=%u is not a level\n", int_low);
	if (l7_level(cpu, CPU_LOWEST) != CPU_LOWEST)
		return dev_err_probe(l7.dev, -EINVAL, "the CPU has no level of %u kHz\n", CPU_LOWEST);

	for (i = cpu->num; i--; )
		if (cpu->levels[i] >= CPU_LOWEST)
			l7.table[n++].frequency = cpu->levels[i];
	l7.table[n].frequency = CPUFREQ_TABLE_END;

	return 0;
}

static int __init l7_probe(struct platform_device *pdev)
{
	struct device_node *np __free(device_node) =
		of_find_compatible_node(NULL, NULL, "samsung,exynos5515-acpm-ipc");
	int ret;

	l7.dev = &pdev->dev;
	if (!np)
		return -ENODEV;

	l7.handle = devm_acpm_get_by_node(l7.dev, np);
	if (IS_ERR(l7.handle))
		return dev_err_probe(l7.dev, PTR_ERR(l7.handle), "no ACPM\n");

	ret = l7_read_table(np) ?: l7_check();
	if (ret)
		return ret;

	ret = cpufreq_register_driver(&l7_cpufreq_driver);
	if (ret)
		return dev_err_probe(l7.dev, ret, "cpufreq\n");

	l7.state = ST_RUNNING;

	/* the governor may have left the CPU clock alone */
	scoped_guard(mutex, &l7.lock)
		l7_set(l7.dom[D_CPU].now);

	/* no error if the firmware is silent: loading again would ask again */
	dev_info(l7.dev, "mode %s, CPU %u MIF %u INT %u kHz\n", mode_names[l7.mode],
		 l7.dom[D_CPU].now, l7.dom[D_MIF].now, l7.dom[D_INT].now);
	return 0;
}

static void l7_remove(struct platform_device *pdev)
{
	scoped_guard(mutex, &l7.mode_lock) {
		l7.state = ST_NOT_RUNNING;
		cpufreq_unregister_driver(&l7_cpufreq_driver);
		l7_back_and_stop("removed");
	}
	cancel_work_sync(&l7.dead_work);
}

static struct platform_driver l7_platform_driver = {
	.driver.name = "exynos5515-cpufreq",
	.remove = l7_remove,
};

static struct platform_device *l7_pdev;

static int __init l7_init(void)
{
	int ret = 0;

	INIT_WORK(&l7.dead_work, l7_dead_work);

	if (!of_machine_is_compatible("samsung,exynos5515"))
		return -ENODEV;

	scoped_guard(mutex, &l7.mode_lock) {
		if (l7.mode == MODE_OFF) {
			l7.state = ST_NOT_RUNNING;
			pr_info("exynos5515-cpufreq: off\n");
			return 0;
		}

		l7_pdev = platform_create_bundle(&l7_platform_driver, l7_probe, NULL, 0, NULL, 0);
		if (IS_ERR(l7_pdev)) {
			l7.state = ST_NOT_RUNNING;
			ret = PTR_ERR(l7_pdev);
		}
	}

	/* both take mode_lock themselves */
	if (ret)
		cancel_work_sync(&l7.dead_work);
	else
		register_reboot_notifier(&l7_reboot_nb);

	return ret;
}
module_init(l7_init);

static void __exit l7_exit(void)
{
	if (!l7_pdev)
		return;

	unregister_reboot_notifier(&l7_reboot_nb);
	platform_device_unregister(l7_pdev);
	platform_driver_unregister(&l7_platform_driver);
}
module_exit(l7_exit);

MODULE_AUTHOR("Vicy-DE <maier_victor@web.de>");
MODULE_DESCRIPTION("Exynos5515 CPU, memory and bus clock through the ACPM firmware");
MODULE_LICENSE("GPL");
