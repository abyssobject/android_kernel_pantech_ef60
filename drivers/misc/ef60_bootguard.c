// SPDX-License-Identifier: GPL-2.0
/*
 * Pantech ef60 (IM-A900): a boot that does not complete ends in recovery.
 *
 * The phone has no misc partition, so a failed boot cannot leave a message for
 * the bootloader, and the stock LK starts Android again after every restart. A
 * boot that stops or crashes before USB is up then repeats for ever, and the
 * only way out is the key combination.
 *
 * LK reads the restart reason from a word in IMEM, the one the reboot-mode
 * driver writes for "reboot recovery". It keeps its value over a restart that
 * nobody announced (panic, watchdog). This driver writes the recovery reason
 * when the kernel starts and takes it back when userspace reports the boot as
 * completed by writing 0 to the "armed" parameter. In between
 *  - a panic, a watchdog reset or a restart with an unknown reason
 *    ("reboot,<service>-failed") goes to recovery,
 *  - an ordinary restart does what was asked: the reboot-mode driver
 *    overwrites the word,
 *  - after "timeout" seconds the kernel panics with the blocked tasks in the
 *    log (pstore), and so restarts into recovery.
 *
 * Systems that never report a completed boot write 0 too: recovery (its init
 * script) - and the bootloader's charger mode is never guarded.
 */
#define pr_fmt(fmt) "ef60_bootguard: " fmt

#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/panic.h>
#include <linux/regmap.h>
#include <linux/sched/debug.h>
#include <linux/string.h>
#include <linux/timer.h>

#define EF60_IMEM_REASON	0x65c
#define EF60_REASON_NORMAL	0x77665501
#define EF60_REASON_RECOVERY	0x77665502

static struct regmap *imem;
static bool armed;
static DEFINE_MUTEX(guard_lock);

static unsigned int timeout = 900;
module_param(timeout, uint, 0444);
MODULE_PARM_DESC(timeout, "seconds a boot may take before the phone restarts into recovery (0: no limit)");

static void ef60_bootguard_expired(struct timer_list *t)
{
	pr_emerg("boot not completed after %u s, restarting into recovery\n", timeout);
	show_state_filter(TASK_UNINTERRUPTIBLE);
	panic("ef60_bootguard: boot not completed");
}
static DEFINE_TIMER(guard_timer, ef60_bootguard_expired);

static int ef60_bootguard_set(const char *val, const struct kernel_param *kp)
{
	bool on;
	int ret;

	ret = kstrtobool(val, &on);
	if (ret)
		return ret;
	/* only the kernel arms it, at the start of a boot */
	if (on)
		return -EINVAL;

	mutex_lock(&guard_lock);
	if (armed) {
		timer_delete_sync(&guard_timer);
		ret = regmap_write(imem, EF60_IMEM_REASON, EF60_REASON_NORMAL);
		armed = false;
		pr_info("boot completed, guard off (%d)\n", ret);
	}
	mutex_unlock(&guard_lock);
	return ret;
}

static const struct kernel_param_ops ef60_bootguard_ops = {
	.set = ef60_bootguard_set,
	.get = param_get_bool,
};
module_param_cb(armed, &ef60_bootguard_ops, &armed, 0644);
MODULE_PARM_DESC(armed, "write 0 when the boot has completed");

static int __init ef60_bootguard_init(void)
{
	int ret;

	if (!of_machine_is_compatible("pantech,ef60") ||
	    strstr(saved_command_line, "androidboot.mode=charger"))
		return 0;

	imem = syscon_regmap_lookup_by_compatible("qcom,msm8974-imem");
	if (IS_ERR(imem)) {
		pr_err("no IMEM: %ld\n", PTR_ERR(imem));
		return 0;
	}
	ret = regmap_write(imem, EF60_IMEM_REASON, EF60_REASON_RECOVERY);
	if (ret) {
		pr_err("IMEM write: %d\n", ret);
		return 0;
	}
	armed = true;
	if (timeout)
		mod_timer(&guard_timer, jiffies + secs_to_jiffies(timeout));
	pr_info("armed, %u s for the boot\n", timeout);
	return 0;
}
subsys_initcall(ef60_bootguard_init);
