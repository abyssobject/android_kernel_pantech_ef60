// SPDX-License-Identifier: GPL-2.0
/*
 * Pantech ef60: keep the reason of a panic in pstore.
 *
 * panic() runs the panic notifiers before kmsg_dump(). With ftrace_dump_on_oops
 * (the stall recorder instances of init.msm8974.rc) the trace notifier prints
 * the trace buffers into the kernel log at that point, and the 128 KiB dmesg
 * record that pstore saves afterwards holds only the end of that dump: the
 * panic message and the backtrace are not in it. A record found on 2026-12-21
 * ("Panic#1 Part1", uptime 85 s) is 1967 trace lines and nothing else, and the
 * console log of that boot had been overwritten by the boots after it, so the
 * cause of that panic cannot be told any more.
 *
 * Save one record from a notifier that runs before the trace one. panic()
 * still saves its own afterwards, as another record (the trace dump).
 */
#include <linux/init.h>
#include <linux/kmsg_dump.h>
#include <linux/limits.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/panic_notifier.h>

static int ef60_panic_record(struct notifier_block *nb, unsigned long event,
			     void *buf)
{
	kmsg_dump_desc(KMSG_DUMP_PANIC, buf);
	return NOTIFY_DONE;
}

static struct notifier_block ef60_panic_record_nb = {
	.notifier_call = ef60_panic_record,
	.priority = INT_MAX,	/* the trace dump is INT_MAX - 1 */
};

static int __init ef60_panic_record_init(void)
{
	if (of_machine_is_compatible("pantech,ef60"))
		atomic_notifier_chain_register(&panic_notifier_list,
					       &ef60_panic_record_nb);
	return 0;
}
device_initcall(ef60_panic_record_init);
