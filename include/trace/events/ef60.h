/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Pantech ef60 (MSM8974): events for the stall recorder (init.ef60.rc, ftrace
 * instance "ef60venus"). A CPU that stops inside a register access to a block
 * without clock, or inside a call into the secure world, answers no interrupt
 * and no backtrace IPI; the last event in its own per-CPU buffer is the only
 * record of where it was.
 */
#undef TRACE_SYSTEM
#define TRACE_SYSTEM ef60

#if !defined(_TRACE_EF60_H) || defined(TRACE_HEADER_MULTI_READ)
#define _TRACE_EF60_H

#include <linux/tracepoint.h>

/* a step of the venus power path: emitted right before the hardware is touched */
TRACE_EVENT(ef60_venus_step,
	TP_PROTO(const char *step, int val),
	TP_ARGS(step, val),
	TP_STRUCT__entry(
		__string(step, step)
		__field(int, val)
	),
	TP_fast_assign(
		__assign_str(step);
		__entry->val = val;
	),
	TP_printk("%s %d", __get_str(step), __entry->val)
);

/* a command for the venus firmware, before the soft interrupt register is written */
TRACE_EVENT(ef60_venus_cmd,
	TP_PROTO(u32 pkt_type, bool suspended, bool power_enabled, bool kick),
	TP_ARGS(pkt_type, suspended, power_enabled, kick),
	TP_STRUCT__entry(
		__field(u32, pkt_type)
		__field(bool, suspended)
		__field(bool, power_enabled)
		__field(bool, kick)
	),
	TP_fast_assign(
		__entry->pkt_type = pkt_type;
		__entry->suspended = suspended;
		__entry->power_enabled = power_enabled;
		__entry->kick = kick;
	),
	TP_printk("pkt=0x%x suspended=%d power=%d kick=%d", __entry->pkt_type,
		  __entry->suspended, __entry->power_enabled, __entry->kick)
);

/* a legacy SCM call: done=0 before the SMC instruction, done=1 after it returned */
TRACE_EVENT(ef60_scm,
	TP_PROTO(u32 svc, u32 cmd, int done, long ret),
	TP_ARGS(svc, cmd, done, ret),
	TP_STRUCT__entry(
		__field(u32, svc)
		__field(u32, cmd)
		__field(int, done)
		__field(long, ret)
	),
	TP_fast_assign(
		__entry->svc = svc;
		__entry->cmd = cmd;
		__entry->done = done;
		__entry->ret = ret;
	),
	TP_printk("svc=0x%x cmd=0x%x %s ret=%ld", __entry->svc, __entry->cmd,
		  __entry->done ? "out" : "in", __entry->ret)
);

#endif /* _TRACE_EF60_H */

/* This part must be outside protection */
#include <trace/define_trace.h>
