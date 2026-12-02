// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2011-2014, The Linux Foundation. All rights reserved.
 * Copyright (c) 2014,2015, Linaro Ltd.
 *
 * SAW power controller driver
 */

#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/slab.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/err.h>
#include <linux/platform_device.h>
#include <linux/cpuidle.h>
#include <linux/cpu_pm.h>
#include <linux/module.h>
#include <linux/percpu.h>
#include <linux/suspend.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <soc/qcom/spm.h>

#include <asm/barrier.h>
#include <asm/proc-fns.h>
#include <asm/suspend.h>

#include "dt_idle_states.h"

struct cpuidle_qcom_spm_data {
	struct cpuidle_driver cpuidle_driver;
	struct spm_driver_data *spm;
};

static int qcom_pm_collapse(unsigned long int unused)
{
	qcom_scm_cpu_power_down(QCOM_SCM_CPU_PWR_DOWN_L2_ON);

	/*
	 * Returns here only if there was a pending interrupt and we did not
	 * power down as a result.
	 */
	return -1;
}

static int qcom_cpu_spc(struct spm_driver_data *drv)
{
	int ret;

	spm_set_low_power_mode(drv, PM_SLEEP_MODE_SPC);
	ret = cpu_suspend(0, qcom_pm_collapse);
	/*
	 * ARM common code executes WFI without calling into our driver and
	 * if the SPM mode is not reset, then we may accidentally power down the
	 * cpu when we intended only to gate the cpu clock.
	 * Ensure the state is set to standby before returning.
	 */
	spm_set_low_power_mode(drv, PM_SLEEP_MODE_STBY);

	return ret;
}

static __cpuidle int spm_enter_idle_state(struct cpuidle_device *dev,
					  struct cpuidle_driver *drv, int idx)
{
	struct cpuidle_qcom_spm_data *data = container_of(drv, struct cpuidle_qcom_spm_data,
							  cpuidle_driver);

	return CPU_PM_CPU_IDLE_ENTER_PARAM(qcom_cpu_spc, idx, data->spm);
}

#if defined(CONFIG_HOTPLUG_CPU) && defined(CONFIG_ARCH_QCOM)
/*
 * An offline core: standalone power collapse instead of WFI. The wake-up IPI
 * of qcom_boot_secondary() ends it; the core comes back through cpu_resume
 * and returns to qcom_cpu_die(), which hands it to secondary_start_kernel().
 * Off by default (qcom_spm.offline_spc=1): the core only waits in WFI then.
 */
static bool offline_spc;
module_param(offline_spc, bool, 0644);
MODULE_PARM_DESC(offline_spc, "power collapse offline cores instead of WFI");

static DEFINE_PER_CPU(struct spm_driver_data *, qcom_cpu_spm);
static bool qcom_spm_in_deep;

extern void qcom_smp_set_die_wait(void (*wait)(unsigned int cpu));

static void qcom_spm_die_wait(unsigned int cpu)
{
	struct spm_driver_data *spm = per_cpu(qcom_cpu_spm, cpu);

	if (!(offline_spc || READ_ONCE(qcom_spm_in_deep)) || !spm) {
		wfi();
		return;
	}

	qcom_cpu_spc(spm);
}

/*
 * "deep" system sleep (mem_sleep): the vendor's model. The secondary cores
 * are offline and power collapsed, the boot core goes down last, with the
 * interrupt controller's wake-up enabled interrupts as the way back.
 *
 * This first step ends where s2idle ends as far as the SoC goes (standalone
 * power collapse of the core, L2 in retention, no RPM sleep set), but it has
 * the single entry point the RPM assisted modes need. s2idle stays the
 * default; "deep" must be chosen in /sys/power/mem_sleep.
 */
static int qcom_spm_suspend_begin(suspend_state_t state)
{
	WRITE_ONCE(qcom_spm_in_deep, state == PM_SUSPEND_MEM);
	return 0;
}

static void qcom_spm_suspend_end(void)
{
	WRITE_ONCE(qcom_spm_in_deep, false);
}

static int qcom_spm_suspend_enter(suspend_state_t state)
{
	struct spm_driver_data *spm = per_cpu(qcom_cpu_spm, smp_processor_id());
	int ret;

	if (!spm)
		return -ENODEV;

	ret = cpu_pm_enter();
	if (ret)
		return ret;

	ret = cpu_cluster_pm_enter();
	if (!ret) {
		qcom_cpu_spc(spm);
		cpu_cluster_pm_exit();
	}
	cpu_pm_exit();

	return ret;
}

static int qcom_spm_suspend_valid(suspend_state_t state)
{
	return state == PM_SUSPEND_MEM;
}

static const struct platform_suspend_ops qcom_spm_suspend_ops = {
	.valid = qcom_spm_suspend_valid,
	.begin = qcom_spm_suspend_begin,
	.enter = qcom_spm_suspend_enter,
	.end = qcom_spm_suspend_end,
};
#endif

static struct cpuidle_driver qcom_spm_idle_driver = {
	.name = "qcom_spm",
	.owner = THIS_MODULE,
	.states[0] = {
		.enter			= spm_enter_idle_state,
		.exit_latency		= 1,
		.target_residency	= 1,
		.power_usage		= UINT_MAX,
		.name			= "WFI",
		.desc			= "ARM WFI",
	}
};

static const struct of_device_id qcom_idle_state_match[] = {
	{ .compatible = "qcom,idle-state-spc", .data = spm_enter_idle_state },
	{ },
};

static int spm_cpuidle_register(struct device *cpuidle_dev, int cpu)
{
	struct platform_device *pdev;
	struct device_node *cpu_node, *saw_node;
	struct cpuidle_qcom_spm_data *data;
	int ret;

	cpu_node = of_cpu_device_node_get(cpu);
	if (!cpu_node)
		return -ENODEV;

	saw_node = of_parse_phandle(cpu_node, "qcom,saw", 0);
	of_node_put(cpu_node);
	if (!saw_node)
		return -ENODEV;

	pdev = of_find_device_by_node(saw_node);
	of_node_put(saw_node);
	if (!pdev)
		return -ENODEV;

	data = devm_kzalloc(cpuidle_dev, sizeof(*data), GFP_KERNEL);
	if (!data) {
		put_device(&pdev->dev);
		return -ENOMEM;
	}

	data->spm = dev_get_drvdata(&pdev->dev);
	put_device(&pdev->dev);
	if (!data->spm)
		return -EINVAL;

#if defined(CONFIG_HOTPLUG_CPU) && defined(CONFIG_ARCH_QCOM)
	per_cpu(qcom_cpu_spm, cpu) = data->spm;
#endif
	data->cpuidle_driver = qcom_spm_idle_driver;
	data->cpuidle_driver.cpumask = (struct cpumask *)cpumask_of(cpu);

	ret = dt_init_idle_driver(&data->cpuidle_driver,
				  qcom_idle_state_match, 1);
	if (ret <= 0)
		return ret ? : -ENODEV;

	return cpuidle_register(&data->cpuidle_driver, NULL);
}

static int spm_cpuidle_drv_probe(struct platform_device *pdev)
{
	int cpu, ret;

	if (!qcom_scm_is_available())
		return -EPROBE_DEFER;

	ret = qcom_scm_set_warm_boot_addr(cpu_resume_arm);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "set warm boot addr failed");

	for_each_present_cpu(cpu) {
		ret = spm_cpuidle_register(&pdev->dev, cpu);
		if (ret && ret != -ENODEV) {
			dev_err(&pdev->dev,
				"Cannot register for CPU%d: %d\n", cpu, ret);
		}
	}

#if defined(CONFIG_HOTPLUG_CPU) && defined(CONFIG_ARCH_QCOM)
	qcom_smp_set_die_wait(qcom_spm_die_wait);
	if (IS_ENABLED(CONFIG_SUSPEND) && per_cpu(qcom_cpu_spm, 0))
		suspend_set_ops(&qcom_spm_suspend_ops);
#endif

	return 0;
}

static struct platform_driver spm_cpuidle_driver = {
	.probe = spm_cpuidle_drv_probe,
	.driver = {
		.name = "qcom-spm-cpuidle",
		.suppress_bind_attrs = true,
	},
};

static bool __init qcom_spm_find_any_cpu(void)
{
	struct device_node *cpu_node, *saw_node;

	for_each_of_cpu_node(cpu_node) {
		saw_node = of_parse_phandle(cpu_node, "qcom,saw", 0);
		if (of_device_is_available(saw_node)) {
			of_node_put(saw_node);
			of_node_put(cpu_node);
			return true;
		}
		of_node_put(saw_node);
	}
	return false;
}

static int __init qcom_spm_cpuidle_init(void)
{
	struct platform_device *pdev;
	int ret;

	ret = platform_driver_register(&spm_cpuidle_driver);
	if (ret)
		return ret;

	/* Make sure there is actually any CPU managed by the SPM */
	if (!qcom_spm_find_any_cpu())
		return 0;

	pdev = platform_device_register_simple("qcom-spm-cpuidle",
					       -1, NULL, 0);
	if (IS_ERR(pdev)) {
		platform_driver_unregister(&spm_cpuidle_driver);
		return PTR_ERR(pdev);
	}

	return 0;
}
device_initcall(qcom_spm_cpuidle_init);
