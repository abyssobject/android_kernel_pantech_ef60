// SPDX-License-Identifier: GPL-2.0
/*
 * CPU frequency scaling for the Pantech IM-A900 (ef60, MSM8974 v2.2, Krait 400).
 *
 * Everything here follows the stock 3.4 kernel of this phone
 * (arch/arm/mach-msm/clock-krait.c, clock-krait-8974.c, krait-regulator.c,
 * spm-v2.c, msm8974.dtsi, msm8974-v2-pm.dtsi):
 *  - HFPLL registers, config value 0x04D0405D, user value 0x8, VCO switch
 *    above 1248 MHz, lock = STATUS bit 16, enable sequence 0x2 -> 0x6 -> 0x7;
 *  - CPU clock mux in the L2 indirect register 0x4501 + 0x1000 * cpu:
 *    primary (bits 1:0) 1 = HFPLL, 0 = secondary; secondary (bits 3:2)
 *    2 = aux (gpll0 / 2 = 300 MHz); the same value goes to the LPL copy 8 bits up;
 *  - frequency steps and voltages of the speed1-pvs1-bin-v0 table plus the
 *    Pantech +25 mV;
 *  - CPU rail = pm8841 S5..S8 gang, set through the L2/APCS SAW2 (0xf9012000):
 *    RST = 1, VCTL bits 7:0 = uV / 5000 on port 0, wait until PMIC_STS bits 7:0
 *    show the value, then 1 us per 2395 uV of rise before the clock goes up.
 *    Voltage up before frequency up, frequency down before voltage down.
 *
 * Module parameters (all read-only after boot):
 *  enable=1  scale at all; without it the driver only prints what it finds.
 *  volt=1    write the CPU rail. Without it a step is only offered when the
 *            voltage the boot loader left already covers its stock requirement.
 *  max_khz   highest step to offer.
 *  cx_turbo=1 request CX SUPER_TURBO when the stock tables want it (L2 above
 *            1113.6 MHz, CPU above 1996.8 MHz); without it the L2 clock stops
 *            at 1036.8 MHz and the CPUs at 1958.4 MHz.
 * The L2 clock follows the fastest CPU with the stock table value.
 * The rail is never set below the boot voltage and never above the highest
 * value of the stock table for the offered steps.
 */
#define pr_fmt(fmt) "ef60-cpufreq: " fmt

#include <linux/cpufreq.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device/driver.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_qos.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/spmi.h>
#include <linux/syscore_ops.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#include <asm/krait-l2-accessors.h>

#define NR_KRAIT		4
#define REF_KHZ			19200

#define HFPLL_MODE		0x00
#define HFPLL_L			0x04
#define HFPLL_M			0x08
#define HFPLL_N			0x0c
#define HFPLL_USER		0x10
#define HFPLL_CONFIG		0x14
#define HFPLL_STATUS		0x1c
#define HFPLL_LOCK		BIT(16)
#define HFPLL_CONFIG_VAL	0x04d0405d
#define HFPLL_USER_VAL		0x8
#define HFPLL_USER_VCO		0x00100000
#define HFPLL_LOW_VCO_MAX_KHZ	1248000
/* stock hfpll_fmax[]: 998.4 MHz at CX SVS_SOC, 1996.8 MHz at CX NORMAL */
#define HFPLL_SVS_MAX_KHZ	998400
#define HFPLL_NORMAL_MAX_KHZ	1996800

#define MUX_REG(cpu)		(0x4501 + 0x1000 * (cpu))
#define L2_MUX_REG		0x500
#define PRI_SHIFT		0
#define SEC_SHIFT		2
#define LPL_SHIFT		8
#define PRI_SEL_SEC		0
#define PRI_SEL_HFPLL		1
#define SEC_SEL_AUX		2
#define AUX_KHZ			300000

#define EFUSE_PHYS		0xfc4b80b0
#define PM8841_S5_RANGE		0x2040
#define PM8841_S5_VSET		0x2041

/* L2/APCS SAW2 v2 (stock msm_spm_reg_offsets_v2 and the qcom,spm@f9012000 node) */
#define SAW_PHYS		0xf9012000
#define SAW_ID			0x04
#define SAW_CFG			0x08
#define SAW_PMIC_STS		0x14
#define SAW_RST			0x18
#define SAW_VCTL		0x1c
#define SAW_AVS_CTL		0x20
#define SAW_AVS_LIMIT		0x24
#define SAW_AVS_DLY		0x28
#define SAW_AVS_HYST		0x2c
#define SAW_SPM_DLY		0x34
#define SAW_PMIC_DATA_0		0x40
#define SAW_PMIC_DATA_1		0x44
#define SAW_CFG_VAL		0x14
#define SAW_SPM_DLY_VAL		0x3c102800
#define SAW_PMIC_DATA_0_VAL	0x02030080
#define SAW_PMIC_DATA_1_VAL	0x00030000
#define SAW_VCTL_TIMEOUT_US	50
#define SAW_PORT_VCTL		0
#define SAW_PORT_PHASE		1
#define PMIC_STEP_UV		5000
#define SLEW_UV_PER_US		2395

/*
 * Backstop only. The CPUs are cooling devices of the thermal framework
 * (CPUFREQ_IS_COOLING_DEV): the cpuN-thermal zones of the board DT throttle
 * step by step from their passive trip and let go as soon as the temperature
 * is back under the trip. This poll is what the stock msm-thermal did, with
 * its numbers (limit 90 C, hysteresis 10, two steps per second), for the case
 * that the framework does not hold the temperature (measured with an emulated
 * temperature: step_wise adds no step while the temperature does not rise),
 * and for a sensor that cannot be read. It used to be the only control, at
 * 80 C: measured 2026-12-10, four busy threads stayed capped at 1728 MHz with
 * the CPUs at 71-73 C, because the cap only came back at 70 C.
 *
 * A CPU whose policy has no cooling device (the registration failed) is not
 * throttled by the framework at all: then this poll keeps the 80 C it had as
 * the only control.
 */
#define THERM_LIMIT_MC		90000
#define THERM_LIMIT_NOCDEV_MC	80000
#define THERM_HYST_MC		10000
#define THERM_STEP		2
#define THERM_POLL_MS		1000

static bool enable;
module_param(enable, bool, 0444);
static bool volt;
module_param(volt, bool, 0444);
static bool cx_turbo;
module_param(cx_turbo, bool, 0444);
static unsigned int max_khz = 960000;
module_param(max_khz, uint, 0444);

/* drivers/pmdomain/qcom/ef60_gx_vote.c */
extern bool ef60_cx_nominal_voted;
int ef60_cx_vote_bind(void);

static const phys_addr_t hfpll_phys[NR_KRAIT] = {
	0xf908a000, 0xf909a000, 0xf90aa000, 0xf90ba000,
};

/*
 * The steps the stock cpufreq driver uses (qcom,msm-cpufreq qcom,cpufreq-table:
 * CPU kHz, L2 kHz) that run from an HFPLL directly, with the voltage of the
 * same frequency in qcom,speed1-pvs1-bin-v0.
 */
static const struct {
	unsigned int khz;
	unsigned int uv;	/* table value, without the +25 mV */
	unsigned int l2_khz;
} stock_tbl[] = {
	{  729600,  795000,  576000 },
	{  883200,  815000,  576000 },
	{  960000,  825000,  960000 },
	{ 1036800,  835000, 1036800 },
	{ 1190400,  860000, 1036800 },
	{ 1267200,  870000, 1267200 },
	{ 1497600,  905000, 1497600 },
	{ 1574400,  920000, 1574400 },
	{ 1728000,  950000, 1651200 },
	{ 1958400,  995000, 1728000 },
	{ 2265600, 1050000, 1728000 },
};
#define STOCK_UV_ADD		25000
/* stock qcom,l2-fmax: 1113.6 MHz at CX NORMAL, 1804.8 MHz at CX SUPER_TURBO */
#define L2_NORMAL_MAX_KHZ	1113600
#define L2_NORMAL_CAP_KHZ	1036800	/* highest stock L2 step below that */
#define CX_NORMAL		4
#define CX_SUPER_TURBO		6

static void __iomem *hfpll[NR_KRAIT];
static void __iomem *hfpll_l2;
static unsigned int l2_cur_khz;
static unsigned int cx_level = CX_NORMAL;
static bool cx_turbo_ok;
static void __iomem *saw;
static struct regmap *pmic_map;
static unsigned int cur_khz[NR_KRAIT];
static unsigned int need_uv[NR_KRAIT];
static unsigned int boot_uv;		/* rail voltage found at boot = floor */
static unsigned int rail_uv;		/* rail voltage now */
static unsigned int rail_max_uv;	/* highest value this boot may write */
static bool volt_ok;
static struct cpufreq_frequency_table freq_tbl[ARRAY_SIZE(stock_tbl) + 1];
static int tbl_top;
static DEFINE_SPINLOCK(ef60_lock);
static DEFINE_MUTEX(ef60_rail_lock);

static struct freq_qos_request therm_req[NR_KRAIT];
static bool therm_req_on[NR_KRAIT];
static struct thermal_zone_device *therm_tz[NR_KRAIT];
static int therm_cap;			/* index into freq_tbl */
static int therm_last_mc;
static int therm_limit_mc;

static unsigned int ef60_uv_for(unsigned int khz)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(stock_tbl); i++)
		if (stock_tbl[i].khz == khz)
			return stock_tbl[i].uv + STOCK_UV_ADD;
	return 0;
}

/* cpu < 0: the L2 mux, which has no LPL copy */
static void ef60_mux_set(int cpu, int shift, u32 sel)
{
	u32 reg = cpu < 0 ? L2_MUX_REG : MUX_REG(cpu);
	u32 v = krait_get_l2_indirect_reg(reg);

	v &= ~(0x3 << shift);
	v |= sel << shift;
	if (cpu >= 0) {
		v &= ~(0x3 << (shift + LPL_SHIFT));
		v |= sel << (shift + LPL_SHIFT);
	}
	krait_set_l2_indirect_reg(reg, v);
	/* stock: wait for the switch to complete */
	mb();
	udelay(1);
}

static unsigned int ef60_read_khz(int cpu)
{
	u32 v = krait_get_l2_indirect_reg(MUX_REG(cpu));

	if (((v >> PRI_SHIFT) & 0x3) == PRI_SEL_HFPLL &&
	    readl_relaxed(hfpll[cpu] + HFPLL_MODE) == 0x7)
		return readl_relaxed(hfpll[cpu] + HFPLL_L) * REF_KHZ;
	return 0;
}

/* cpu < 0: the L2 clock */
static int ef60_set_khz(int cpu, unsigned int khz)
{
	void __iomem *base = cpu < 0 ? hfpll_l2 : hfpll[cpu];
	unsigned long flags;
	u32 user = HFPLL_USER_VAL;
	int i, ret = 0;

	spin_lock_irqsave(&ef60_lock, flags);

	/* run from the 300 MHz aux source while the HFPLL is reprogrammed */
	ef60_mux_set(cpu, SEC_SHIFT, SEC_SEL_AUX);
	ef60_mux_set(cpu, PRI_SHIFT, PRI_SEL_SEC);

	writel_relaxed(0, base + HFPLL_MODE);
	if (khz > HFPLL_LOW_VCO_MAX_KHZ)
		user |= HFPLL_USER_VCO;
	writel_relaxed(HFPLL_CONFIG_VAL, base + HFPLL_CONFIG);
	writel_relaxed(0, base + HFPLL_M);
	writel_relaxed(1, base + HFPLL_N);
	writel_relaxed(user, base + HFPLL_USER);
	writel_relaxed(khz / REF_KHZ, base + HFPLL_L);

	/* disable bypass, 10 us, release reset, wait for lock, enable output */
	writel_relaxed(0x2, base + HFPLL_MODE);
	mb();
	udelay(10);
	writel_relaxed(0x6, base + HFPLL_MODE);
	for (i = 0; i < 2000; i++) {
		if (readl_relaxed(base + HFPLL_STATUS) & HFPLL_LOCK)
			break;
		udelay(1);
	}
	if (i == 2000) {
		/* no lock: leave the PLL off and stay on the aux source */
		writel_relaxed(0, base + HFPLL_MODE);
		khz = AUX_KHZ;
		ret = -EIO;
	} else {
		writel_relaxed(0x7, base + HFPLL_MODE);
		mb();
		ef60_mux_set(cpu, PRI_SHIFT, PRI_SEL_HFPLL);
	}
	if (cpu < 0)
		l2_cur_khz = khz;
	else
		cur_khz[cpu] = khz;
	spin_unlock_irqrestore(&ef60_lock, flags);
	if (ret)
		pr_err("%s%d: HFPLL did not lock, staying at 300 MHz\n", cpu < 0 ? "l2 " : "cpu", cpu);
	return ret;
}

/* drivers/pmdomain/qcom/ef60_gx_vote.c */
int ef60_cx_vote_level(unsigned int level);

/* called with ef60_rail_lock held; CX corner the clocks need (stock hfpll_fmax[], l2-fmax) */
static int ef60_cx_set(unsigned int level)
{
	int ret;

	if (level == cx_level)
		return 0;
	if (level > CX_NORMAL && !cx_turbo_ok)
		return -EINVAL;
	ret = ef60_cx_vote_level(level);
	if (ret) {
		pr_err("CX level %u: %d\n", level, ret);
		if (level > cx_level)
			cx_turbo_ok = false;
		return ret;
	}
	cx_level = level;
	return 0;
}

/* lowest CX corner another clock asks for (MMSS AXI above its NOMINAL fmax) */
static unsigned int cx_floor = CX_NORMAL;

static unsigned int ef60_cx_need(unsigned int cpu_max_khz, unsigned int l2_khz)
{
	unsigned int need = cpu_max_khz > HFPLL_NORMAL_MAX_KHZ || l2_khz > L2_NORMAL_MAX_KHZ ?
			    CX_SUPER_TURBO : CX_NORMAL;

	return max(need, cx_floor);
}

/*
 * Stock update_l2_bw(): after a CPU clock change the L2 clock goes to the
 * table value of the fastest CPU. Called with ef60_rail_lock held.
 */
static void ef60_l2_update(void)
{
	unsigned int top = 0, l2 = 0;
	int i;

	for (i = 0; i < NR_KRAIT; i++)
		top = max(top, cur_khz[i]);
	for (i = 0; i < ARRAY_SIZE(stock_tbl); i++)
		if (stock_tbl[i].khz <= top)
			l2 = stock_tbl[i].l2_khz;
	if (!l2)
		return;
	if (l2 > L2_NORMAL_CAP_KHZ && (!cx_turbo_ok || ef60_cx_set(CX_SUPER_TURBO)))
		l2 = L2_NORMAL_CAP_KHZ;
	if (l2 != l2_cur_khz)
		ef60_set_khz(-1, l2);
	/* drop the CX corner again once neither the L2 nor a CPU needs it */
	if (cx_level != ef60_cx_need(top, l2_cur_khz) && cx_level > CX_NORMAL)
		ef60_cx_set(ef60_cx_need(top, l2_cur_khz));
}

/* hold CX at @level or above (4 = NORMAL, 6 = SUPER_TURBO); mdp5_kms.c, may sleep */
int ef60_cx_floor(unsigned int level);
int ef60_cx_floor(unsigned int level)
{
	unsigned int top = 0;
	int i, ret;

	if (level < CX_NORMAL || level > CX_SUPER_TURBO)
		return -EINVAL;
	mutex_lock(&ef60_rail_lock);
	if (level > CX_NORMAL && !cx_turbo_ok) {
		mutex_unlock(&ef60_rail_lock);
		return -EPERM;
	}
	cx_floor = level;
	for (i = 0; i < NR_KRAIT; i++)
		top = max(top, cur_khz[i]);
	ret = ef60_cx_set(ef60_cx_need(top, l2_cur_khz));
	if (ret)
		cx_floor = CX_NORMAL;
	mutex_unlock(&ef60_rail_lock);
	return ret;
}

/* rail voltage as the PMIC reports it, 0 if it cannot be read */
static unsigned int ef60_pmic_read_uv(void)
{
	unsigned int range, vset;

	if (!pmic_map || regmap_read(pmic_map, PM8841_S5_RANGE, &range) ||
	    regmap_read(pmic_map, PM8841_S5_VSET, &vset))
		return 0;
	/* FTSMPS range 0: 5 mV per step from 0 (stock setpoint = uV / 5000) */
	return range == 0 ? vset * PMIC_STEP_UV : 0;
}

/* stock msm_spm_drv_set_vdd(): returns 0 once PMIC_STS shows the level */
static int ef60_saw_set_vsel(u32 vsel)
{
	u32 v;
	int t;

	writel_relaxed(1, saw + SAW_RST);
	v = readl_relaxed(saw + SAW_VCTL);
	v &= ~0x700ff;
	v |= vsel | (SAW_PORT_VCTL << 16);
	writel_relaxed(v, saw + SAW_VCTL);
	writel_relaxed(SAW_PMIC_DATA_0_VAL, saw + SAW_PMIC_DATA_0);
	writel_relaxed(SAW_PMIC_DATA_1_VAL, saw + SAW_PMIC_DATA_1);
	for (t = SAW_VCTL_TIMEOUT_US; t; t--) {
		if ((readl_relaxed(saw + SAW_PMIC_STS) & 0xff) == vsel)
			return 0;
		udelay(1);
	}
	return -EIO;
}

/* stock msm_spm_drv_set_pmic_data(): a port other than VCTL, wait for the PMIC FSM to idle */
static int ef60_saw_set_port(u32 port, u32 data)
{
	u32 v;
	int t;

	v = readl_relaxed(saw + SAW_VCTL);
	v &= ~0x700ff;
	v |= (data & 0xff) | (port << 16);
	writel_relaxed(v, saw + SAW_VCTL);
	mb();
	for (t = SAW_VCTL_TIMEOUT_US; t; t--) {
		if (((readl_relaxed(saw + SAW_PMIC_STS) >> 16) & 0x3) == 0)
			return 0;
		udelay(1);
	}
	return -EIO;
}

/* called with ef60_rail_lock held */
static int ef60_rail_set(unsigned int uv)
{
	unsigned int old = rail_uv, got;
	int ret;

	if (uv == rail_uv)
		return 0;
	if (uv < boot_uv || uv > rail_max_uv || uv % PMIC_STEP_UV)
		return -EINVAL;

	ret = ef60_saw_set_vsel(uv / PMIC_STEP_UV);
	got = ef60_pmic_read_uv();
	if (got != uv) {
		pr_err("rail: asked %u uV, PMIC reports %u uV (saw %d), voltage scaling off\n",
		       uv, got, ret);
		if (got)
			rail_uv = got;
		volt_ok = false;
		return -EIO;
	}
	rail_uv = uv;
	if (uv > old) {
		/* stock krait_voltage_increase(): let the rail settle before the clock rises */
		mb();
		udelay(DIV_ROUND_UP(uv - old, SLEW_UV_PER_US));
	}
	return 0;
}

static unsigned int ef60_rail_want(void)
{
	unsigned int want = boot_uv;
	int i;

	for (i = 0; i < NR_KRAIT; i++)
		want = max(want, need_uv[i]);
	return want;
}

static int ef60_target_index(struct cpufreq_policy *policy, unsigned int index)
{
	unsigned int cpu = policy->cpu, khz = freq_tbl[index].frequency;
	unsigned int new_need = max(ef60_uv_for(khz), boot_uv), old_need, want;
	int ret;

	mutex_lock(&ef60_rail_lock);
	old_need = need_uv[cpu];
	if (new_need > rail_uv) {
		if (!volt_ok) {
			ret = -EINVAL;
			goto out;
		}
		/* raise the rail first, to what all CPUs need with this one at the new step */
		need_uv[cpu] = new_need;
		ret = ef60_rail_set(ef60_rail_want());
		if (ret) {
			need_uv[cpu] = old_need;
			goto out;
		}
	}
	/* stock: the HFPLL needs CX SUPER_TURBO above 1996.8 MHz, raised before the clock */
	if (khz > HFPLL_NORMAL_MAX_KHZ) {
		ret = ef60_cx_set(CX_SUPER_TURBO);
		if (ret) {
			need_uv[cpu] = old_need;
			goto lower;
		}
	}
	ret = ef60_set_khz(cpu, khz);
	if (ret) {
		/* the CPU is on the 300 MHz source now; keep what the rail had */
		need_uv[cpu] = max(old_need, new_need);
		goto out;
	}
	need_uv[cpu] = new_need;
	ef60_l2_update();
lower:
	want = ef60_rail_want();
	if (volt_ok && want < rail_uv)
		ef60_rail_set(want);
out:
	mutex_unlock(&ef60_rail_lock);
	return ret;
}

static unsigned int ef60_get(unsigned int cpu)
{
	return cpu < NR_KRAIT ? cur_khz[cpu] : 0;
}

static int ef60_cpu_init(struct cpufreq_policy *policy)
{
	unsigned int cpu = policy->cpu, khz;
	int i, safe = 0;

	if (cpu >= NR_KRAIT)
		return -ENODEV;

	/* highest step the rail covers as it is now */
	for (i = 0; i <= tbl_top; i++)
		if (ef60_uv_for(freq_tbl[i].frequency) <= boot_uv)
			safe = i;

	khz = ef60_read_khz(cpu);
	for (i = 0; i <= tbl_top; i++)
		if (freq_tbl[i].frequency == khz)
			break;
	if (i > tbl_top) {
		/* not on a table step (e.g. still on the boot source): go to a step the boot voltage covers */
		int ret;

		mutex_lock(&ef60_rail_lock);
		ret = ef60_set_khz(cpu, freq_tbl[safe].frequency);
		if (!ret)
			ef60_l2_update();
		mutex_unlock(&ef60_rail_lock);
		if (ret)
			return ret;
	} else {
		cur_khz[cpu] = khz;
	}

	policy->freq_table = freq_tbl;
	policy->cpuinfo.transition_latency = 100 * NSEC_PER_USEC;

	if (freq_qos_add_request(&policy->constraints, &therm_req[cpu], FREQ_QOS_MAX,
				 freq_tbl[READ_ONCE(therm_cap)].frequency) >= 0)
		therm_req_on[cpu] = true;
	return 0;
}

static void ef60_cpu_exit(struct cpufreq_policy *policy)
{
	unsigned int cpu = policy->cpu;

	if (cpu < NR_KRAIT && therm_req_on[cpu]) {
		therm_req_on[cpu] = false;
		freq_qos_remove_request(&therm_req[cpu]);
	}
}

static struct cpufreq_driver ef60_cpufreq_driver = {
	.name		= "ef60-krait",
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK | CPUFREQ_IS_COOLING_DEV,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= ef60_target_index,
	.get		= ef60_get,
	.init		= ef60_cpu_init,
	.exit		= ef60_cpu_exit,
};

/* Frequency cap by CPU temperature, two table steps per second like the stock msm-thermal. */
static void ef60_therm_poll(struct work_struct *work);
static DECLARE_DELAYED_WORK(ef60_therm_work, ef60_therm_poll);

/* 90 C behind the thermal framework, 80 C when a running CPU is not a cooling device */
static int ef60_therm_limit(void)
{
	int i, limit = THERM_LIMIT_MC;

	for (i = 0; i < NR_KRAIT; i++) {
		struct cpufreq_policy *policy = cpufreq_cpu_get(i);

		if (!policy)
			continue;
		if (!policy_is_inactive(policy) && !policy->cdev)
			limit = THERM_LIMIT_NOCDEV_MC;
		cpufreq_cpu_put(policy);
	}
	return limit;
}

static void ef60_therm_poll(struct work_struct *work)
{
	int i, t, hot = INT_MIN, cap = therm_cap;
	const int limit = ef60_therm_limit();

	for (i = 0; i < NR_KRAIT; i++)
		if (therm_tz[i] && !thermal_zone_get_temp(therm_tz[i], &t))
			hot = max(hot, t);
	therm_last_mc = hot;
	therm_limit_mc = limit;
	if (hot == INT_MIN) {
		/* no reading: fall back to what the boot voltage covers */
		for (cap = tbl_top; cap > 0; cap--)
			if (ef60_uv_for(freq_tbl[cap].frequency) <= boot_uv)
				break;
	} else if (hot >= limit) {
		cap = max(cap - THERM_STEP, 0);
	} else if (hot <= limit - THERM_HYST_MC) {
		cap = min(cap + THERM_STEP, tbl_top);
	}
	if (cap != therm_cap) {
		if (cap < therm_cap && (therm_cap == tbl_top || cap == 0))
			pr_info("thermal: %d mC, max %u kHz\n", hot, freq_tbl[cap].frequency);
		WRITE_ONCE(therm_cap, cap);
		for (i = 0; i < NR_KRAIT; i++)
			if (therm_req_on[i])
				freq_qos_update_request(&therm_req[i], freq_tbl[cap].frequency);
	}
	schedule_delayed_work(&ef60_therm_work, msecs_to_jiffies(THERM_POLL_MS));
}

static void ef60_show_state(struct seq_file *s)
{
	int cpu;

	for (cpu = 0; cpu < NR_KRAIT; cpu++) {
		u32 mux = krait_get_l2_indirect_reg(MUX_REG(cpu));
		void __iomem *b = hfpll[cpu];

		if (s)
			seq_printf(s, "cpu%d mux %08x hfpll mode %x L %x user %x status %x cur %u need %u\n",
				   cpu, mux, readl_relaxed(b + HFPLL_MODE),
				   readl_relaxed(b + HFPLL_L), readl_relaxed(b + HFPLL_USER),
				   readl_relaxed(b + HFPLL_STATUS), cur_khz[cpu], need_uv[cpu]);
		else
			pr_info("cpu%d mux %08x hfpll mode %x L %x user %x status %x\n",
				cpu, mux, readl_relaxed(b + HFPLL_MODE),
				readl_relaxed(b + HFPLL_L), readl_relaxed(b + HFPLL_USER),
				readl_relaxed(b + HFPLL_STATUS));
	}
	if (s) {
		seq_printf(s, "l2 mux %08x hfpll mode %x L %x user %x status %x cur %u cx %u\n",
			   krait_get_l2_indirect_reg(L2_MUX_REG),
			   readl_relaxed(hfpll_l2 + HFPLL_MODE), readl_relaxed(hfpll_l2 + HFPLL_L),
			   readl_relaxed(hfpll_l2 + HFPLL_USER),
			   readl_relaxed(hfpll_l2 + HFPLL_STATUS), l2_cur_khz, cx_level);
		seq_printf(s, "rail %u uV (pmic %u, boot %u, max %u) volt %d\n", rail_uv,
			   ef60_pmic_read_uv(), boot_uv, rail_max_uv, volt_ok);
		if (saw)
			seq_printf(s, "saw cfg %x sts %x vctl %x data0 %x data1 %x\n",
				   readl_relaxed(saw + SAW_CFG), readl_relaxed(saw + SAW_PMIC_STS),
				   readl_relaxed(saw + SAW_VCTL), readl_relaxed(saw + SAW_PMIC_DATA_0),
				   readl_relaxed(saw + SAW_PMIC_DATA_1));
		seq_printf(s, "thermal %d mC cap %u kHz limit %d mC\n", therm_last_mc,
			   freq_tbl[therm_cap].frequency, therm_limit_mc);
	} else {
		pr_info("l2 mux %08x\n", krait_get_l2_indirect_reg(L2_MUX_REG));
	}
}

static int ef60_state_show(struct seq_file *s, void *unused)
{
	ef60_show_state(s);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ef60_state);

static void ef60_find_pmic(void)
{
	struct device_node *np;
	struct spmi_device *sdev = NULL;
	u32 sid;

	for_each_compatible_node(np, NULL, "qcom,pm8841") {
		if (!of_property_read_u32(np, "reg", &sid) && sid == 5) {
			sdev = spmi_find_device_by_of_node(np);
			of_node_put(np);
			break;
		}
	}
	if (sdev)
		pmic_map = dev_get_regmap(&sdev->dev, NULL);	/* the PMIC device stays */
}

/*
 * Stock SAW init values, then a write of the voltage the rail already has:
 * voltage scaling is only used when that round trip is confirmed both by the
 * SAW status and by the PMIC register.
 */
static bool ef60_saw_init(void)
{
	u32 id;
	int ret;

	saw = ioremap(SAW_PHYS, 0x1000);
	if (!saw)
		return false;
	id = readl_relaxed(saw + SAW_ID);
	if (!(id & BIT(2))) {
		pr_err("saw: no PMIC arbiter (id %08x)\n", id);
		return false;
	}
	writel_relaxed(SAW_CFG_VAL, saw + SAW_CFG);
	writel_relaxed(0, saw + SAW_AVS_CTL);
	writel_relaxed(0, saw + SAW_AVS_HYST);
	writel_relaxed(0, saw + SAW_AVS_LIMIT);
	writel_relaxed(0, saw + SAW_AVS_DLY);
	writel_relaxed(SAW_SPM_DLY_VAL, saw + SAW_SPM_DLY);
	writel_relaxed(SAW_PMIC_DATA_0_VAL, saw + SAW_PMIC_DATA_0);
	writel_relaxed(SAW_PMIC_DATA_1_VAL, saw + SAW_PMIC_DATA_1);
	mb();

	ret = ef60_saw_set_vsel(boot_uv / PMIC_STEP_UV);
	pr_info("saw: same-value write %u uV: ret %d, sts %08x, pmic %u uV\n", boot_uv, ret,
		readl_relaxed(saw + SAW_PMIC_STS), ef60_pmic_read_uv());
	if (ret || ef60_pmic_read_uv() != boot_uv)
		return false;

	/* stock runs up to 4 phases under load (register value = count - 1) */
	ret = ef60_saw_set_port(SAW_PORT_PHASE, 3);
	pr_info("saw: 4 phases: ret %d, pmic %u uV\n", ret, ef60_pmic_read_uv());
	if (ret || ef60_pmic_read_uv() != boot_uv)
		return false;
	return true;
}

static void ef60_register(struct work_struct *work);
static DECLARE_DELAYED_WORK(ef60_register_work, ef60_register);

static int __init ef60_krait_cpufreq_init(void)
{
	void __iomem *efuse;
	u32 e0, e1, speed, pvs, pvs_ver;
	int i;

	if (!of_machine_is_compatible("pantech,ef60"))
		return 0;

	for (i = 0; i < NR_KRAIT; i++) {
		hfpll[i] = ioremap(hfpll_phys[i], 0x20);
		if (!hfpll[i])
			return -ENOMEM;
	}
	hfpll_l2 = ioremap(0xf9016000, 0x20);
	efuse = ioremap(EFUSE_PHYS, 8);
	if (!efuse || !hfpll_l2)
		return -ENOMEM;
	if ((krait_get_l2_indirect_reg(L2_MUX_REG) & 0x3) == PRI_SEL_HFPLL &&
	    readl_relaxed(hfpll_l2 + HFPLL_MODE) == 0x7)
		l2_cur_khz = readl_relaxed(hfpll_l2 + HFPLL_L) * REF_KHZ;
	e0 = readl_relaxed(efuse);
	e1 = readl_relaxed(efuse + 4);
	iounmap(efuse);
	/* stock clock-krait-8974.c get_krait_bin_format_b() */
	speed = e0 & 0x7;
	pvs = ((e0 >> 6) & 0x7) | ((e0 >> 31) << 3);
	pvs_ver = (e0 >> 4) & 0x3;
	pr_info("efuse %08x %08x: speed%u-pvs%u-v%u (speed blown %u, pvs blown %u)\n",
		e0, e1, speed, pvs, pvs_ver, !!(e0 & BIT(3)), !!(e1 & BIT(21)));

	ef60_find_pmic();
	boot_uv = rail_uv = ef60_pmic_read_uv();
	pr_info("CPU rail (pm8841 S5 gang) at boot: %u uV\n", boot_uv);
	ef60_show_state(NULL);
	debugfs_create_file("ef60_krait", 0444, NULL, NULL, &ef60_state_fops);

	if (!enable) {
		pr_info("scaling not enabled, nothing changed\n");
		return 0;
	}
	/* the table in this file is the speed1-pvs1-v0 one only */
	if (speed != 1 || pvs != 1 || pvs_ver != 0 || !(e0 & BIT(3)) || !(e1 & BIT(21))) {
		pr_err("not a speed1-pvs1-v0 part, scaling refused\n");
		return 0;
	}
	if (!boot_uv || boot_uv % PMIC_STEP_UV) {
		pr_err("CPU rail voltage unknown, scaling refused\n");
		return 0;
	}
	schedule_delayed_work(&ef60_register_work, 0);
	return 0;
}

/*
 * System sleep with the cores off ("deep"): the vendor takes the CPU and L2
 * clocks off their HFPLLs first (msm_pm_power_collapse() -> ramp_down_last_cpu:
 * the primary mux goes to its safe parent, the secondary mux on the 300 MHz
 * aux source, and the unused HFPLL is switched off) and brings them back on
 * the way out. Same here, with the steps ef60_set_khz() already uses while it
 * reprograms an HFPLL. Runs as a syscore operation: one core left, interrupts
 * off; s2idle does not come through here and keeps its clocks.
 */
static unsigned int park_khz[NR_KRAIT], park_l2_khz;

static void ef60_park(int cpu)
{
	void __iomem *base = cpu < 0 ? hfpll_l2 : hfpll[cpu];
	unsigned long flags;

	spin_lock_irqsave(&ef60_lock, flags);
	ef60_mux_set(cpu, SEC_SHIFT, SEC_SEL_AUX);
	ef60_mux_set(cpu, PRI_SHIFT, PRI_SEL_SEC);
	writel_relaxed(0, base + HFPLL_MODE);
	mb();
	if (cpu < 0)
		l2_cur_khz = AUX_KHZ;
	else
		cur_khz[cpu] = AUX_KHZ;
	spin_unlock_irqrestore(&ef60_lock, flags);
}

static int ef60_syscore_suspend(void *data)
{
	int i;

	for (i = 0; i < NR_KRAIT; i++) {
		park_khz[i] = cur_khz[i];
		if (park_khz[i] > AUX_KHZ)
			ef60_park(i);
	}
	park_l2_khz = l2_cur_khz;
	if (park_l2_khz > AUX_KHZ)
		ef60_park(-1);
	return 0;
}

static void ef60_syscore_resume(void *data)
{
	int i;

	if (park_l2_khz > AUX_KHZ)
		ef60_set_khz(-1, park_l2_khz);
	for (i = 0; i < NR_KRAIT; i++)
		if (park_khz[i] > AUX_KHZ)
			ef60_set_khz(i, park_khz[i]);
}

static const struct syscore_ops ef60_syscore_ops = {
	.suspend = ef60_syscore_suspend,
	.resume = ef60_syscore_resume,
};

static struct syscore ef60_syscore = {
	.ops = &ef60_syscore_ops,
};

/*
 * What scaling depends on, in this order: the RPM power domains and the CPU
 * thermal zones (all device probes done), then the CX corner vote, because the
 * HFPLLs need CX at NORMAL above 998.4 MHz. Until then cpu0 runs at the
 * 960 MHz and cpu1..3 at the 300 MHz the boot loader left; this was a fixed
 * delay of 12 s before, which the first half of the Android boot ran through
 * at those clocks. The RPM domains appear when its SMD channel opens, not at a
 * fixed initcall: normally before this runs, otherwise try again, like a
 * deferred probe. After DEPS_MAX_MS go on with what is there.
 */
#define DEPS_RETRY_MS	100
#define DEPS_MAX_MS	12000

static bool ef60_deps_missing(void)
{
	struct thermal_zone_device *tz = thermal_zone_get_zone_by_name("cpu0-thermal");
	int ret = ef60_cx_vote_bind();

	if (ret && ret != -EAGAIN && ret != -EPROBE_DEFER)
		pr_err("no CX corner vote: %d\n", ret);
	return ret == -EAGAIN || ret == -EPROBE_DEFER || IS_ERR(tz);
}

static void ef60_register(struct work_struct *work)
{
	static const char * const tz_name[NR_KRAIT] = {
		"cpu0-thermal", "cpu1-thermal", "cpu2-thermal", "cpu3-thermal",
	};
	unsigned int cap = max_khz;
	int i, n = 0, ret, tz = 0;
	static unsigned int waited_ms;

	wait_for_device_probe();
	if (ef60_deps_missing()) {
		if (waited_ms < DEPS_MAX_MS) {
			waited_ms += DEPS_RETRY_MS;
			schedule_delayed_work(&ef60_register_work,
					      msecs_to_jiffies(DEPS_RETRY_MS));
			return;
		}
		pr_err("RPM domain or CPU thermal zone still missing after %u ms\n",
		       waited_ms);
	}

	if (cap > HFPLL_SVS_MAX_KHZ && !READ_ONCE(ef60_cx_nominal_voted)) {
		pr_warn("max %u kHz capped to 960000 (no CX NORMAL vote)\n", cap);
		cap = 960000;
	}
	/* above 1996.8 MHz the HFPLL, above 1113.6 MHz the L2 need CX SUPER_TURBO */
	cx_turbo_ok = cx_turbo && READ_ONCE(ef60_cx_nominal_voted);
	if (cap > HFPLL_NORMAL_MAX_KHZ && !cx_turbo_ok) {
		pr_warn("max %u kHz capped to 1958400 (CX NORMAL)\n", cap);
		cap = 1958400;
	}
	if (!l2_cur_khz)
		pr_warn("L2 clock source unknown\n");
	for (i = 0; i < NR_KRAIT; i++) {
		therm_tz[i] = thermal_zone_get_zone_by_name(tz_name[i]);
		if (IS_ERR(therm_tz[i]))
			therm_tz[i] = NULL;
		else
			tz++;
	}
	if (volt) {
		if (!tz)
			pr_err("no CPU thermal zone, voltage scaling refused\n");
		else
			volt_ok = ef60_saw_init();
		pr_info("voltage scaling %s\n", volt_ok ? "on" : "off");
	}

	rail_max_uv = boot_uv;
	for (i = 0; i < ARRAY_SIZE(stock_tbl); i++) {
		unsigned int uv = stock_tbl[i].uv + STOCK_UV_ADD;

		if (stock_tbl[i].khz > cap || (uv > boot_uv && !volt_ok))
			continue;
		freq_tbl[n].driver_data = i;
		freq_tbl[n].frequency = stock_tbl[i].khz;
		rail_max_uv = max(rail_max_uv, uv);
		n++;
	}
	freq_tbl[n].frequency = CPUFREQ_TABLE_END;
	if (!n) {
		pr_err("no stock step fits %u uV, scaling refused\n", boot_uv);
		return;
	}
	tbl_top = n - 1;
	therm_cap = tbl_top;
	for (i = 0; i < NR_KRAIT; i++)
		need_uv[i] = boot_uv;
	pr_info("%d steps, %u..%u kHz, rail %u..%u uV%s\n", n, freq_tbl[0].frequency,
		freq_tbl[tbl_top].frequency, boot_uv, rail_max_uv,
		volt_ok ? "" : " (not written)");
	ret = cpufreq_register_driver(&ef60_cpufreq_driver);
	if (ret) {
		pr_err("cpufreq_register_driver: %d\n", ret);
		return;
	}
	register_syscore(&ef60_syscore);
	schedule_delayed_work(&ef60_therm_work, msecs_to_jiffies(THERM_POLL_MS));
}
late_initcall(ef60_krait_cpufreq_init);
