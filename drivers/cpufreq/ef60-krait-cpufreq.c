// SPDX-License-Identifier: GPL-2.0
/*
 * CPU frequency scaling for the Pantech IM-A900 (ef60, MSM8974 v2.2, Krait 400).
 *
 * Everything here follows the stock 3.4 kernel of this phone
 * (arch/arm/mach-msm/clock-krait.c, clock-krait-8974.c, msm8974.dtsi):
 *  - HFPLL registers, config value 0x04D0405D, user value 0x8, VCO switch
 *    above 1248 MHz, lock = STATUS bit 16, enable sequence 0x2 -> 0x6 -> 0x7;
 *  - CPU clock mux in the L2 indirect register 0x4501 + 0x1000 * cpu:
 *    primary (bits 1:0) 1 = HFPLL, 0 = secondary; secondary (bits 3:2)
 *    2 = aux (gpll0 / 2 = 300 MHz); the same value goes to the LPL copy 8 bits up;
 *  - frequency steps and voltages of the speed1-pvs1-bin-v0 table plus the
 *    Pantech +25 mV.
 *
 * The CPU rail (pm8841 S5 gang) is NOT written by this driver. A step is only
 * offered when the voltage the boot loader left on the rail, read back from
 * the PMIC, already covers the stock requirement for it.
 *
 * Without ef60_krait_cpufreq.enable=1 nothing is changed: the driver only
 * prints the state it finds.
 */
#define pr_fmt(fmt) "ef60-cpufreq: " fmt

#include <linux/cpufreq.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/spmi.h>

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
/* stock hfpll_fmax[]: above this the HFPLL needs CX at NORMAL or higher */
#define HFPLL_SVS_MAX_KHZ	998400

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

static bool enable;
module_param(enable, bool, 0444);
static unsigned int max_khz = 960000;
module_param(max_khz, uint, 0444);
static unsigned int start_ms = 12000;
module_param(start_ms, uint, 0444);

/* drivers/pmdomain/qcom/ef60_gx_vote.c */
extern bool ef60_cx_nominal_voted;

static const phys_addr_t hfpll_phys[NR_KRAIT] = {
	0xf908a000, 0xf909a000, 0xf90aa000, 0xf90ba000,
};

/* stock qcom,speed1-pvs1-bin-v0 rows that run from the HFPLL directly */
static const struct {
	unsigned int khz;
	unsigned int uv;	/* table value, without the +25 mV */
} stock_tbl[] = {
	{  576000, 775000 },
	{  652800, 785000 },
	{  729600, 795000 },
	{  806400, 805000 },
	{  883200, 815000 },
	{  960000, 825000 },
	{ 1036800, 835000 },
	{ 1113600, 850000 },
	{ 1190400, 860000 },
	{ 1267200, 870000 },
};
#define STOCK_UV_ADD		25000

static void __iomem *hfpll[NR_KRAIT];
static unsigned int cur_khz[NR_KRAIT];
static unsigned int rail_uv;
static struct cpufreq_frequency_table freq_tbl[ARRAY_SIZE(stock_tbl) + 1];
static DEFINE_SPINLOCK(ef60_lock);

static void ef60_mux_set(int cpu, int shift, u32 sel)
{
	u32 v = krait_get_l2_indirect_reg(MUX_REG(cpu));

	v &= ~(0x3 << shift);
	v |= sel << shift;
	v &= ~(0x3 << (shift + LPL_SHIFT));
	v |= sel << (shift + LPL_SHIFT);
	krait_set_l2_indirect_reg(MUX_REG(cpu), v);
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

static int ef60_set_khz(int cpu, unsigned int khz)
{
	void __iomem *base = hfpll[cpu];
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
		cur_khz[cpu] = AUX_KHZ;
		ret = -EIO;
		goto out;
	}
	writel_relaxed(0x7, base + HFPLL_MODE);
	mb();

	ef60_mux_set(cpu, PRI_SHIFT, PRI_SEL_HFPLL);
	cur_khz[cpu] = khz;
out:
	spin_unlock_irqrestore(&ef60_lock, flags);
	if (ret)
		pr_err("cpu%d: HFPLL did not lock at %u kHz, staying at 300 MHz\n", cpu, khz);
	return ret;
}

static int ef60_target_index(struct cpufreq_policy *policy, unsigned int index)
{
	return ef60_set_khz(policy->cpu, freq_tbl[index].frequency);
}

static unsigned int ef60_get(unsigned int cpu)
{
	return cpu < NR_KRAIT ? cur_khz[cpu] : 0;
}

static int ef60_cpu_init(struct cpufreq_policy *policy)
{
	unsigned int cpu = policy->cpu, khz;
	int i, top = 0;

	if (cpu >= NR_KRAIT)
		return -ENODEV;

	for (i = 0; freq_tbl[i].frequency != CPUFREQ_TABLE_END; i++)
		top = i;

	khz = ef60_read_khz(cpu);
	for (i = 0; freq_tbl[i].frequency != CPUFREQ_TABLE_END; i++)
		if (freq_tbl[i].frequency == khz)
			break;
	if (freq_tbl[i].frequency == CPUFREQ_TABLE_END) {
		/* not on a table step (e.g. still on the boot source): go to the top step */
		int ret = ef60_set_khz(cpu, freq_tbl[top].frequency);

		if (ret)
			return ret;
	} else {
		cur_khz[cpu] = khz;
	}

	policy->freq_table = freq_tbl;
	policy->cpuinfo.transition_latency = 100 * NSEC_PER_USEC;
	return 0;
}

static struct cpufreq_driver ef60_cpufreq_driver = {
	.name		= "ef60-krait",
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= ef60_target_index,
	.get		= ef60_get,
	.init		= ef60_cpu_init,
};

static void ef60_show_state(struct seq_file *s)
{
	int cpu;

	for (cpu = 0; cpu < NR_KRAIT; cpu++) {
		u32 mux = krait_get_l2_indirect_reg(MUX_REG(cpu));
		void __iomem *b = hfpll[cpu];

		if (s)
			seq_printf(s, "cpu%d mux %08x hfpll mode %x L %x user %x status %x cur %u\n",
				   cpu, mux, readl_relaxed(b + HFPLL_MODE),
				   readl_relaxed(b + HFPLL_L), readl_relaxed(b + HFPLL_USER),
				   readl_relaxed(b + HFPLL_STATUS), cur_khz[cpu]);
		else
			pr_info("cpu%d mux %08x hfpll mode %x L %x user %x status %x\n",
				cpu, mux, readl_relaxed(b + HFPLL_MODE),
				readl_relaxed(b + HFPLL_L), readl_relaxed(b + HFPLL_USER),
				readl_relaxed(b + HFPLL_STATUS));
	}
	if (s)
		seq_printf(s, "l2 mux %08x rail %u uV\n",
			   krait_get_l2_indirect_reg(L2_MUX_REG), rail_uv);
	else
		pr_info("l2 mux %08x\n", krait_get_l2_indirect_reg(L2_MUX_REG));
}

static int ef60_state_show(struct seq_file *s, void *unused)
{
	ef60_show_state(s);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ef60_state);

/* voltage the boot loader left on the pm8841 S5 gang, 0 if it cannot be read */
static unsigned int ef60_read_rail_uv(void)
{
	struct device_node *np;
	struct spmi_device *sdev = NULL;
	struct regmap *map;
	unsigned int range, vset;
	u32 sid;

	for_each_compatible_node(np, NULL, "qcom,pm8841") {
		if (!of_property_read_u32(np, "reg", &sid) && sid == 5) {
			sdev = spmi_find_device_by_of_node(np);
			of_node_put(np);
			break;
		}
	}
	if (!sdev)
		return 0;
	map = dev_get_regmap(&sdev->dev, NULL);
	if (!map || regmap_read(map, PM8841_S5_RANGE, &range) ||
	    regmap_read(map, PM8841_S5_VSET, &vset)) {
		put_device(&sdev->dev);
		return 0;
	}
	put_device(&sdev->dev);
	pr_info("pm8841 S5 range %u vset 0x%02x\n", range, vset);
	/* FTSMPS range 0: 5 mV per step from 0 (stock setpoint = uV / 5000) */
	return range == 0 ? vset * 5000 : 0;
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
	efuse = ioremap(EFUSE_PHYS, 8);
	if (!efuse)
		return -ENOMEM;
	e0 = readl_relaxed(efuse);
	e1 = readl_relaxed(efuse + 4);
	iounmap(efuse);
	/* stock clock-krait-8974.c get_krait_bin_format_b() */
	speed = e0 & 0x7;
	pvs = ((e0 >> 6) & 0x7) | ((e0 >> 31) << 3);
	pvs_ver = (e0 >> 4) & 0x3;
	pr_info("efuse %08x %08x: speed%u-pvs%u-v%u (speed blown %u, pvs blown %u)\n",
		e0, e1, speed, pvs, pvs_ver, !!(e0 & BIT(3)), !!(e1 & BIT(21)));

	rail_uv = ef60_read_rail_uv();
	pr_info("CPU rail (pm8841 S5 gang) at boot: %u uV\n", rail_uv);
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
	if (!rail_uv) {
		pr_err("CPU rail voltage unknown, scaling refused\n");
		return 0;
	}
	schedule_delayed_work(&ef60_register_work, msecs_to_jiffies(start_ms));
	return 0;
}

/*
 * Registered late (start_ms) so that the CX corner vote of ef60_gx_vote is
 * already in place: the HFPLLs need CX at NORMAL above 998.4 MHz.
 */
static void ef60_register(struct work_struct *work)
{
	int i, n = 0, ret;

	if (max_khz > HFPLL_SVS_MAX_KHZ && !READ_ONCE(ef60_cx_nominal_voted)) {
		pr_warn("max_khz %u capped to 960000 (no CX NORMAL vote)\n", max_khz);
		max_khz = 960000;
	}
	for (i = 0; i < ARRAY_SIZE(stock_tbl); i++) {
		if (stock_tbl[i].khz > max_khz ||
		    stock_tbl[i].uv + STOCK_UV_ADD > rail_uv)
			continue;
		freq_tbl[n].driver_data = i;
		freq_tbl[n].frequency = stock_tbl[i].khz;
		n++;
	}
	freq_tbl[n].frequency = CPUFREQ_TABLE_END;
	if (!n) {
		pr_err("no stock step fits %u uV, scaling refused\n", rail_uv);
		return;
	}
	pr_info("%d steps, %u..%u kHz, rail stays at %u uV\n", n,
		freq_tbl[0].frequency, freq_tbl[n - 1].frequency, rail_uv);
	ret = cpufreq_register_driver(&ef60_cpufreq_driver);
	if (ret)
		pr_err("cpufreq_register_driver: %d\n", ret);
}
late_initcall(ef60_krait_cpufreq_init);
