// SPDX-License-Identifier: GPL-2.0-only
/* Experimental reservation of the two ESP32-S31 Wi-Fi group 1 IRQs. */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/capability.h>
#include <linux/cpu.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-direct.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/pid.h>
#include <linux/sched/signal.h>
#include <uapi/linux/esp32s31-phy-worker.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/limits.h>
#include <linux/irq.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include "esp32s31-wifi-clock-lease.h"
#include "esp32s31-wifi-runtime.h"
#include "esp32s31-wifi-rx-dma.h"

#define S31_RUNTIME_NEGATIVE_DT "esp,modem-runtime-negative-control"
#define S31_HANDOFF_OBSERVE_DT "esp,modem-handoff-observe"
#define S31_HANDOFF_INHIBIT_DT "esp,modem-handoff-inhibit"
#define S31_RUNTIME_HOLD_DT "esp,modem-runtime-prepared-control"
#define S31_RUNTIME_ANA_DT "esp,modem-runtime-bbpll-read"
#define S31_RUNTIME_FE_DT "esp,modem-runtime-fe-observe"
#define S31_RUNTIME_WORKER_DT "esp,modem-runtime-worker-read"
#define S31_RUNTIME_WORKER_WRITE_DT "esp,modem-runtime-worker-bb-clear"
#define S31_RUNTIME_WORKER_FE_DT "esp,modem-runtime-worker-fe-off"
#define S31_RUNTIME_WORKER_FREQ_DT "esp,modem-runtime-worker-freq-reset"
#define S31_RUNTIME_WORKER_XTAL_DT "esp,phy-xtal"
#define S31_RUNTIME_PREFIX_DT "esp,phy-rf-prefix"
#define S31_RUNTIME_CLOCK_DT "esp,phy-clock-audit"
#define S31_RUNTIME_FE_CLOCK_DT "esp,phy-fe-clock"
#define S31_RUNTIME_CLOCK_PAIR_DT "esp,phy-clk-pair"
#define S31_RUNTIME_BIAS_READ_DT "esp,phy-bias-read"
#define S31_RUNTIME_BIAS_REL_DT "esp,phy-bias-rel"
#define S31_RUNTIME_BIAS_M0_DT "esp,phy-bias-m0"
#define S31_RUNTIME_BIAS_M0_TEST_DT "esp,phy-bias-m0-test"
#define S31_RUNTIME_BIAS_M0_BIT_DT "esp,phy-bias-m0-bit"
#define S31_RUNTIME_BBPLL_M0_DT "esp,phy-bb-m0"
#define S31_RUNTIME_BIAS_TEST_DT "esp,phy-bias-test"
#define S31_RUNTIME_BIAS_BIT1_DT "esp,phy-bias-bit1"
#define S31_RUNTIME_BIAS_VENDOR_DT "esp,phy-bias-vnd"
#define S31_RUNTIME_RF_PWR_DT "esp,phy-rf-pwr"
#define S31_RUNTIME_RF_OBSERVE_DT "esp,phy-rf-observe"
#define S31_RUNTIME_PBUS_READ_DT "esp,phy-pbus-read"
#define S31_RUNTIME_PBUS_INVERSE_DT "esp,phy-pbus-inverse"
#define S31_RUNTIME_PBUS_GROUP_DT "esp,phy-pbus-group"
#define S31_RUNTIME_BBPLL_REG4_DT "esp,phy-bbpll-reg4-observe"
#define S31_RUNTIME_MASTER_TERMINAL_DT "esp,phy-master-terminal-trial"
#define S31_RUNTIME_ANALOG_INVENTORY_DT "esp,phy-analog-inventory"
#define S31_RUNTIME_TSENS_DAC_DT "esp,phy-tsens-dac-trial"
#define S31_RUNTIME_RFPLL_DT "esp,phy-rfpll-chgp-trial"
#define S31_RUNTIME_RFPLL_FREQ_DT "esp,phy-rfpll-freq-trial"
#define S31_RUNTIME_RFPLL_CH7_DT "esp,phy-rfpll-channel7-trial"
#define S31_RUNTIME_MAC_ON_RX_STATE_DT "esp,phy-mac-on-rx-state-trial"
#define S31_RUNTIME_MAC_ON_RX_RELOAD_DT "esp,phy-mac-on-rx-reload-trial"
#define S31_RUNTIME_MAC_ON_RX_FORMAT_DT "esp,phy-mac-on-rx-format-prep-trial"
#define S31_RUNTIME_MAC_ON_RX_ENABLE_DT "esp,phy-mac-on-rx-enable-trial"
#define S31_RUNTIME_MAC_ON_RX_WINDOW_DT "esp,phy-mac-on-rx-window-trial"
#define S31_RUNTIME_MAC_ON_RX_SNIFFER_DT "esp,phy-mac-on-rx-sniffer-trial"
#define S31_RUNTIME_MAC_ON_RX_COEX_DT "esp,phy-mac-on-rx-coex-clock-trial"
#define S31_RUNTIME_MAC_ON_RX_LP_ROUTE_DT "esp,phy-mac-on-rx-lp-route-snapshot-trial"
#define S31_RUNTIME_RX_DMA_CAPACITY_DT "esp,phy-rx-dma-capacity-1700"
#define S31_RUNTIME_MAC_RX_FORMAT_D92_DT "esp,phy-mac-rx-format-low-d92"
#define S31_RUNTIME_MAC_RX_BEACON_RELOAD_D93_DT "esp,phy-mac-rx-beacon-reload-d93"
#define S31_RUNTIME_MAC_RX_COMBINED_D94_DT "esp,phy-mac-rx-format-reload-d94"
#define S31_RUNTIME_MAC_ON_RX_D78_DT "esp,phy-mac-on-rx-brx-observe-d78"
#define S31_RUNTIME_MAC_ON_RX_D75_DT "esp,phy-mac-on-rx-bb-default-trial"
#define S31_RUNTIME_MAC_ON_RX_D74_DT "esp,phy-mac-on-rx-mpdu-observe-trial"
#define S31_RUNTIME_MAC_ON_RX_D73_DT "esp,phy-mac-on-rx-coex-on-wifipwr-trial"
#define S31_RUNTIME_MAC_ON_RX_D72_DT "esp,phy-mac-on-rx-wifipwr-gate-trial"
#define S31_RUNTIME_MAC_ON_RX_D71_DT "esp,phy-mac-on-rx-wifipwr-route-trial"
#define S31_RUNTIME_MAC_ON_RX_TIMG_DT "esp,phy-mac-on-rx-timg0-snapshot-trial"
#define S31_RUNTIME_D70B2_XTAL_DIAG_DT "esp,phy-d70b2-xtal-restore-diag"
#define S31_RUNTIME_MAC_ON_RX_LP_ROOT_DT "esp,phy-mac-on-rx-lp-root-snapshot-trial"
#define S31_RUNTIME_MAC_ON_RX_PHY_SNAPSHOT_DT "esp,phy-mac-on-rx-phy-snapshot-trial"
#define S31_RUNTIME_MAC_ON_RX_RELEASE_DT "esp,phy-mac-on-rx-release-trial"
#define S31_RUNTIME_MAC_ON_TX_ISOLATION_DT "esp,phy-mac-on-tx-isolation-trial"
#define S31_RUNTIME_SAR2_XTAL_DT "esp,phy-sar2-xtal-prep-trial"
#define S31_RUNTIME_RX_BOOTSTRAP_DT "esp,phy-rx-bootstrap-trial"
#define S31_RUNTIME_RX_ANALOG_DT "esp,phy-rx-analog-trial"
#define S31_RUNTIME_MAC_POLICY_DT "esp,phy-mac-policy-observe"
#define S31_RUNTIME_MAC_TX_DT "esp,phy-mac-tx-observe"
#define S31_RUNTIME_MAC_ON_RX_ANALOG_DT "esp,phy-mac-on-rx-analog-trial"
#define S31_RUNTIME_MAC_ON_BASE_DT "esp,phy-mac-on-base-trial"
#define S31_RUNTIME_MAC_RX_SURVEY_DT "esp,phy-mac-rx-survey"
#define S31_RUNTIME_MAC_CLOCK_DT "esp,phy-mac-clock-trial"
#define S31_RUNTIME_MAC_RESPONSE_DT "esp,phy-mac-response-observe"
#define S31_RUNTIME_MAC_RX_DT "esp,phy-mac-rx-prep"
#define S31_RUNTIME_RX_DMA_DT "esp,phy-rx-dma-prep"
#define S31_RUNTIME_RX_NOISE_DT "esp,phy-rx-noise-trial"
#define S31_RX_NOISE_AGC_PHYS 0x20107018
#define S31_RX_NOISE_44_PHYS 0x20107c44
#define S31_RX_NOISE_50_PHYS 0x20107c50
#define S31_RUNTIME_RX_ACTIVE_DT "esp,phy-rx-active-trial"
#define S31_RUNTIME_POST_CAP_DT "esp,phy-post-cap-prep-trial"
#define S31_RUNTIME_RFPLL_CAP_DT "esp,phy-rfpll-cap-transfer-trial"
#define S31_RUNTIME_FILTER_DT "esp,phy-filter-program-trial"
#define S31_RUNTIME_RC_DT "esp,phy-rc-measure-trial"
#define S31_RUNTIME_TSENS_MEASURE_DT "esp,phy-tsens-measure-trial"
#define S31_RUNTIME_PWDET_FE_PARTIAL_DT "esp,phy-pwdet-fe-partial"
#define S31_RUNTIME_PWDET_FE_INVENTORY_DT "esp,phy-pwdet-fe-inventory"
#define S31_RUNTIME_ADC_DIGITAL_DT "esp,phy-adc-digital-trial"
#define S31_RUNTIME_POWERED_REG4_DT "esp,phy-bbpll-reg4-powered-observe"
#define S31_RUNTIME_SW_TIMING_DT "esp,phy-regi2c-sw-timing"
#define S31_RUNTIME_BIAS_CTRL_DT "esp,phy-bias-ctl1"

/* Read-only fields from ESP32-S31 HP_SYS_CLKRST, not modem MMIO. */
#define S31_HP_CLKRST_BASE	0x20587000
#define S31_HP_MODEM_CTRL0	0x040
#define S31_HP_MODEM_CONF	0x1e0
#define S31_MODEM_BUS_GATE	BIT(0)
#define S31_MODEM_CONF_FIELDS	GENMASK(5, 0)

static void __iomem *esp32s31_wifi_map_snapshot(struct platform_device *pdev,
						struct device *claims,
					       const char *name,
					       resource_size_t start,
					       resource_size_t size)
{
	struct resource *res;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res || res->start != start || resource_size(res) != size)
		return ERR_PTR(-EINVAL);

	return devm_ioremap_resource(claims, res);
}

#define S31_PMU_ACTIVE_POWER	0x000
#define S31_PMU_MODEM_PWR	0x128
#define S31_PMU_MODEM_TOP	0x134
#define S31_PMU_MAIN_STATE	0x1c0
#define S31_PMU_PWR_STATE	0x1c4
#define S31_PMU_CLK_STATE0	0x1c8
#define S31_PMU_CLK_STATE3	0x1d4
#define S31_PMU_MODEM_PD	(BIT(27) | BIT(30))
#define S31_PMU_FORCE_MASK	GENMASK(5, 0)
#define S31_PMU_FORCE_ON	(BIT(2) | BIT(3) | BIT(4))

/* Bench-only, short-lived lease; no shared PLL or reset writes. */
#define S31_PMU_ACTIVE_ICG_MODEM	0x014
#define S31_PMU_ICG_CODE_MASK	GENMASK(22, 21)
#define S31_PMU_ICG_SWITCH	BIT(20)
#define S31_PMU_STABLE_MAIN	0x08100800

/* Serialize probe/remove and the independent experimental owner. */
static DEFINE_MUTEX(s31_owner_lock);
static struct device *s31_owner_dev;
static struct platform_device *s31_owner_bound;
static DEFINE_MUTEX(s31_icg_bench_lock);
static bool s31_icg_bench_fault;

struct s31_prepared_bench;

struct s31_icg_bench {
	struct s31_prepared_bench *runtime_owner;
	struct regmap *map[S31_ICG_COUNT];
	struct regmap *hp;
	void __iomem *pmu;
	int irq[2];
	bool granted;
	u32 active_code, sys_bits;
	unsigned int sar_checks;
	bool xtal_snapshot, pau_snapshot;
	struct regmap *lp_aon;
	void __iomem *lp_peri, *adc, *ana, *tsens;
	void __iomem *lp_sys, *pau, *lp_pwr, *fe, *bb80;
	void __iomem *cmd_ram, *fe_update;
	void __iomem *rx_agc, *rx_bb_a4, *rx_bb, *rx_fe;
	void __iomem *rx_noise[2];
	void __iomem *timg0, *timg_tee, *timg_pms_self, *timg_pms_timer;
	u32 sar_clk, sar_date, sar_words[10];
};

struct s31_phy_worker {
	struct pid *tgid;
	u64 generation;
	bool started, bb_read, bb_written, fe_read, ana_idle, xtal_read, xtal_written;
	bool rf_read, rf_written, clock_seen, fe_clock_seen, clock_pair_seen;
	bool bias_read_seen, bias_test_seen, bias_bit1_seen, bias_vendor_seen;
	u32 bb_value;
};

/* Protected by s31_icg_bench_lock. No file contains a backend pointer. */
static struct s31_prepared_bench *s31_worker_backend;
static struct s31_phy_worker *s31_worker_owner;
/* Registration serialized by s31_owner_lock. */
static bool s31_worker_registered;

static bool s31_runtime_write_allowed(struct s31_icg_bench *b);

static const unsigned int s31_icg_offset[] = { 0x0c, 0x20 };

/*
 * Read-only observation of the shared ADC/PWDET controller.
 * LP force and clock configuration are prerequisites, not idle proof.
 */
#define S31_PMU_LPPERIPH	0x138
/* LP CPU observation only; force-stall is not an ownership grant. */
#define S31_PMU_LP_CPU_PWR0	0x1ac
#define S31_PMU_LP_CPU_PWR2	0x1b4
#define S31_LP_CPU_WAITI_RDY	BIT(0)
#define S31_LP_CPU_STALL_RDY	BIT(1)
#define S31_LP_CPU_FORCE_STALL	BIT(18)
#define S31_LP_CPU_CTRL		0x004
#define S31_LP_CPU_CLK_FORCE	BIT(30)

#define S31_LP_TSENS_CTRL	0x030
#define S31_LP_AON_SAR2_PWDET	0x068

#define S31_LP_ADC_CTRL		0x020
#define S31_LP_ADC_CLK_EN	BIT(30)
#define S31_LP_ADC_RST		BIT(31)
#define S31_ADC_DATE		0x3fc
#define S31_ADC_DATE_ID		0x02508220
#define S31_ADC_SAR_FORCE	GENMASK(27, 26)
#define S31_ADC_CONTINUOUS	BIT(25)

/* The read-only LP clock indication is the source used by the SDK. */
#define S31_LP_HP_CLK_CTRL	0x48
#define S31_LP_XTAL_MHZ		GENMASK(6, 0)

static int s31_xtal_read(struct device *dev, struct s31_icg_bench *b,
			 const char *phase, bool log)
{
	unsigned int first, second;
	int ret;

	if (!b->xtal_snapshot)
		return 0;
	ret = regmap_read(b->lp_aon, S31_LP_HP_CLK_CTRL, &first);
	if (ret)
		return ret;
	ret = regmap_read(b->lp_aon, S31_LP_HP_CLK_CTRL, &second);
	if (ret)
		return ret;
	if (first != second || (first & S31_LP_XTAL_MHZ) != 40)
		return -EAGAIN;
	if (log)
		dev_info(dev, "modem-xtal %s hp_clk=%08x mhz=%u\n",
			 phase, first, (unsigned int)(first & S31_LP_XTAL_MHZ));
	return 0;
}

static int s31_sar_read(struct device *dev, struct s31_icg_bench *b,
			const char *phase, bool save)
{
	static const unsigned int offsets[] = {
		0x00, 0x04, 0x08, 0x60, 0x64, 0x68, 0x74, 0x78, 0x40, 0x44
	};
	u32 values[ARRAY_SIZE(offsets)];
	unsigned int clk, reset, date;
	int i, ret;

	if (!b->adc)
		return 0;

	if (readl(b->pmu + S31_PMU_LPPERIPH) != S31_PMU_FORCE_ON ||
	    (readl(b->lp_peri + 0x3fc) & GENMASK(30, 0)) != 0x02509110)
		return -EAGAIN;
	ret = regmap_read(b->lp_aon, 0x18, &reset);
	if (ret)
		return ret;
	clk = readl(b->lp_peri + S31_LP_ADC_CTRL);
	if ((clk & (S31_LP_ADC_CLK_EN | S31_LP_ADC_RST)) !=
	    S31_LP_ADC_CLK_EN || reset & BIT(31))
		return -EAGAIN;

	date = readl(b->adc + S31_ADC_DATE);
	if ((date & GENMASK(30, 0)) != S31_ADC_DATE_ID)
		return -EIO;
	for (i = 0; i < ARRAY_SIZE(offsets); i++)
		values[i] = readl(b->adc + offsets[i]);
	for (i = 0; i < ARRAY_SIZE(offsets); i++)
		if (values[i] != readl(b->adc + offsets[i]))
			return -EAGAIN;
	ret = regmap_read(b->lp_aon, 0x18, &reset);
	if (ret)
		return ret;
	if (reset & BIT(31) || clk != readl(b->lp_peri + S31_LP_ADC_CTRL) ||
	    date != readl(b->adc + S31_ADC_DATE) ||
	    readl(b->pmu + S31_PMU_LPPERIPH) != S31_PMU_FORCE_ON)
		return -EAGAIN;
	if (save || !strcmp(phase, "restored"))
		dev_info(dev, "modem-sar %s lp=%08x date=%08x ctrl0=%08x ctrl1=%08x ctrl2=%08x\n",
		 phase, clk, date, values[0], values[1], values[2]);
	if (save || !strcmp(phase, "restored"))
		dev_info(dev, "modem-sar %s thres=%08x int=%08x raw=%08x dma=%08x ref=%08x data=%08x/%08x\n",
		 phase, values[3], values[4], values[5], values[6],
		 values[7], values[8], values[9]);

	ret = s31_xtal_read(dev, b, phase, save || !strcmp(phase, "restored"));
	if (ret)
		return ret;

	if (save) {
		b->sar_clk = clk;
		b->sar_date = date;
		memcpy(b->sar_words, values, sizeof(values));
	} else if (clk != b->sar_clk || date != b->sar_date ||
		   memcmp(b->sar_words, values, sizeof(values))) {
		return -EAGAIN;
	}
	b->sar_checks++;
	if (save || !strcmp(phase, "restored"))
		dev_info(dev, "modem-sar-policy %s force=%u/%u cont=%u/%u timer=%u dma=%u\n",
		 phase, (unsigned int)((values[0] & S31_ADC_SAR_FORCE) >> 26),
		 (unsigned int)((values[1] & S31_ADC_SAR_FORCE) >> 26),
		 !!(values[0] & S31_ADC_CONTINUOUS),
		 !!(values[1] & S31_ADC_CONTINUOUS),
		 !!(values[2] & BIT(24)), !!(values[6] & BIT(31)));
	return 0;
}

static int s31_sar_prepare(struct platform_device *pdev, struct device *claims,
			   struct s31_icg_bench *b)
{
	struct device *dev = &pdev->dev;
	struct device_node *np;
	struct resource res;
	unsigned int aon_date, reset, clk;
	u32 force, lp_date;
	int ret;

	if (!of_property_present(dev->of_node, "esp,modem-sar-snapshot"))
		return 0;

	np = of_parse_phandle(dev->of_node, "esp,modem-lp-aon-clkrst", 0);
	if (!np)
		return -EINVAL;
	if (!of_device_is_compatible(np, "esp,esp32s31-lp-aon-clkrst") ||
	    of_address_to_resource(np, 0, &res) ||
	    res.start != 0x20701000 || resource_size(&res) < 0x400) {
		of_node_put(np);
		return -EINVAL;
	}
	b->lp_aon = syscon_node_to_regmap(np);
	of_node_put(np);
	if (IS_ERR(b->lp_aon))
		return PTR_ERR(b->lp_aon);

	force = readl(b->pmu + S31_PMU_LPPERIPH);
	ret = regmap_read(b->lp_aon, 0x3fc, &aon_date);
	if (ret)
		return ret;
	ret = regmap_read(b->lp_aon, 0x18, &reset);
	if (ret)
		return ret;
	dev_info(dev, "modem-sar-lp force=%08x aon_date=%08x reset=%08x\n",
		 force, aon_date, reset);
	if (force != S31_PMU_FORCE_ON ||
	    (aon_date & GENMASK(30, 0)) != 0x02507300 || reset & BIT(31))
		return -EAGAIN;

	b->lp_peri = esp32s31_wifi_map_snapshot(pdev, claims, "lp-peri-clkrst",
						0x20710000, 0x400);
	if (IS_ERR(b->lp_peri))
		return PTR_ERR(b->lp_peri);
	lp_date = readl(b->lp_peri + 0x3fc);
	clk = readl(b->lp_peri + S31_LP_ADC_CTRL);
	dev_info(dev, "modem-sar-clock lp_date=%08x adc_ctrl=%08x\n",
		 lp_date, clk);
	if ((lp_date & GENMASK(30, 0)) != 0x02509110 ||
	    (clk & (S31_LP_ADC_CLK_EN | S31_LP_ADC_RST)) != S31_LP_ADC_CLK_EN)
		return -EAGAIN;

	b->xtal_snapshot = of_property_present(dev->of_node, "esp,modem-xtal-snapshot");
	b->adc = esp32s31_wifi_map_snapshot(pdev, claims, "adc", 0x20815000, 0x400);
	if (IS_ERR(b->adc))
		return PTR_ERR(b->adc);
	return s31_sar_read(dev, b, "baseline", true);
}

static bool s31_icg_bench_base_policy_conf(struct s31_icg_bench *b,
					   unsigned int expected)
{
	unsigned int ctrl, conf;
	int i;
	bool masked;

	if (regmap_read(b->hp, S31_HP_MODEM_CTRL0, &ctrl) ||
	    regmap_read(b->hp, S31_HP_MODEM_CONF, &conf) ||
	    !(ctrl & S31_MODEM_BUS_GATE) ||
	    (conf & S31_MODEM_CONF_FIELDS) != expected ||
	    readl(b->pmu + S31_PMU_ACTIVE_POWER) != 0 ||
	    readl(b->pmu + S31_PMU_MODEM_PWR) != S31_PMU_FORCE_ON ||
	    readl(b->pmu + S31_PMU_MODEM_TOP) != S31_PMU_FORCE_ON ||
	    readl(b->pmu + S31_PMU_MAIN_STATE) != S31_PMU_STABLE_MAIN)
		return false;

	for (i = 0; i < ARRAY_SIZE(b->irq); i++) {
		if (irq_get_irqchip_state(b->irq[i], IRQCHIP_STATE_MASKED, &masked) ||
		    !masked)
			return false;
	}
	return true;
}

static bool s31_icg_bench_base_policy(struct s31_icg_bench *b)
{
	return s31_icg_bench_base_policy_conf(b, 0x25);
}

static bool s31_icg_bench_policy(struct s31_icg_bench *b)
{
	return s31_icg_bench_base_policy(b) &&
	       readl(b->pmu + S31_PMU_ACTIVE_ICG_MODEM) == b->active_code &&
	       !(readl(b->pmu + S31_PMU_CLK_STATE0) &
		 (S31_PMU_ICG_CODE_MASK | S31_PMU_ICG_SWITCH));
}

/*
 * The PMU commands are write-triggered (WT), not ordinary R/W words.
 * Never read/modify/write either command register.
 */
#define S31_PMU_IMM_MODEM_ICG	0x104
#define S31_PMU_IMM_SLEEP_SYSCLK	0x0f8
#define S31_PMU_UPDATE_MODEM	BIT(31)
#define S31_PMU_UPDATE_SWITCH	BIT(28)
#define S31_PMU_STATE_ACTIVE	BIT(22)

static int s31_icg_select(struct s31_icg_bench *b, u32 cfg, u32 expected)
{
	u32 v;
	int ret;

	if (!s31_icg_bench_base_policy(b))
		return -ESTALE;

	/*
	 * Only two exact configuration values are qualified for this bench.
	 * Reject unexpected firmware changes; preserve other fields.
	 */
	v = readl(b->pmu + S31_PMU_ACTIVE_ICG_MODEM);
	if (v != 0 && v != S31_PMU_CFG_ACTIVE)
		return -ESTALE;
	if (!s31_runtime_write_allowed(b))
		return -EIO;
	writel(cfg, b->pmu + S31_PMU_ACTIVE_ICG_MODEM);
	if (readl(b->pmu + S31_PMU_ACTIVE_ICG_MODEM) != cfg)
		return -EIO;

	if (!s31_runtime_write_allowed(b))
		return -EIO;
	writel(S31_PMU_UPDATE_MODEM, b->pmu + S31_PMU_IMM_MODEM_ICG);
	if (!s31_runtime_write_allowed(b))
		return -EIO;
	writel(S31_PMU_UPDATE_SWITCH, b->pmu + S31_PMU_IMM_SLEEP_SYSCLK);

	ret = readl_poll_timeout(b->pmu + S31_PMU_CLK_STATE0, v,
				(v & S31_PMU_ICG_CODE_MASK) == expected,
				10, 10000);
	if (ret)
		return ret;
	if (!s31_icg_bench_base_policy(b) ||
	    readl(b->pmu + S31_PMU_ACTIVE_ICG_MODEM) != cfg)
		return -EIO;
	return 0;
}

/*
 * Lease only the modem consumer mux and gate, not the shared PLL root.
 * The SDK changes these two bits together. Keep the remaining bits intact.
 */
#define S31_MODEM_PLL_CONF	0x3d
#define S31_MODEM_PLL_STATE	0xffff0000

#define S31_MODEM_CLK_CONF1	0x14
/* ACTIVE (code 2) must cover both MODEM_APB and WIFI in the held map. */
static_assert((S31_ICG_SYS_BITS & (BIT(30) | BIT(22))) == (BIT(30) | BIT(22)));

static bool s31_pll_held_policy_clk0(struct s31_icg_bench *b, void __iomem *syscon,
				     void __iomem *lpcon, u32 clk0)
{
	return s31_icg_bench_base_policy_conf(b, S31_MODEM_PLL_CONF) &&
	       readl(b->pmu + S31_PMU_CLK_STATE3) == S31_MODEM_PLL_STATE &&
	       readl(b->pmu + S31_PMU_ACTIVE_ICG_MODEM) == S31_PMU_CFG_ACTIVE &&
	       (readl(b->pmu + S31_PMU_CLK_STATE0) &
		(S31_PMU_ICG_CODE_MASK | S31_PMU_ICG_SWITCH)) ==
	       (S31_PMU_STATE_ACTIVE | S31_PMU_ICG_SWITCH) &&
	       readl(syscon + 0x30) == 0x02508080 &&
	       readl(lpcon + 0x58) == 0x02508150 &&
	       readl(syscon + 0x0c) == b->sys_bits &&
	       readl(lpcon + 0x20) == S31_ICG_LP_BITS &&
	       readl(syscon + 0x04) == clk0 && readl(lpcon + 0x18) == 4;
}

static bool s31_pll_held_policy(struct s31_icg_bench *b, void __iomem *syscon,
				void __iomem *lpcon)
{
	return s31_pll_held_policy_clk0(b, syscon, lpcon, 0x00201002);
}

static bool s31_gate_policy(struct s31_icg_bench *b, void __iomem *syscon,
			    void __iomem *lpcon, u32 target)
{
	unsigned int conf;

	return b->granted && !regmap_read(b->hp, S31_HP_MODEM_CONF, &conf) &&
	       conf == target && s31_pll_held_policy(b, syscon, lpcon);
}

/*
 * The pinned S31 LL asserts and deasserts RST_WIFIBB before enabling
 * the main BB gate group. This is a real peripheral reset, not a
 * reversible clock operation. Restrict it to a quiescent boot bench.
 */
#define S31_MODEM_RST_CONF	0x10

static int s31_wifi_bb_reset(struct device *dev, struct s31_icg_bench *b,
			     void __iomem *syscon, void __iomem *lpcon,
			     u32 target, u32 gates)
{
	void __iomem *reg = syscon + S31_MODEM_RST_CONF;
	u32 asserted, restored;

	if (!s31_gate_policy(b, syscon, lpcon, target) ||
	    readl(syscon + S31_MODEM_CLK_CONF1) != gates ||
	    gates != S31_WIFI_APB || readl(reg))
		return -EAGAIN;

	/* All other reset bits must remain deasserted. */
	if (!s31_runtime_write_allowed(b))
		goto fault;
	writel(S31_WIFI_BB_RESET, reg);
	asserted = readl(reg);
	/* Always attempt deassertion of our bit, unless unrelated drift. */
	if (asserted & ~S31_WIFI_BB_RESET)
		goto fault;
	if (!s31_runtime_write_allowed(b))
		goto fault;
	writel(0, reg);
	restored = readl(reg);
	if (restored || !s31_gate_policy(b, syscon, lpcon, target) ||
	    readl(syscon + S31_MODEM_CLK_CONF1) != gates)
		goto fault;

	if (asserted != S31_WIFI_BB_RESET)
		return -EIO;

	dev_info(dev, "modem-bb-reset asserted=%08x restored=%08x\n",
		 asserted, restored);
	return 0;

fault:
	s31_icg_bench_fault = true;
	dev_err(dev, "modem-bb-reset-fault: retaining prerequisites\n");
	return -EIO;
}

/*
 * Shared BT/802.15.4 calibration clocks, not either protocol MAC.
 * The SDK enables BT APB and security APB together at module level.
 */
#define S31_CAL_CLK0_BASE	0x00201002
#define S31_CAL_CLK1_BASE	0x0038e5ff

static bool s31_cal_clock_policy(struct s31_icg_bench *b, void __iomem *syscon,
				 void __iomem *lpcon, u32 target, u32 clk0)
{
	unsigned int conf;

	return b->granted && !regmap_read(b->hp, S31_HP_MODEM_CONF, &conf) &&
	       conf == target && s31_pll_held_policy_clk0(b, syscon, lpcon, clk0) &&
	       !readl(syscon + S31_MODEM_RST_CONF);
}

/*
 * Read a single documented BBPLL status register (no arbitrary commands).
 * The two masters share a slave-selection word. Linux boot-only mutex
 * and exclusive MMIO claim are not proof of exclusion of firmware.
 */
#define S31_ANA_DATE		0x3c
#define S31_ANA_DATE_ID		0x02411290
#define S31_ANA_BUSY		BIT(25)
#define S31_ANA_WR		BIT(24)
#define S31_ANA_CONF1		0x1c
#define S31_ANA_CONF2		0x20
#define S31_ANA_SLAVES		GENMASK(15, 2)
#define S31_ANA_BBPLL_SELECT	BIT(7)
#define S31_ANA_BBPLL_ROUTE	BIT(9)
#define S31_ANA_BBPLL_REG4	0x0466
#define S31_ANA_BBPLL_STATUS	0x0866
#define S31_ANA_ARB_DIS		BIT(11)

static bool s31_ana_idle(void __iomem *ana)
{
	return !((readl(ana) | readl(ana + 4)) & S31_ANA_BUSY) &&
	       !(readl(ana + 0x2c) & S31_ANA_ARB_DIS) &&
	       !(readl(ana + 0x14) & (BIT(1) | BIT(2)));
}

static int s31_ana_read_bench(struct device *dev, struct s31_icg_bench *b,
			      void __iomem *syscon, void __iomem *lpcon, u32 target)
{
	void __iomem *ana = b->ana, *ctrl;
	u32 cfg, route, selected, status, date, pmu, timing[2], val[2];
	unsigned int master, i;
	int ret;

	if (!ana)
		return 0;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (!s31_cal_clock_policy(b, syscon, lpcon, target, 0x10201002) ||
	    readl(syscon + 0x14) != 0x003be5ff ||
	    s31_sar_read(dev, b, "ana-pre", false))
		return -EAGAIN;

	date = readl(ana + S31_ANA_DATE);
	cfg = readl(ana + S31_ANA_CONF1);
	route = readl(ana + S31_ANA_CONF2);
	pmu = readl(b->pmu + 0x208);
	timing[0] = readl(ana + 0x08);
	timing[1] = readl(ana + 0x0c);
	dev_info(dev, "modem-ana date=%08x ctrl=%08x/%08x cfg=%08x route=%08x pmu=%08x\n",
		 date, readl(ana), readl(ana + 4), cfg, route, pmu);
	dev_info(dev, "modem-ana timing=%08x/%08x arb=%08x burst=%08x\n",
		 timing[0], timing[1], readl(ana + 0x2c), readl(ana + 0x14));

	/* The pre-existing root gate stays on. Do not reset either master. */
	if ((date & GENMASK(27, 0)) != S31_ANA_DATE_ID ||
	    !s31_ana_idle(ana) || cfg != readl(ana + S31_ANA_CONF1) ||
	    route != readl(ana + S31_ANA_CONF2))
		return -EAGAIN;

	/* SDK block select is active low; change only the documented bits. */
	selected = (cfg & ~S31_ANA_SLAVES) |
		   (S31_ANA_SLAVES & ~S31_ANA_BBPLL_SELECT);
	master = route & S31_ANA_BBPLL_ROUTE ? 0 : 1;
	ctrl = ana + master * 4;

	writel(selected & GENMASK(23, 0), ana + S31_ANA_CONF1);
	if (readl(ana + S31_ANA_CONF1) != selected)
		goto fault;
	for (i = 0; i < ARRAY_SIZE(val); i++) {
		if (!s31_ana_idle(ana) ||
		    readl(ana + S31_ANA_CONF1) != selected ||
		    readl(ana + S31_ANA_CONF2) != route)
			goto fault;

		/* WR=0: read slave 0x66 register 8; never replay a CTRL word. */
		writel(S31_ANA_BBPLL_STATUS, ctrl);
		ret = readl_poll_timeout(ctrl, status, !(status & S31_ANA_BUSY),
					 1, 10000);
		if (ret || !s31_ana_idle(ana) ||
		    (status & (S31_ANA_WR | GENMASK(15, 0))) != S31_ANA_BBPLL_STATUS)
			goto fault;
		val[i] = (status >> 16) & 0xff;
		dev_info(dev, "modem-ana-bbpll master=%u status=%08x data=%02x\n",
			 master, status, val[i]);
	}

	if (readl(ana + S31_ANA_CONF1) != selected ||
	    readl(ana + S31_ANA_CONF2) != route || !s31_ana_idle(ana))
		goto fault;
	writel(cfg & GENMASK(23, 0), ana + S31_ANA_CONF1);
	if (readl(ana + S31_ANA_CONF1) != cfg ||
	    readl(ana + S31_ANA_CONF2) != route ||
	    readl(ana + S31_ANA_DATE) != date ||
	    readl(ana + 0x08) != timing[0] || readl(ana + 0x0c) != timing[1] ||
	    readl(b->pmu + 0x208) != pmu || !s31_ana_idle(ana) ||
	    !s31_cal_clock_policy(b, syscon, lpcon, target, 0x10201002) ||
	    readl(syscon + 0x14) != 0x003be5ff ||
	    s31_sar_read(dev, b, "ana-restored", false))
		goto fault;

	dev_info(dev, "modem-ana-restored cfg=%08x data=%02x/%02x\n",
		 cfg, val[0], val[1]);
	/* A zero response with no observed BUSY edge is inconclusive. */
	if (!val[0] || val[0] != val[1])
		return -EIO;
	return 0;

fault:
	s31_icg_bench_fault = true;
	dev_err(dev, "modem-ana-fault: transaction uncertain; prerequisites retained\n");
	return -EIO;
}

static int s31_cal_clock_bench(struct device *dev, struct s31_icg_bench *b,
			       void __iomem *syscon, void __iomem *lpcon, u32 target)
{
	static const struct {
		unsigned int offset;
		u32 mask;
	} stages[] = {
		{ 0x14, S31_CAL_BT_BB },
		{ 0x14, S31_CAL_BT_APB },
		{ 0x04, S31_CAL_SEC_APB },
	};
	u32 held[] = { S31_CAL_CLK0_BASE, S31_CAL_CLK1_BASE };
	unsigned int attempted = 0, index;
	u32 mask, word;
	int ret = 0;

	if (!of_property_present(dev->of_node, "esp,modem-cal-clock-bench"))
		return 0;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (system_state != SYSTEM_SCHEDULING || !b->adc ||
	    b->sys_bits != (S31_ICG_SYS_BITS | S31_ICG_CAL_BITS) ||
	    !s31_cal_clock_policy(b, syscon, lpcon, target, held[0]) ||
	    readl(syscon + 0x14) != held[1] ||
	    s31_sar_read(dev, b, "cal-baseline", false))
		return -EAGAIN;

	while (attempted < ARRAY_SIZE(stages)) {
		if (!s31_cal_clock_policy(b, syscon, lpcon, target, held[0]) ||
		    readl(syscon + 0x14) != held[1] ||
		    s31_sar_read(dev, b, "cal-pre", false))
			goto fault;

		index = stages[attempted].offset == 0x04 ? 0 : 1;
		mask = stages[attempted].mask;
		word = readl(syscon + stages[attempted].offset);
		if (word != held[index])
			goto fault;
		held[index] |= mask;
		writel(word | mask, syscon + stages[attempted++].offset);

		if (!s31_cal_clock_policy(b, syscon, lpcon, target, held[0]) ||
		    readl(syscon + 0x14) != held[1] ||
		    s31_sar_read(dev, b, "cal-held", false))
			goto fault;
		dev_info(dev, "modem-cal-held clk0=%08x clk1=%08x\n", held[0], held[1]);
	}

	ret = s31_ana_read_bench(dev, b, syscon, lpcon, target);
	if (s31_icg_bench_fault)
		goto fault;

	while (attempted) {
		if (!s31_cal_clock_policy(b, syscon, lpcon, target, held[0]) ||
		    readl(syscon + 0x14) != held[1] ||
		    s31_sar_read(dev, b, "cal-release", false))
			goto fault;

		attempted--;
		index = stages[attempted].offset == 0x04 ? 0 : 1;
		mask = stages[attempted].mask;
		word = readl(syscon + stages[attempted].offset);
		if (word != held[index])
			goto fault;
		held[index] &= ~mask;
		writel(word & ~mask, syscon + stages[attempted].offset);

		if (!s31_cal_clock_policy(b, syscon, lpcon, target, held[0]) ||
		    readl(syscon + 0x14) != held[1] ||
		    s31_sar_read(dev, b, "cal-restored", false))
			goto fault;
		dev_info(dev, "modem-cal-restored clk0=%08x clk1=%08x\n", held[0], held[1]);
	}
	return ret;

fault:
	s31_icg_bench_fault = true;
	dev_err(dev, "modem-cal-fault: attempted=%u expected=%08x/%08x; retaining prerequisites\n",
		attempted, held[0], held[1]);
	return -EIO;
}

static bool s31_fe_sar_baseline(struct s31_icg_bench *b)
{
	static const u32 sar_baseline[] = {
		0x0003c000, 0x0003c000, 0x0000a000, 0, 0,
		0, 0x000000ff, 0, 0, 0
	};

	return b->adc && b->sar_clk == 0x40000004 && b->sar_date == S31_ADC_DATE_ID &&
	       !memcmp(b->sar_words, sar_baseline, sizeof(sar_baseline));
}

/*
 * Bench only: match the SDK's enable order, without executing PHY or ADC
 * operations. Unlike the SDK, release only the gates added by this test
 * after checking the exact previously observed SAR baseline. This is
 * not the shutdown contract for a running PHY.
 */
static int s31_wifi_fe_bench(struct device *dev, struct s31_icg_bench *b,
			     void __iomem *syscon, void __iomem *lpcon, u32 target)
{
	static const u32 stages[] = {
		BIT(15), BIT(13), BIT(14), BIT(21), BIT(19), BIT(20)
	};
	void __iomem *reg = syscon + S31_MODEM_CLK_CONF1;
	const u32 bb = 0x5ff;
	u32 held = bb, word, mask;
	unsigned int attempted = 0;
	int ret = 0;

	if (!of_property_present(dev->of_node, "esp,modem-fe-bench"))
		return 0;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (system_state != SYSTEM_SCHEDULING || IS_ENABLED(CONFIG_IIO) ||
	    !s31_fe_sar_baseline(b) ||
	    !s31_gate_policy(b, syscon, lpcon, target) ||
	    readl(syscon + S31_MODEM_RST_CONF) || readl(reg) != bb)
		return -EAGAIN;

	while (attempted < ARRAY_SIZE(stages)) {
		if (!s31_gate_policy(b, syscon, lpcon, target) ||
		    readl(syscon + S31_MODEM_RST_CONF) || readl(reg) != held ||
		    s31_sar_read(dev, b, "fe-pre", false))
			goto fault;

		mask = stages[attempted++];
		word = readl(reg);
		if (word != held)
			goto fault;
		held |= mask;
		writel(word | mask, reg);
		if (!s31_gate_policy(b, syscon, lpcon, target) ||
		    readl(syscon + S31_MODEM_RST_CONF) ||
		    s31_sar_read(dev, b, "fe-held", false))
			goto fault;
		if (readl(reg) != held) {
			ret = -EIO;
			break;
		}
		dev_info(dev, "modem-fe-held clk1=%08x\n", held);
	}

	if (!ret)
		ret = s31_cal_clock_bench(dev, b, syscon, lpcon, target);
	if (s31_icg_bench_fault)
		goto fault;

	while (attempted) {
		mask = stages[--attempted];
		if (!s31_gate_policy(b, syscon, lpcon, target) ||
		    readl(syscon + S31_MODEM_RST_CONF) ||
		    s31_sar_read(dev, b, "fe-release", false))
			goto fault;
		word = readl(reg);
		held &= ~mask;
		if ((word & ~mask) != held)
			goto fault;
		writel(word & ~mask, reg);
		if (readl(reg) != held ||
		    !s31_gate_policy(b, syscon, lpcon, target) ||
		    readl(syscon + S31_MODEM_RST_CONF) ||
		    s31_sar_read(dev, b, "fe-restored", false))
			goto fault;
		dev_info(dev, "modem-fe-restored clk1=%08x\n", held);
	}
	return ret;

fault:
	s31_icg_bench_fault = true;
	dev_err(dev, "modem-fe-fault: attempted=%u expected=%08x; retaining prerequisites\n",
		attempted, held);
	return -EIO;
}

/*
 * Gate readback only, with an optional BB reset before the main group.
 * The SDK has no symmetric disable for ADC/common or private FE.
 */
static int s31_wifi_gate_bench(struct device *dev, struct s31_icg_bench *b,
			       void __iomem *syscon, void __iomem *lpcon, u32 target)
{
	const u32 stages[] = { S31_WIFI_APB, S31_WIFI_BB_MAIN,
			       S31_WIFI_BB44, S31_WIFI_BB80X1 };
	bool bb = of_property_present(dev->of_node, "esp,modem-bb-bench");
	void __iomem *reg = syscon + S31_MODEM_CLK_CONF1;
	unsigned int attempted = 0;
	u32 held = 0, word, mask;
	int ret = 0;

	lockdep_assert_held(&s31_icg_bench_lock);
	while (attempted < ARRAY_SIZE(stages)) {
		if (!s31_gate_policy(b, syscon, lpcon, target))
			goto fault;
		word = readl(reg);
		if (word != held || (bb && readl(syscon + S31_MODEM_RST_CONF)))
			goto fault;

		mask = stages[attempted++];
		if (mask == S31_WIFI_BB_MAIN) {
			if (!bb)
				continue;
			ret = s31_wifi_bb_reset(dev, b, syscon, lpcon, target, held);
			if (ret) {
				attempted--;
				if (s31_icg_bench_fault)
					goto fault;
				break;
			}
		}
		held |= mask;
		writel(word | mask, reg);
		if (readl(reg) != held || (bb && readl(syscon + S31_MODEM_RST_CONF)) ||
		    !s31_gate_policy(b, syscon, lpcon, target)) {
			ret = -EIO;
			break;
		}
		dev_info(dev, "modem-gates-held clk1=%08x\n", held);
	}

	if (!ret)
		ret = s31_sar_read(dev, b, "bb-held", false);
	if (!ret)
		ret = s31_wifi_fe_bench(dev, b, syscon, lpcon, target);
	if (s31_icg_bench_fault)
		goto fault;

	while (attempted) {
		mask = stages[--attempted];
		if (!bb && mask == S31_WIFI_BB_MAIN)
			continue;
		if (!s31_gate_policy(b, syscon, lpcon, target) ||
		    (bb && readl(syscon + S31_MODEM_RST_CONF)))
			goto fault;

		/* A partial update may have set any subset of this stage. */
		word = readl(reg);
		held &= ~mask;
		if ((word & ~mask) != held)
			goto fault;
		writel(word & ~mask, reg);
		if (readl(reg) != held || (bb && readl(syscon + S31_MODEM_RST_CONF)) ||
		    !s31_gate_policy(b, syscon, lpcon, target))
			goto fault;
		dev_info(dev, "modem-gates-restored clk1=%08x\n", held);
	}
	return ret;

fault:
	s31_icg_bench_fault = true;
	dev_err(dev, "modem-gate-fault: attempted=%u expected=%08x; retaining PLL and ICG\n",
		attempted, held);
	return -EIO;
}

static int s31_modem_pll_bench(struct device *dev, struct s31_icg_bench *b,
			       void __iomem *syscon, void __iomem *lpcon)
{
	unsigned int initial, observed, target;
	u32 pll_state;
	int ret, restore;

	if (!of_property_present(dev->of_node, "esp,modem-pll-bench"))
		return 0;

	if (!s31_icg_bench_base_policy(b) ||
	    readl(b->pmu + S31_PMU_ACTIVE_ICG_MODEM) != S31_PMU_CFG_ACTIVE ||
	    (readl(b->pmu + S31_PMU_CLK_STATE0) &
	     (S31_PMU_ICG_CODE_MASK | S31_PMU_ICG_SWITCH)) !=
	    (S31_PMU_STATE_ACTIVE | S31_PMU_ICG_SWITCH))
		return -EAGAIN;

	pll_state = readl(b->pmu + S31_PMU_CLK_STATE3);
	/* Aggregate PMU state, not independent proof of analog PLL lock. */
	if (pll_state != S31_MODEM_PLL_STATE)
		return -EAGAIN;
	ret = regmap_read(b->hp, S31_HP_MODEM_CONF, &initial);
	if (ret)
		return ret;
	if ((initial & S31_MODEM_CONF_FIELDS) != 0x25)
		return -EAGAIN;
	target = initial | S31_MODEM_PLL_MASK;

	ret = regmap_update_bits(b->hp, S31_HP_MODEM_CONF,
				 S31_MODEM_PLL_MASK, S31_MODEM_PLL_MASK);
	if (!ret)
		ret = regmap_read(b->hp, S31_HP_MODEM_CONF, &observed);
	if (!ret && (observed != target ||
		     !s31_pll_held_policy(b, syscon, lpcon) ||
		     readl(syscon + S31_MODEM_CLK_CONF1)))
		ret = -EIO;
	if (!ret)
		dev_info(dev, "modem-pll-held conf=%08x pll_state=%08x\n",
			 observed, pll_state);

	if (!ret && of_property_present(dev->of_node, "esp,modem-gate-bench")) {
		ret = s31_wifi_gate_bench(dev, b, syscon, lpcon, target);
		if (s31_icg_bench_fault)
			return -EIO;
	}

	/*
	 * Even a reported write failure may have modified owned bits.
	 * Do not overwrite any drift in unrelated fields.
	 */
	restore = regmap_read(b->hp, S31_HP_MODEM_CONF, &observed);
	if (!restore && (observed & ~S31_MODEM_PLL_MASK) ==
			(initial & ~S31_MODEM_PLL_MASK))
		restore = regmap_update_bits(b->hp, S31_HP_MODEM_CONF,
					     S31_MODEM_PLL_MASK, 0);
	else
		restore = -EIO;
	if (!restore)
		restore = regmap_read(b->hp, S31_HP_MODEM_CONF, &observed);
	if (restore || observed != initial ||
	    !s31_icg_bench_base_policy(b) ||
	    readl(b->pmu + S31_PMU_CLK_STATE3) != pll_state) {
		s31_icg_bench_fault = true;
		dev_err(dev, "modem-pll-fault: source restore unconfirmed; maps retained\n");
		return -EIO;
	}
	dev_info(dev, "modem-pll-restored conf=%08x pll_state=%08x\n",
		 observed, pll_state);
	return ret;
}

static int s31_icg_select_bench(struct device *dev, struct s31_icg_bench *b,
				void __iomem *syscon, void __iomem *lpcon)
{
	u32 state;
	int ret, restore;

	if (!s31_icg_bench_policy(b) || b->active_code ||
	    readl(syscon + 0x0c) != b->sys_bits ||
	    readl(lpcon + 0x20) != S31_ICG_LP_BITS)
		return -EAGAIN;

	/* After an attempted switch, restore the selector BEFORE the maps. */
	ret = s31_icg_select(b, S31_PMU_CFG_ACTIVE, S31_PMU_STATE_ACTIVE);
	if (!ret) {
		state = readl(b->pmu + S31_PMU_CLK_STATE0);
		dev_info(dev, "modem-icg-selected cfg=80000000 code=%u switch=%u\n",
			 (state >> 21) & 3, !!(state & S31_PMU_ICG_SWITCH));
		if (readl(syscon + 0x0c) != b->sys_bits ||
		    readl(lpcon + 0x20) != S31_ICG_LP_BITS ||
		    readl(syscon + 0x04) != 0x00201002 ||
		    readl(syscon + 0x14) || readl(lpcon + 0x18) != 4)
			ret = -EIO;
		if (!ret)
			ret = s31_modem_pll_bench(dev, b, syscon, lpcon);
	}
	if (s31_icg_bench_fault)
		return -EIO;

	restore = s31_icg_select(b, 0, 0);
	if (restore || !s31_icg_bench_policy(b)) {
		/* Do NOT clear the maps while their selection is unconfirmed. */
		s31_icg_bench_fault = true;
		dev_err(dev, "modem-icg-selector-fault: maps retained; reboot required\n");
		return -EIO;
	}
	dev_info(dev, "modem-icg-selector-restored cfg=00000000 code=0 switch=0\n");
	return ret;
}

static int s31_icg_bench_owned(void *ctx, const void *owner)
{
	struct s31_icg_bench *b = ctx;

	return owner == b && b->granted && s31_icg_bench_policy(b);
}

static int s31_icg_bench_read(void *ctx, unsigned int reg, u32 *value)
{
	struct s31_icg_bench *b = ctx;

	if (reg >= S31_ICG_COUNT || !s31_icg_bench_owned(b, b))
		return -ESTALE;
	return regmap_read(b->map[reg], s31_icg_offset[reg], value);
}

static int s31_icg_bench_update(void *ctx, unsigned int reg, u32 mask, u32 value)
{
	struct s31_icg_bench *b = ctx;
	const u32 allowed[] = { b->sys_bits, S31_ICG_LP_BITS };

	if (reg >= S31_ICG_COUNT || !mask || mask & ~allowed[reg] ||
	    value & ~mask)
		return -EINVAL;
	if (!s31_icg_bench_owned(b, b))
		return -ESTALE;
	return regmap_update_bits(b->map[reg], s31_icg_offset[reg], mask, value);
}

static bool s31_icg_sys_reg(struct device *dev, unsigned int reg)
{
	return reg == 0x0c;
}

static bool s31_icg_lp_reg(struct device *dev, unsigned int reg)
{
	return reg == 0x20;
}

enum s31_freq_ana_state {
	S31_FREQ_ANA_STRICT,
	S31_FREQ_ANA_ARMED,
	S31_FREQ_ANA_POST_CLEAR,
	S31_FREQ_ANA_POST_REASSERT,
	S31_FREQ_ANA_PROVISIONAL,
	S31_FREQ_ANA_VERIFIED,
	S31_FREQ_ANA_FAULT,
};

struct s31_rx_pbus_journal {
	u32 latch, mode, status;
	u32 words[5];
	unsigned int commands;
	bool active;
};

#define S31_MAC_RX_CLK1		0x003be5ff

static const u32 s31_mac_clock_words[] = {
	S31_MAC_RX_CLK1, 0x001be5ff, 0x001be7ff, 0x001be5ff,
};

struct s31_prepared_bench {
	struct s31_icg_bench backend;
	struct s31_prepared_journal journal;
	struct s31_prepared_session session;
	struct s31_runtime *runtime;
	int last_start;
	unsigned int handoff_stage;
	bool runtime_enabled, runtime_ana;
	bool runtime_bbpll_m0, bbpll_route_attempted;
	u32 bbpll_compare_latch[2];
	struct delayed_work expiry;
	__u64 expiry_generation;
	u32 *held_ana;
	u32 held_fe[3];
	bool worker_write, worker_bb_checked, worker_fe_off;
	unsigned int worker_fe_stage, worker_freq_stage;
	bool worker_freq, worker_xtal, worker_xtal_checked;
	bool worker_rf, worker_rf_attempted;
	bool worker_clock, worker_clock_seen;
	bool worker_fe_clock, worker_fe_clock_attempted;
	bool worker_clock_pair, worker_data_attempted, worker_bb80_attempted;
	bool worker_bias_read, worker_bias_test, worker_bias_bit1, worker_bias_ctrl;
	bool worker_bias_vendor, worker_bias_bit1_attempted;
	bool worker_rf_pwr, worker_rf_observe, worker_rf_status_active;
	bool worker_pbus_read, worker_pbus_inverse, worker_pbus_group;
	bool worker_pbus_pending, worker_pbus_debug;
	bool worker_sw_timing, worker_sw_timing_pending;
	bool worker_bbpll_reg4;
	bool worker_powered_reg4, worker_powered_reg4_pending;
	bool worker_adc_digital, worker_adc_digital_pending;
	bool worker_master_trial;
	bool worker_pwdet_fe_inventory, worker_pwdet_fe_partial;
	bool worker_analog_inventory;
	bool worker_tsens_dac;
	bool worker_rc;
	bool worker_filter;
	bool worker_rfpll;
	bool worker_rfpll_freq;
	bool worker_rfpll_ch7;
	bool worker_post_cap;
	bool worker_sar2_xtal, worker_d70b2_xtal_diag;
	bool worker_rx_bootstrap;
	u32 rx_dma_capacity; /* Fixed at worker registration. */
	bool worker_rx_active, worker_rx_analog, worker_rx_noise, worker_rx_dma;
	bool worker_mac_rx;
	bool worker_mac_policy;
	bool worker_mac_tx;
	bool worker_mac_response;
	bool worker_mac_clock, worker_mac_rx_survey, worker_mac_on_base;
	bool worker_mac_on_rx_analog;
	bool worker_mac_on_rx_state, worker_mac_on_rx_reload;
	bool worker_mac_on_rx_format, worker_mac_on_rx_enable;
	bool worker_mac_on_rx_window, worker_mac_rx_format_d92;
	bool worker_mac_rx_beacon_reload_d93;
	bool worker_mac_on_rx_release;
	bool worker_mac_on_rx_sniffer;
	bool worker_mac_on_rx_coex, mac_rx_coex_on;
	bool worker_mac_on_rx_phy_snapshot;
	bool worker_mac_on_rx_lp_route, worker_mac_on_rx_d71;
	bool worker_mac_on_rx_d72, mac_rx_wifipwr_on;
	bool worker_mac_on_rx_d74, worker_mac_on_rx_d75, worker_mac_on_rx_d78;
	bool worker_mac_on_rx_d73, mac_rx_d73_coex_on, d73_uncertain;
	u32 d72_check_gate;
	bool worker_mac_on_rx_lp_root;
	bool worker_mac_on_tx_isolation;
	unsigned int mac_on_base_attempted, mac_on_base_verified;
	unsigned int mac_clock_attempted, mac_clock_verified;
	struct s31_rx_pbus_journal rx_pbus;
	bool worker_rx_clock_on;
	bool worker_rfpll_cap;
	enum s31_freq_ana_state freq_ana_state;
	u32 freq_ana_observed;
	u32 freq_ana_verified;
	u32 freq_ana_command;
	const char *freq_ana_phase;
	const char *freq_ana_boundary;
	unsigned int worker_pwdet_fe_stores;
	unsigned int worker_master_stores;
	bool worker_bias_m0_test, worker_bias_m0_store_pending;
	u32 worker_bb80;
	u32 worker_clock_saved[5];
	u32 worker_rf_saved;
	struct device *dev;
	struct s31_icg_bench *b;
	void __iomem *sys, *lp;
	u32 ctrl, xtal, pmu_clk, pmu_power, ana_power_expected;
};

#define S31_LPCON_WIFI_LP_CLK_CONF	0x0c
#define S31_LPCON_CLK_CONF	0x18
#define S31_LPCON_CLK_FORCE	0x1c
#define S31_LPCON_CLK_MAP	0x20
#define S31_LPCON_D71_STATE_MAP	0x66660000
#define S31_LPCON_WIFI_RC_SLOW	BIT(0)
#define S31_LPCON_DEST_FORCE	GENMASK(1, 0)
#define S31_LPCON_CLK_BASE	BIT(2)
#define S31_LPCON_CLK_COEX	BIT(1)
#define S31_LPCON_CLK_WIFIPWR	BIT(0)

/* Keep the underlying PREPARED journal at its original endpoint. */
static u32 s31_prepared_clk1(const struct s31_prepared_bench *p)
{
	u32 base = p->journal.expected[S31_PREP_CLK1];
	unsigned int attempted = p->mac_clock_attempted;
	unsigned int verified = p->mac_clock_verified;

	if (!attempted)
		return base;
	if (!p->worker_mac_clock || !p->runtime_enabled ||
	    p->b->runtime_owner != p || p->worker_master_stores != 2 || base != S31_MAC_RX_CLK1 ||
	    attempted >= ARRAY_SIZE(s31_mac_clock_words) ||
	    (verified != attempted && verified + 1 != attempted))
		return U32_MAX;
	return s31_mac_clock_words[attempted];
}

/* Observations only. The caller must enforce the phase-specific policy. */
static int s31_prepared_check_policy(struct s31_prepared_journal *j, u32 gate)
{
	struct s31_prepared_bench *p = container_of(j, struct s31_prepared_bench, journal);
	struct s31_icg_bench *b = p->b;
	const u32 *w = j->expected;
	u32 state = 0, conf, ctrl, xtal, clk1 = s31_prepared_clk1(p);

	lockdep_assert_held(&s31_icg_bench_lock);
	if (w[S31_PREP_SELECT])
		state |= S31_PMU_STATE_ACTIVE | S31_PMU_ICG_SWITCH;
	if (clk1 == U32_MAX || IS_ENABLED(CONFIG_IIO) || s31_icg_bench_fault ||
	    !s31_icg_bench_base_policy_conf(b, w[S31_PREP_PLL] & S31_MODEM_CONF_FIELDS) ||
	    regmap_read(b->hp, S31_HP_MODEM_CONF, &conf) || conf != w[S31_PREP_PLL] ||
	    regmap_read(b->hp, S31_HP_MODEM_CTRL0, &ctrl) || ctrl != p->ctrl ||
	    readl(b->pmu + S31_PMU_PWR_STATE) != p->pmu_power ||
	    (p->ana_power_expected == 0xc0000000 &&
	     readl(b->pmu + 0x208) != p->ana_power_expected) ||
	    (readl(b->pmu + S31_PMU_CLK_STATE0) &
	     (S31_PMU_ICG_CODE_MASK | S31_PMU_ICG_SWITCH)) != state ||
	    readl(b->pmu + S31_PMU_ACTIVE_ICG_MODEM) != w[S31_PREP_SELECT] ||
	    readl(b->pmu + S31_PMU_CLK_STATE3) != S31_MODEM_PLL_STATE)
		return 0;

	return readl(p->sys + 0x30) == 0x02508080 &&
	       readl(p->lp + 0x58) == 0x02508150 &&
	       readl(p->sys + 0x0c) == w[S31_PREP_SYS] &&
	       readl(p->lp + 0x20) == w[S31_PREP_LP] &&
	       (gate == U32_MAX || readl(p->lp + S31_LPCON_CLK_CONF) == gate) &&
	       readl(p->sys + 0x04) == w[S31_PREP_CLK0] &&
	       readl(p->sys + S31_MODEM_CLK_CONF1) == clk1 &&
	       (!(conf & S31_MODEM_PLL_MASK) ||
		readl(p->sys + S31_MODEM_RST_CONF) == w[S31_PREP_RESET]) &&
	       !regmap_read(b->lp_aon, S31_LP_HP_CLK_CTRL, &xtal) && xtal == p->xtal &&
	       !s31_sar_read(p->dev, b, "prepared-check", false);
}

static int s31_prepared_check_hw(struct s31_prepared_journal *j)
{
	struct s31_prepared_bench *p = container_of(j, struct s31_prepared_bench, journal);
	u32 gate = S31_LPCON_CLK_BASE;

	if (p->d73_uncertain)
		return 0;
	if (p->mac_rx_d73_coex_on) {
		if (!p->worker_mac_on_rx_d73 || !p->mac_rx_wifipwr_on)
			return 0;
		gate |= S31_LPCON_CLK_COEX;
	}
	if (p->mac_rx_wifipwr_on) {
		if (!p->worker_mac_on_rx_d72 || p->worker_mac_on_rx_coex || p->mac_rx_coex_on)
			return 0;
		gate |= S31_LPCON_CLK_WIFIPWR;
	} else if (p->mac_rx_coex_on) {
		gate |= S31_LPCON_CLK_COEX;
	}
	lockdep_assert_held(&s31_icg_bench_lock);
	return s31_prepared_check_policy(j, gate);
}

/* The write journal remains strictly boot-only. */
static int s31_prepared_check(struct s31_prepared_journal *j)
{
	return system_state == SYSTEM_SCHEDULING && s31_prepared_check_hw(j);
}

struct s31_lp_sample {
	u32 pwr0, wakeup, cpu_ctrl;
};

static int s31_prepared_lp_sample(struct s31_icg_bench *b,
				  struct s31_lp_sample *sample)
{
	if (!b->lp_peri || readl(b->pmu + S31_PMU_LPPERIPH) != S31_PMU_FORCE_ON)
		return -EAGAIN;

	sample->pwr0 = readl(b->pmu + S31_PMU_LP_CPU_PWR0);
	sample->wakeup = readl(b->pmu + S31_PMU_LP_CPU_PWR2);
	sample->cpu_ctrl = readl(b->lp_peri + S31_LP_CPU_CTRL);

	if (sample->pwr0 == U32_MAX || sample->wakeup == U32_MAX ||
	    sample->cpu_ctrl == U32_MAX ||
	    sample->pwr0 != readl(b->pmu + S31_PMU_LP_CPU_PWR0) ||
	    sample->wakeup != readl(b->pmu + S31_PMU_LP_CPU_PWR2) ||
	    sample->cpu_ctrl != readl(b->lp_peri + S31_LP_CPU_CTRL) ||
	    readl(b->pmu + S31_PMU_LPPERIPH) != S31_PMU_FORCE_ON)
		return -EAGAIN;

	return 0;
}

static void s31_prepared_lp_log(struct device *dev, struct s31_icg_bench *b,
				const char *phase)
{
	struct s31_lp_sample sample;

	if (s31_prepared_lp_sample(b, &sample)) {
		dev_info(dev, "modem-lp-cpu %s unstable\n", phase);
		return;
	}

	dev_info(dev, "modem-lp-cpu %s pwr0=%08x wakeup=%08x ctrl=%08x\n",
		 phase, sample.pwr0, sample.wakeup, sample.cpu_ctrl);
}

static int s31_prepared_write(struct s31_prepared_journal *j,
			      const struct s31_prepared_step *s, u32 value)
{
	struct s31_prepared_bench *p = container_of(j, struct s31_prepared_bench, journal);
	struct s31_icg_bench *b = p->b;

	if (!s31_runtime_write_allowed(b))
		return -EIO;

	switch (s->word) {
	case S31_PREP_SYS:
	case S31_PREP_LP:
		return s31_icg_bench_update(b, s->word == S31_PREP_SYS ?
					    S31_ICG_SYSCON : S31_ICG_LPCON,
					    s->mask, value & s->mask);
	case S31_PREP_SELECT:
		return s31_icg_select(b, value, value ? S31_PMU_STATE_ACTIVE : 0);
	case S31_PREP_PLL:
		return regmap_update_bits(b->hp, S31_HP_MODEM_CONF, s->mask, value & s->mask);
	case S31_PREP_RESET:
		return s31_wifi_bb_reset(p->dev, b, p->sys, p->lp,
					 j->expected[S31_PREP_PLL], j->expected[S31_PREP_CLK1]);
	case S31_PREP_CLK1:
		writel(value, p->sys + S31_MODEM_CLK_CONF1);
		break;
	case S31_PREP_CLK0:
		writel(value, p->sys + 0x04);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int s31_prepared_take(void *ctx, enum s31_cal_resource r)
{
	struct s31_prepared_bench *p = ctx;

	/* Local admission under the probe mutex, with no cross-firmware grant. */
	if (r == S31_CAL_RADIO_GRANT) {
		if (p->b->granted || !p->journal.check(&p->journal))
			return -EAGAIN;
		p->b->granted = true;
	}
	if (!p->b->granted)
		return -EIO;
	return s31_prepared_move(&p->journal, r, true);
}

static int s31_prepared_drop(void *ctx, enum s31_cal_resource r)
{
	struct s31_prepared_bench *p = ctx;
	int ret;

	if (!p->b->granted)
		return -EIO;
	ret = s31_prepared_move(&p->journal, r, false);
	if (!ret && r == S31_CAL_RADIO_GRANT)
		p->b->granted = false;
	return ret;
}

/* Private boot probe only. No path to vendor execution or asynchronous RF work. */
static int s31_prepared_verify(void *ctx)
{
	struct s31_prepared_bench *p = ctx;
	struct s31_cal_lease *lease = p->runtime_enabled ?
		&p->runtime->session.lease : &p->session.lease;

	if (!p->b->granted || lease->phase != S31_CAL_PREPARED ||
	    lease->prefix != S31_CAL_RESOURCE_COUNT ||
	    lease->last_call || lease->in_flight ||
	    p->journal.verified != ARRAY_SIZE(s31_prepared_steps) ||
	    p->journal.attempted != p->journal.verified ||
	    s31_prepared_clk1(p) == U32_MAX ||
	    p->journal.expected[S31_PREP_CLK0] != (S31_CAL_CLK0_BASE | S31_CAL_SEC_APB) ||
	    p->journal.expected[S31_PREP_CLK1] != (S31_CAL_CLK1_BASE | S31_CAL_BT_BB |
						    S31_CAL_BT_APB))
		return -EIO;
	return p->journal.check(&p->journal) ? 1 : -EIO;
}

/*
 * Observe the already qualified controller window only while the complete
 * PREPARED clock policy holds. No CTRL/selector/route write, no reset,
 * no access to the distinct LP master, no runtime grant.
 */
enum s31_ana_observed {
	S31_ANA_OBS_DATE, S31_ANA_OBS_CTRL0, S31_ANA_OBS_CTRL1,
	S31_ANA_OBS_TIMING0, S31_ANA_OBS_TIMING1, S31_ANA_OBS_BURST,
	S31_ANA_OBS_CFG, S31_ANA_OBS_ROUTE, S31_ANA_OBS_ARB,
	S31_ANA_OBS_SW0, S31_ANA_OBS_SW1, S31_ANA_OBS_BURST_CTRL,
	S31_ANA_OBS_COUNT,
};

/* A matching idle sample is an observation, never an ownership grant. */
static bool s31_prepared_ana_samples_match(const u32 *first, const u32 *second)
{
	unsigned int i;

	for (i = 0; i < S31_ANA_OBS_COUNT; i++)
		if (first[i] == U32_MAX || first[i] != second[i])
			return false;

	return (first[S31_ANA_OBS_DATE] & GENMASK(27, 0)) == S31_ANA_DATE_ID &&
	       !((first[S31_ANA_OBS_CTRL0] | first[S31_ANA_OBS_CTRL1]) & S31_ANA_BUSY) &&
	       !(first[S31_ANA_OBS_BURST] & (BIT(1) | BIT(2))) &&
	       !(first[S31_ANA_OBS_ARB] & S31_ANA_ARB_DIS);
}

static int s31_prepared_ana_sample(struct s31_prepared_bench *p, u32 *sample)
{
	static const unsigned int offsets[S31_ANA_OBS_COUNT] = {
		[S31_ANA_OBS_DATE] = S31_ANA_DATE,
		[S31_ANA_OBS_CTRL0] = 0x00,
		[S31_ANA_OBS_CTRL1] = 0x04,
		[S31_ANA_OBS_TIMING0] = 0x08,
		[S31_ANA_OBS_TIMING1] = 0x0c,
		[S31_ANA_OBS_BURST] = 0x14,
		[S31_ANA_OBS_CFG] = S31_ANA_CONF1,
		[S31_ANA_OBS_ROUTE] = S31_ANA_CONF2,
		[S31_ANA_OBS_ARB] = 0x2c,
		[S31_ANA_OBS_SW0] = 0x24,
		[S31_ANA_OBS_SW1] = 0x28,
		[S31_ANA_OBS_BURST_CTRL] = 0x10,
	};
	struct s31_prepared_session *session = p->runtime_enabled ?
		&p->runtime->session : &p->session;
	void __iomem *ana = p->b->ana;
	u32 second[S31_ANA_OBS_COUNT];
	unsigned int i;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (!ana || s31_prepared_session_verify(session) ||
	    readl(p->b->pmu + 0x208) != p->ana_power_expected)
		return -EIO;
	sample[S31_ANA_OBS_DATE] = readl(ana + S31_ANA_DATE);
	if ((sample[S31_ANA_OBS_DATE] & GENMASK(27, 0)) != S31_ANA_DATE_ID)
		return -EIO;
	for (i = 1; i < ARRAY_SIZE(offsets); i++)
		sample[i] = i < S31_ANA_OBS_SW0 || p->worker_sw_timing ?
			readl(ana + offsets[i]) : 0;
	if (s31_prepared_session_verify(session) ||
	    readl(p->b->pmu + 0x208) != p->ana_power_expected)
		return -EIO;
	second[S31_ANA_OBS_DATE] = readl(ana + S31_ANA_DATE);
	if ((second[S31_ANA_OBS_DATE] & GENMASK(27, 0)) != S31_ANA_DATE_ID)
		return -EIO;
	for (i = 1; i < ARRAY_SIZE(offsets); i++)
		second[i] = i < S31_ANA_OBS_SW0 || p->worker_sw_timing ?
			readl(ana + offsets[i]) : 0;
	if (!s31_prepared_ana_samples_match(sample, second) ||
	    readl(p->b->pmu + 0x208) != p->ana_power_expected ||
	    s31_prepared_session_verify(session))
		return -EIO;
	return 0;
}

/*
 * The control windows have already been qualified by the journal.
 * Observe the analog clock prerequisites without touching the analog
 * master in IDLE. Configuration bits are not measured clock activity.
 */
struct s31_ana_clock_sample {
	u32 hp_ctrl, hp, sys, sys_map, lp, lp_force, lp_map, lp_reset;
	u32 ana_power, state, pll_state;
};

static int s31_ana_clock_read(struct s31_prepared_bench *p,
			      struct s31_ana_clock_sample *v)
{
	if (regmap_read(p->b->hp, S31_HP_MODEM_CTRL0, &v->hp_ctrl) ||
	    regmap_read(p->b->hp, S31_HP_MODEM_CONF, &v->hp))
		return -EAGAIN;
	v->sys = readl(p->sys + 0x04);
	v->sys_map = readl(p->sys + 0x0c);
	v->lp = readl(p->lp + 0x18);
	v->lp_force = readl(p->lp + 0x1c);
	v->lp_map = readl(p->lp + 0x20);
	v->lp_reset = readl(p->lp + 0x24);
	v->ana_power = readl(p->b->pmu + 0x208);
	v->state = readl(p->b->pmu + S31_PMU_CLK_STATE0);
	v->pll_state = readl(p->b->pmu + S31_PMU_CLK_STATE3);
	if (v->hp_ctrl == U32_MAX || v->hp == U32_MAX ||
	    v->sys == U32_MAX || v->sys_map == U32_MAX ||
	    v->lp == U32_MAX || v->lp_force == U32_MAX || v->lp_map == U32_MAX ||
	    v->lp_reset == U32_MAX || v->ana_power == U32_MAX ||
	    v->state == U32_MAX || v->pll_state == U32_MAX)
		return -EAGAIN;
	return 0;
}

static int s31_ana_clock_observe(struct s31_prepared_bench *p,
				 struct s31_ana_clock_sample *v)
{
	struct s31_ana_clock_sample second;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (!p->b->ana || !s31_prepared_check_hw(&p->journal) ||
	    s31_ana_clock_read(p, v) || s31_ana_clock_read(p, &second) ||
	    memcmp(v, &second, sizeof(*v)) ||
	    !s31_prepared_check_hw(&p->journal))
		return -EAGAIN;
	return 0;
}

static void s31_ana_clock_log(struct device *dev, struct s31_prepared_bench *p,
			      const char *phase)
{
	struct s31_ana_clock_sample v;

	if (!p->b->ana)
		return;
	if (s31_ana_clock_observe(p, &v)) {
		dev_info(dev, "modem-ana-clock %s unstable\n", phase);
		return;
	}
	dev_info(dev, "modem-ana-clock %s hp_ctrl=%08x hp=%08x sys=%08x sys_map=%08x lp=%08x lp_force=%08x lp_map=%08x lp_reset=%08x ana_power=%08x state=%08x pll_state=%08x\n",
		 phase, v.hp_ctrl, v.hp, v.sys, v.sys_map, v.lp, v.lp_force,
		 v.lp_map, v.lp_reset, v.ana_power, v.state, v.pll_state);
}

/*
 * PAU can issue register writes independently of the HP CPUs. Observe
 * only the already accessible HP and PMU control windows. Neither
 * a disabled transition nor a clock/reset configuration proves
 * exclusion of the PAU or its LP-owned descriptor list.
 */
#define S31_HP_REGDMA_CTRL	0x080
#define S31_REGDMA_CLK_EN	BIT(0)
#define S31_REGDMA_RST_EN	BIT(1)
#define S31_PMU_ACTIVE_BACKUP	0x024
#define S31_PMU_MODEM_BACKUP	0x064
#define S31_PMU_SLEEP_BACKUP	0x0a4
#define S31_PMU_ACTIVE_BACKUP_EN	(BIT(29) | BIT(30) | BIT(11) | BIT(12))
#define S31_PMU_MODEM_BACKUP_EN	(BIT(29) | BIT(11))
#define S31_PMU_SLEEP_BACKUP_EN	(BIT(30) | BIT(31) | BIT(12) | BIT(13))
#define S31_PMU_BACKUP_STATE	GENMASK(17, 13)

struct s31_pau_sample {
	u32 ctrl, active, modem, sleep, state;
};

static int s31_pau_read(struct s31_prepared_bench *p, struct s31_pau_sample *v)
{
	if (regmap_read(p->b->hp, S31_HP_REGDMA_CTRL, &v->ctrl))
		return -EAGAIN;
	v->active = readl(p->b->pmu + S31_PMU_ACTIVE_BACKUP);
	v->modem = readl(p->b->pmu + S31_PMU_MODEM_BACKUP);
	v->sleep = readl(p->b->pmu + S31_PMU_SLEEP_BACKUP);
	v->state = readl(p->b->pmu + S31_PMU_PWR_STATE);
	if (v->ctrl == U32_MAX || v->active == U32_MAX || v->modem == U32_MAX ||
	    v->sleep == U32_MAX || v->state == U32_MAX)
		return -EAGAIN;
	return 0;
}

static int s31_pau_observe(struct s31_prepared_bench *p, struct s31_pau_sample *v)
{
	struct s31_pau_sample second;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (!p->b->pau_snapshot || !s31_prepared_check_hw(&p->journal) ||
	    s31_pau_read(p, v) || s31_pau_read(p, &second) ||
	    memcmp(v, &second, sizeof(*v)) ||
	    !s31_prepared_check_hw(&p->journal))
		return -EAGAIN;
	return 0;
}

static bool s31_pau_transition_enabled(const struct s31_pau_sample *v)
{
	return (v->active & S31_PMU_ACTIVE_BACKUP_EN) ||
	       (v->modem & S31_PMU_MODEM_BACKUP_EN) ||
	       (v->sleep & S31_PMU_SLEEP_BACKUP_EN);
}

static void s31_pau_log(struct device *dev, struct s31_prepared_bench *p,
			const char *phase)
{
	struct s31_pau_sample v;

	if (!p->b->pau_snapshot)
		return;
	if (s31_pau_observe(p, &v)) {
		dev_info(dev, "modem-pau %s unstable\n", phase);
		return;
	}
	dev_info(dev, "modem-pau %s ctrl=%08x active=%08x modem=%08x sleep=%08x state=%08x\n",
		 phase, v.ctrl, v.active, v.modem, v.sleep, v.state);
}

/*
 * New aperture qualification only. Do not follow link addresses or write
 * any control word. An endpoint read may still fail on early silicon;
 * this profile is opt-in and recoverable by the external flash bench.
 */
static int s31_handoff_words(void __iomem *base, const u32 *offsets,
			     u32 *values, unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		values[i] = readl(base + offsets[i]);
		if (values[i] == U32_MAX)
			return -EAGAIN;
	}
	for (i = 0; i < count; i++)
		if (values[i] != readl(base + offsets[i]))
			return -EAGAIN;
	return 0;
}

static int s31_handoff_observe(struct s31_prepared_bench *p)
{
	static const u32 sys_offsets[] = { 0x0, 0x8, 0xc, 0x154, 0x158, 0x15c };
	static const u32 pau_offsets[] = { 0x3fc, 0, 4, 8, 0xc, 0x10, 0x14, 0x18, 0x1c };
	static const u32 pwr_offsets[] = { 0xa4, 0, 4, 8, 0xc, 0x10, 0x14, 0x18 };
	struct s31_icg_bench *b = p->b;
	struct s31_pau_sample control;
	struct s31_lp_sample lp;
	u32 sys[ARRAY_SIZE(sys_offsets)], pau[ARRAY_SIZE(pau_offsets)];
	u32 pwr[ARRAY_SIZE(pwr_offsets)], date;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (!b->lp_sys || !b->pau || !b->lp_pwr ||
	    system_state != SYSTEM_SCHEDULING ||
	    !s31_prepared_check_hw(&p->journal) ||
	    s31_prepared_lp_sample(b, &lp) || lp.wakeup ||
	    s31_pau_observe(p, &control) || control.ctrl != S31_REGDMA_CLK_EN ||
	    s31_pau_transition_enabled(&control))
		return -EAGAIN;

	dev_info(p->dev, "modem-handoff probing LP_SYS\n");
	date = readl(b->lp_sys + 0);
	dev_info(p->dev, "modem-handoff LP_SYS date-probe=%08x\n", date);
	if (date != 0x20250923 ||
	    s31_handoff_words(b->lp_sys, sys_offsets, sys, ARRAY_SIZE(sys)) ||
	    sys[0] != 0x20250923)
		return -EAGAIN;
	dev_info(p->dev, "modem-handoff lp_sys date=%08x ctrl=%08x clk=%08x cfg0=%08x cfg1=%08x head=%08x\n",
		 sys[0], sys[1], sys[2], sys[3], sys[4], sys[5]);

	dev_info(p->dev, "modem-handoff probing PAU\n");
	date = readl(b->pau + 0x3fc);
	dev_info(p->dev, "modem-handoff PAU date-probe=%08x\n", date);
	if ((date & GENMASK(27, 0)) != 0x02309150 ||
	    s31_handoff_words(b->pau, pau_offsets, pau, ARRAY_SIZE(pau)) ||
	    (pau[0] & GENMASK(27, 0)) != 0x02309150)
		return -EAGAIN;
	dev_info(p->dev, "modem-handoff pau date=%08x conf=%08x clk=%08x etm=%08x link=%08x peri=%08x mem=%08x ena=%08x raw=%08x\n",
		 pau[0], pau[1], pau[2], pau[3], pau[4], pau[5], pau[6], pau[7], pau[8]);

	dev_info(p->dev, "modem-handoff probing LP_PWR\n");
	date = readl(b->lp_pwr + 0xa4);
	dev_info(p->dev, "modem-handoff LP_PWR date-probe=%08x\n", date);
	if ((date & GENMASK(30, 0)) != 0x00250718 ||
	    s31_handoff_words(b->lp_pwr, pwr_offsets, pwr, ARRAY_SIZE(pwr)) ||
	    (pwr[0] & GENMASK(30, 0)) != 0x00250718)
		return -EAGAIN;
	dev_info(p->dev, "modem-handoff lp_pwr date=%08x cfg=%08x sts=%08x ctrl=%08x wake=%08x reject=%08x wake_cause=%08x reject_cause=%08x\n",
		 pwr[0], pwr[1], pwr[2], pwr[3], pwr[4], pwr[5], pwr[6], pwr[7]);

	if (!s31_prepared_check_hw(&p->journal) ||
	    s31_pau_observe(p, &control) || control.ctrl != S31_REGDMA_CLK_EN ||
	    s31_pau_transition_enabled(&control) ||
	    s31_prepared_lp_sample(b, &lp) || lp.wakeup)
		return -EAGAIN;
	dev_info(p->dev, "modem-handoff observed; external grant absent\n");
	return 0;
}

/*
 * Restricted no-vendor experiment on the qualified virgin boot image.
 * LP_SYS has WT reset/clear fields and a W1C flag. Write only its documented
 * RW fields, not a replay of the full sampled word.
 */
#define S31_LP_SYS_CTRL_BASE	0x1fffc7f8
#define S31_LP_SYS_DISABLE	BIT(0)
#define S31_LP_SYS_CTRL_RW	(BIT(0) | GENMASK(11, 2) | GENMASK(28, 21) | BIT(31))
#define S31_LP_PWR_OFF		0x00000040

static bool s31_handoff_control_raw(struct s31_prepared_bench *p, u32 lp_ctrl, u32 pau_ctrl)
{
	struct s31_icg_bench *b = p->b;
	struct s31_pau_sample control;
	struct s31_lp_sample lp;

	if (!b->lp_sys || !b->lp_pwr || !b->pau ||
	    s31_prepared_lp_sample(b, &lp) ||
	    lp.pwr0 != 0x1ff00001 || lp.wakeup || lp.cpu_ctrl ||
	    s31_pau_read(p, &control) || control.ctrl != pau_ctrl ||
	    control.active || control.modem || control.sleep ||
	    control.state != 0x00802000)
		return false;

	/* No PAU aperture access while its interface clock is gated. */
	return readl(b->lp_sys) == 0x20250923 &&
	       readl(b->lp_sys + 0x8) == lp_ctrl &&
	       readl(b->lp_sys + 0xc) == 0x4001 &&
	       readl(b->lp_sys + 0x154) == 0x0006414a &&
	       readl(b->lp_sys + 0x158) == 0x00019064 &&
	       !readl(b->lp_sys + 0x15c) &&
	       readl(b->lp_pwr + 0xa4) == 0x00250718 &&
	       readl(b->lp_pwr) == 0x700 &&
	       readl(b->lp_pwr + 0x4) == S31_LP_PWR_OFF &&
	       !readl(b->lp_pwr + 0x8) && !readl(b->lp_pwr + 0xc) &&
	       !readl(b->lp_pwr + 0x10) && !readl(b->lp_pwr + 0x14) &&
	       !readl(b->lp_pwr + 0x18);
}

static bool s31_handoff_control(struct s31_prepared_bench *p, u32 lp_ctrl, u32 pau_ctrl)
{
	return s31_prepared_check_hw(&p->journal) &&
	       s31_handoff_control_raw(p, lp_ctrl, pau_ctrl) &&
	       s31_handoff_control_raw(p, lp_ctrl, pau_ctrl) &&
	       s31_prepared_check_hw(&p->journal);
}

static bool s31_handoff_pau_virgin(struct s31_prepared_bench *p)
{
	static const u32 offsets[] = { 0, 4, 8, 0xc, 0x10, 0x14, 0x18, 0x1c };
	struct s31_icg_bench *b = p->b;
	u32 values[ARRAY_SIZE(offsets)];
	unsigned int ctrl, i;

	if (regmap_read(b->hp, S31_HP_REGDMA_CTRL, &ctrl) ||
	    ctrl != S31_REGDMA_CLK_EN ||
	    readl(b->pau + 0x3fc) != 0x02309150 ||
	    s31_handoff_words(b->pau, offsets, values, ARRAY_SIZE(values)))
		return false;
	for (i = 0; i < ARRAY_SIZE(values); i++)
		if (values[i])
			return false;
	return true;
}

static bool s31_handoff_inhibited(struct s31_prepared_bench *p)
{
	const u32 lp = S31_LP_SYS_CTRL_BASE | S31_LP_SYS_DISABLE;

	lockdep_assert_held(&s31_icg_bench_lock);
	return p->handoff_stage == 3 &&
	       s31_handoff_control(p, lp, S31_REGDMA_RST_EN) &&
	       s31_handoff_control(p, lp, S31_REGDMA_RST_EN);
}

static int s31_handoff_fault(struct s31_prepared_bench *p)
{
	s31_icg_bench_fault = true;
	dev_err(p->dev, "modem-handoff inhibition uncertain stage=%u; claims pinned\n",
		p->handoff_stage);
	return -EIO;
}

static int s31_handoff_inhibit(struct s31_prepared_bench *p)
{
	const u32 lp = S31_LP_SYS_CTRL_BASE | S31_LP_SYS_DISABLE;
	struct s31_icg_bench *b = p->b;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (system_state != SYSTEM_SCHEDULING || p->handoff_stage ||
	    !s31_handoff_control(p, S31_LP_SYS_CTRL_BASE, S31_REGDMA_CLK_EN) ||
	    !s31_handoff_pau_virgin(p) ||
	    !s31_handoff_control(p, S31_LP_SYS_CTRL_BASE, S31_REGDMA_CLK_EN))
		return -EAGAIN;

	p->handoff_stage = 1;
	writel(lp & S31_LP_SYS_CTRL_RW, b->lp_sys + 0x8);
	if (!s31_handoff_control(p, lp, S31_REGDMA_CLK_EN) ||
	    !s31_handoff_pau_virgin(p))
		return s31_handoff_fault(p);

	/* The pinned SDK gates the REGDMA clock, then asserts reset. */
	p->handoff_stage = 2;
	if (regmap_update_bits(b->hp, S31_HP_REGDMA_CTRL, S31_REGDMA_CLK_EN, 0) ||
	    !s31_handoff_control(p, lp, 0))
		return s31_handoff_fault(p);
	p->handoff_stage = 3;
	if (regmap_update_bits(b->hp, S31_HP_REGDMA_CTRL,
			       S31_REGDMA_RST_EN, S31_REGDMA_RST_EN) ||
	    !s31_handoff_inhibited(p))
		return s31_handoff_fault(p);

	dev_info(p->dev, "modem-handoff inhibited LP disable=1 PAU clock=0 reset=1; no grant\n");
	s31_pau_log(p->dev, p, "inhibited");
	return 0;
}

static int s31_handoff_restore(struct s31_prepared_bench *p)
{
	const u32 lp = S31_LP_SYS_CTRL_BASE | S31_LP_SYS_DISABLE;
	struct s31_icg_bench *b = p->b;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (!s31_handoff_inhibited(p))
		return s31_handoff_fault(p);

	/* SDK enable order: clock on before releasing reset. */
	if (regmap_update_bits(b->hp, S31_HP_REGDMA_CTRL,
			       S31_REGDMA_CLK_EN, S31_REGDMA_CLK_EN) ||
	    !s31_handoff_control(p, lp, S31_REGDMA_CLK_EN | S31_REGDMA_RST_EN))
		return s31_handoff_fault(p);
	if (regmap_update_bits(b->hp, S31_HP_REGDMA_CTRL, S31_REGDMA_RST_EN, 0) ||
	    !s31_handoff_control(p, lp, S31_REGDMA_CLK_EN) ||
	    !s31_handoff_pau_virgin(p))
		return s31_handoff_fault(p);
	writel(S31_LP_SYS_CTRL_BASE & S31_LP_SYS_CTRL_RW, b->lp_sys + 0x8);
	if (!s31_handoff_control(p, S31_LP_SYS_CTRL_BASE, S31_REGDMA_CLK_EN) ||
	    !s31_handoff_pau_virgin(p))
		return s31_handoff_fault(p);
	p->handoff_stage = 0;
	dev_info(p->dev, "modem-handoff inhibition restored exactly\n");
	return 0;
}

/* No external reservation producer exists for this profile. */
static int s31_runtime_no_grant(void *ctx)
{
	return 0;
}

static int s31_runtime_idle_baseline(void *ctx)
{
	struct s31_prepared_bench *p = ctx;

	return !p->b->granted && s31_prepared_check_hw(&p->journal);
}

/* start requires complete ops, even for refusal. Keep the backend inert. */
static int s31_runtime_no_resource(void *ctx, enum s31_cal_resource resource)
{
	return -EOPNOTSUPP;
}

static __u64 s31_runtime_now_ms(void *ctx)
{
	return ktime_to_ms(ktime_get());
}

static int s31_runtime_no_arm(void *ctx, __u64 generation, __u64 deadline_ms)
{
	return -EOPNOTSUPP;
}

static int s31_runtime_negative_init(struct s31_prepared_bench *p)
{
	struct s31_runtime *r;

	r = devm_kzalloc(p->dev, sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;

	r->ops.resource.ctx = p;
	r->ops.resource.take = s31_runtime_no_resource;
	r->ops.resource.drop = s31_runtime_no_resource;
	r->ops.resource.verify = s31_runtime_no_grant;
	r->ops.resource.quiet = s31_runtime_no_grant;
	r->ops.grant = s31_runtime_no_grant;
	r->ops.idle = s31_runtime_idle_baseline;
	r->ops.now_ms = s31_runtime_now_ms;
	r->ops.arm = s31_runtime_no_arm;
	r->journal = &p->journal;
	if (!s31_runtime_idle(r))
		return -EAGAIN;
	p->last_start = -ENODATA;
	p->runtime = r;
	return 0;
}

/*
 * Scope: trusted fixed boot image, no vendor call, no other modem/SAR
 * driver, LP disabled and PAU held reset. This is a clock-only bench
 * reservation, not the analog-master or RF ownership contract.
 * Check independent inhibit before every write, including subwrites.
 */
static int s31_runtime_clock_grant(void *ctx)
{
	struct s31_prepared_bench *p = ctx;
	const u32 lp = S31_LP_SYS_CTRL_BASE | S31_LP_SYS_DISABLE;

	lockdep_assert_held(&s31_icg_bench_lock);
	return system_state == SYSTEM_RUNNING && p->runtime_enabled &&
	       !p->runtime->closed && !s31_icg_bench_fault &&
	       p->handoff_stage == 3 && s31_fe_sar_baseline(p->b) &&
	       (p->ana_power_expected != 0xc0000000 ||
		readl(p->b->pmu + 0x208) == p->ana_power_expected) &&
	       s31_handoff_control_raw(p, lp, S31_REGDMA_RST_EN) &&
	       !s31_sar_read(p->dev, p->b, "runtime-grant", false) &&
	       s31_handoff_control_raw(p, lp, S31_REGDMA_RST_EN) &&
	       (p->ana_power_expected != 0xc0000000 ||
		readl(p->b->pmu + 0x208) == p->ana_power_expected);
}

static bool s31_runtime_write_allowed(struct s31_icg_bench *b)
{
	return !b->runtime_owner || s31_runtime_clock_grant(b->runtime_owner) == 1;
}

static int s31_runtime_clock_check(struct s31_prepared_journal *j)
{
	struct s31_prepared_bench *p = container_of(j, struct s31_prepared_bench, journal);

	return s31_runtime_clock_grant(p) == 1 && s31_prepared_check_hw(j) &&
	       s31_runtime_clock_grant(p) == 1;
}

static int s31_runtime_clock_quiet(void *ctx)
{
	struct s31_prepared_bench *p = ctx;
	struct s31_cal_lease *l = &p->runtime->session.lease;

	/* No vendor entry exists in this profile, including partial prefixes. */
	return !l->last_call && !l->in_flight && !p->worker_fe_stage &&
	       !p->worker_freq_stage && !p->worker_xtal_checked &&
	       !p->worker_rf_attempted && !p->worker_clock_seen &&
	       !p->worker_fe_clock_attempted && !p->worker_data_attempted &&
	       !p->worker_bb80_attempted && !p->worker_bias_bit1_attempted &&
	       !p->worker_bias_m0_store_pending && !p->worker_pbus_pending &&
	       !p->worker_sw_timing_pending && !p->worker_powered_reg4_pending &&
	       !p->worker_adc_digital_pending && !p->worker_master_stores &&
	       !p->mac_clock_attempted &&
	       p->b->granted &&
	       p->journal.attempted == p->journal.verified &&
	       s31_runtime_clock_check(&p->journal);
}

static void s31_runtime_latch(struct s31_prepared_bench *p)
{
	s31_cal_fault(&p->runtime->session.lease);
	s31_icg_bench_fault = true;
	if (p->worker_bias_bit1_attempted)
		dev_err(p->dev, "modem-worker bias-bit1 change attempted; restoration unverified\n");
	if (p->worker_bias_m0_store_pending)
		dev_err(p->dev, "modem-worker bias-m0-test store attempted; verification incomplete\n");
	if (p->worker_pbus_pending)
		dev_err(p->dev, "modem-worker PBUS inverse unverified\n");
	if (p->worker_sw_timing_pending)
		dev_err(p->dev, "modem-worker REGI2C SW timing inverse unverified\n");
	if (p->worker_adc_digital_pending)
		dev_err(p->dev, "modem-worker digital ADC restoration unverified\n");
	if (p->worker_powered_reg4_pending)
		dev_err(p->dev, "modem-worker powered BBPLL reg4 restoration unverified\n");
	if (p->bbpll_route_attempted)
		dev_err(p->dev, "modem-runtime BBPLL route attempted; restoration unverified\n");
	dev_err(p->dev, "modem-runtime fault; owner pinned\n");
}

/*
 * Only the fixed, previously qualified BBPLL status read. The trusted
 * clock-only profile excludes the LP/PAU and Linux software competitors.
 * Keep hardware arbitration enabled; do not claim a general RF grant.
 * CTRL1 is a command latch, not a restorable configuration word.
 */
/* SDK BBPLL register 8: LOCK/END set, OVF/UDF clear. */
static bool s31_runtime_bbpll_result(u32 status)
{
	return (status & ~GENMASK(19, 16)) == 0x00c00866;
}

static bool s31_runtime_ana_reference(const u32 *v)
{
	return v[S31_ANA_OBS_DATE] == S31_ANA_DATE_ID &&
	       v[S31_ANA_OBS_CTRL0] == 0 &&
	       (v[S31_ANA_OBS_CTRL1] == 0 ||
		s31_runtime_bbpll_result(v[S31_ANA_OBS_CTRL1])) &&
	       v[S31_ANA_OBS_TIMING0] == 0x07000000 &&
	       v[S31_ANA_OBS_TIMING1] == 0x06000000 &&
	       v[S31_ANA_OBS_BURST] == 0x40000001 &&
	       v[S31_ANA_OBS_CFG] == 0x2d &&
	       v[S31_ANA_OBS_ROUTE] == 4 &&
	       v[S31_ANA_OBS_ARB] == 0x42;
}

static bool s31_runtime_ana_step(struct s31_prepared_bench *p, u32 cfg, u32 ctrl1)
{
	void __iomem *ana = p->b->ana;
	u32 date, first, second, conf, route, timing0, timing1, burst, arb;

	if (s31_runtime_verify(p->runtime) ||
	    readl(p->b->pmu + 0x208) != p->ana_power_expected) {
		dev_err(p->dev, "modem-runtime-bbpll grant/power check failed\n");
		return false;
	}
	date = readl(ana + S31_ANA_DATE);
	first = readl(ana);
	second = readl(ana + 4);
	conf = readl(ana + S31_ANA_CONF1);
	route = readl(ana + S31_ANA_CONF2);
	timing0 = readl(ana + 0x08);
	timing1 = readl(ana + 0x0c);
	burst = readl(ana + 0x14);
	arb = readl(ana + 0x2c);
	/* Upper byte is RO status; bit24 can change with slave selection. */
	if (date == S31_ANA_DATE_ID && !first && second == ctrl1 &&
	    conf == cfg && route == 4 && timing0 == 0x07000000 &&
	    (timing1 == 0x06000000 || (cfg != 0x2d && timing1 == 0x07000000)) &&
	    burst == 0x40000001 && arb == 0x42 &&
	    s31_ana_idle(ana))
		return true;
	dev_err(p->dev, "modem-runtime-bbpll step cfg=%08x/%08x ctrl=%08x/%08x expected=%08x date=%08x route=%08x timing=%08x/%08x burst=%08x arb=%08x\n",
		conf, cfg, first, second, ctrl1, date, route, timing0, timing1, burst, arb);
	return false;
}

static int s31_runtime_bbpll(struct s31_prepared_bench *p)
{
	void __iomem *ana = p->b->ana;
	u32 selected = (0x2d & ~S31_ANA_SLAVES) |
		       (S31_ANA_SLAVES & ~S31_ANA_BBPLL_SELECT);
	u32 final[S31_ANA_OBS_COUNT], status, expected;
	unsigned int i;
	int ret;

	lockdep_assert_held(&s31_icg_bench_lock);
	dev_info(p->dev, "modem-runtime-bbpll initial date=%08x ctrl=%08x/%08x timing=%08x/%08x burst=%08x cfg=%08x route=%08x arb=%08x\n",
		 p->held_ana[0], p->held_ana[1], p->held_ana[2], p->held_ana[3],
		 p->held_ana[4], p->held_ana[5], p->held_ana[6], p->held_ana[7], p->held_ana[8]);
	if (!s31_runtime_ana_reference(p->held_ana) ||
	    !s31_runtime_ana_step(p, 0x2d, p->held_ana[S31_ANA_OBS_CTRL1]))
		return -EIO;
	writel(selected, ana + S31_ANA_CONF1);
	expected = p->held_ana[S31_ANA_OBS_CTRL1];
	for (i = 0; i < 2; i++) {
		if (!s31_runtime_ana_step(p, selected, expected))
			return -EIO;
		/* WR=0, slave 0x66, register 8; route chooses master 1. */
		writel(S31_ANA_BBPLL_STATUS, ana + 4);
		ret = readl_poll_timeout(ana + 4, status,
					 !(status & S31_ANA_BUSY), 1, 10000);
		if (ret || !s31_runtime_bbpll_result(status)) {
			dev_err(p->dev, "modem-runtime-bbpll completion ret=%d status=%08x\n",
				ret, status);
			return -EIO;
		}
		expected = status;
		if (!s31_runtime_ana_step(p, selected, expected))
			return -EIO;
		dev_info(p->dev, "modem-runtime-bbpll generation=%llu read=%u status=%08x data=%02x\n",
			 p->runtime->session.lease.live.generation, i, status,
			 (status >> 16) & 0xff);
	}
	if (!s31_runtime_ana_step(p, selected, expected))
		return -EIO;
	writel(0x2d, ana + S31_ANA_CONF1);
	if (s31_prepared_ana_sample(p, final) ||
	    !s31_runtime_ana_reference(final) ||
	    final[S31_ANA_OBS_CTRL1] != expected)
		return -EIO;
	/* Update only the observed read-result latch; all config is exact. */
	p->held_ana[S31_ANA_OBS_CTRL1] = final[S31_ANA_OBS_CTRL1];
	if (memcmp(p->held_ana, final, sizeof(final)))
		return -EIO;
	dev_info(p->dev, "modem-runtime-bbpll restored cfg=0000002d ctrl1=%08x\n",
		 final[S31_ANA_OBS_CTRL1]);
	return 0;
}

/*
 * ECO0 ROM reads 0x20100028 bit 8 in its frequency wait loop.
 * 0x2010001c and 0x20100890 are read-modify-write control words.
 * Observe only during the restricted no-vendor hold. Neither bit
 * 8 nor a stable control snapshot establishes general RF quiet.
 */
static int s31_runtime_fe_sample(struct s31_prepared_bench *p, u32 *sample)
{
	static const u32 offsets[] = { 0x1c, 0x28, 0x890 };
	unsigned int i;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (!p->b->fe || s31_runtime_verify(p->runtime))
		return -EAGAIN;

	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		sample[i] = readl(p->b->fe + offsets[i]);
		if (sample[i] == U32_MAX)
			return -EIO;
	}
	for (i = 0; i < ARRAY_SIZE(offsets); i++)
		if (sample[i] != readl(p->b->fe + offsets[i]))
			return -EAGAIN;

	return s31_runtime_verify(p->runtime);
}

static void s31_runtime_fe_log(struct s31_prepared_bench *p, const char *phase,
			       const u32 *sample)
{
	dev_info(p->dev, "modem-runtime-fe %s generation=%llu freq_ctrl=%08x freq_state=%08x txrx_ctrl=%08x rom_wait_bit=%u rf_quiet=not_established\n",
		 phase, p->runtime->session.lease.live.generation,
		 sample[0], sample[1], sample[2], !!(sample[1] & BIT(8)));
}

/* Pinned ECO0 vendor force-off sequence and its matching release.
 * This only qualifies the control word, not analog or RF quiescence.
 * Never set arbitrary fields or restore through an uncertain grant.
 */
static const u32 s31_fe_states[] = {
	0x00800050, 0x00800850, 0x00800a50, 0x00800250,
};

static int s31_worker_fe_step(struct s31_prepared_bench *p, unsigned int next,
			      bool restoring)
{
	u32 sample[3];
	unsigned int old = p->worker_fe_stage;
	int ret;

	if (old >= ARRAY_SIZE(s31_fe_states) || next >= ARRAY_SIZE(s31_fe_states))
		return -EIO;
	if ((!restoring && !((old == 0 && next == 1) || (old == 1 && next == 2))) ||
	    (restoring && !(((old == 1 || old == 2) && next == 3) ||
			    (old == 3 && next == 0))))
		return -EINVAL;
	if (p->held_fe[0] || p->held_fe[1] || p->held_fe[2] != s31_fe_states[0] ||
	    !p->worker_bb_checked || s31_runtime_fe_sample(p, sample) ||
	    readl(p->sys + 0x18) || readl(p->sys + 0x18) ||
	    sample[0] || sample[1] || sample[2] != s31_fe_states[old])
		return -EIO;
	if (!restoring && s31_runtime_now_ms(p) >= p->runtime->deadline_ms)
		return -ESTALE;

	/* Record the attempted stage before the store; retain it on fault. */
	p->worker_fe_stage = next ?: 3;
	writel(s31_fe_states[next], p->b->fe + 0x890);
	udelay(1);
	ret = s31_runtime_fe_sample(p, sample);
	if (ret || readl(p->sys + 0x18) || readl(p->sys + 0x18) ||
	    sample[0] || sample[1] || sample[2] != s31_fe_states[next] ||
	    s31_runtime_verify(p->runtime))
		return -EIO;
	p->worker_fe_stage = next;
	dev_info(p->dev, "modem-worker fe-step generation=%llu old=%u next=%u word=%08x restore=%u\n",
		 p->runtime->session.lease.live.generation, old, next,
		 s31_fe_states[next], restoring);
	return 0;
}

static int s31_worker_fe_restore(struct s31_prepared_bench *p)
{
	if (!p->worker_fe_stage)
		return 0;
	if (s31_worker_fe_step(p, 3, true) ||
	    s31_worker_fe_step(p, 0, true))
		return -EIO;
	return 0;
}

/*
 * ECO0 ROM frequency resetn clears then sets bit18 of FE+0x1c.
 * The disable routine sets bit31 and delays 2us. Restrict the
 * experiment to a previously idle engine, with TX/RX forced off.
 * Reverse with reset asserted before clearing the disable bit.
 * This is a control-state restoration, not proof of RF shutdown.
 */
static const u32 s31_freq_states[] = {
	0, 0, BIT(18), BIT(31) | BIT(18), BIT(31),
};

static int s31_worker_bias_sample(struct s31_prepared_bench *p, const u32 *expected);

#define S31_PBUS_DEBUG_STATUS	0x40800a50
#define S31_FE_RX_CLOCKS	GENMASK(15, 14)

static u32 s31_worker_fe_rx_word(struct s31_prepared_bench *p)
{
	if (p->rx_pbus.active)
		return p->rx_pbus.status;
	return s31_fe_states[2] | (p->worker_rx_clock_on ? S31_FE_RX_CLOCKS : 0);
}

struct s31_rc_trial;

static bool s31_d75_bb_live(const struct s31_rc_trial *rc);

/* A supplied context belongs to the RC read chain only. */
static bool s31_worker_bb_matches(struct s31_prepared_bench *p,
				  const struct s31_rc_trial *rc)
{
	if (rc)
		return s31_d75_bb_live(rc);
	return !readl(p->sys + 0x18) && !readl(p->sys + 0x18);
}

static int s31_worker_freq_check_rc(struct s31_prepared_bench *p, unsigned int stage,
				    const u32 *ana_expected,
				    const struct s31_rc_trial *rc)
{
	u32 fe[3], ana[S31_ANA_OBS_COUNT];
	u32 status = p->worker_pbus_pending && p->worker_pbus_debug ?
		     S31_PBUS_DEBUG_STATUS : s31_worker_fe_rx_word(p);

	if (stage >= ARRAY_SIZE(s31_freq_states) || p->worker_fe_stage != 2 ||
	    (p->worker_rx_clock_on && (stage != 3 || p->worker_pbus_pending)) ||
	    !p->worker_bb_checked || p->held_fe[0] || p->held_fe[1] ||
	    p->held_fe[2] != s31_fe_states[0] ||
	    s31_runtime_fe_sample(p, fe) ||
	    fe[0] != s31_freq_states[stage] || fe[1] || fe[2] != status ||
	    (ana_expected ?
	     s31_worker_bias_sample(p, ana_expected) :
	     (s31_prepared_ana_sample(p, ana) || memcmp(ana, p->held_ana, sizeof(ana)))) ||
	    !s31_worker_bb_matches(p, rc) ||
	    s31_runtime_verify(p->runtime))
		return -EIO;
	return 0;
}

static int s31_worker_freq_check(struct s31_prepared_bench *p, unsigned int stage,
				 const u32 *ana_expected)
{
	return s31_worker_freq_check_rc(p, stage, ana_expected, NULL);
}

static int s31_worker_freq_step(struct s31_prepared_bench *p, unsigned int next,
				bool restoring)
{
	unsigned int old = p->worker_freq_stage;

	if (old >= ARRAY_SIZE(s31_freq_states) || next >= ARRAY_SIZE(s31_freq_states))
		return -EIO;
	if ((!restoring && (old >= 3 || next != old + 1)) ||
	    (restoring && !((old == 3 && next == 4) ||
			    ((old == 1 || old == 2 || old == 4) && next == 0))))
		return -EINVAL;
	if (s31_worker_freq_check(p, old, NULL))
		return -EIO;
	if (!restoring && s31_runtime_now_ms(p) >= p->runtime->deadline_ms)
		return -ESTALE;

	p->worker_freq_stage = next ?: old;
	writel(s31_freq_states[next], p->b->fe + 0x1c);
	udelay(2);
	if (s31_worker_freq_check(p, next, NULL))
		return -EIO;
	p->worker_freq_stage = next;
	dev_info(p->dev, "modem-worker freq-step generation=%llu old=%u next=%u word=%08x restore=%u\n",
		 p->runtime->session.lease.live.generation, old, next,
		 s31_freq_states[next], restoring);
	return 0;
}

static int s31_worker_freq_restore(struct s31_prepared_bench *p)
{
	if (!p->worker_freq_stage)
		return 0;
	if (p->worker_freq_stage == 3 && s31_worker_freq_step(p, 4, true))
		return -EIO;
	return s31_worker_freq_step(p, 0, true);
}

/* Only the documented 40MHz reset value is admitted. No change
 * to crystal frequency, divider, or unrelated/reserved bits.
 */
static int s31_worker_xtal_check_rc(struct s31_prepared_bench *p,
				    const u32 *ana_expected,
				    const struct s31_rc_trial *rc)
{
	if ((p->xtal & S31_LP_XTAL_MHZ) != 40 ||
	    s31_worker_freq_check_rc(p, 3, ana_expected, rc) ||
	    readl(p->lp + 0x28) != 39 || readl(p->lp + 0x28) != 39 ||
	    s31_runtime_verify(p->runtime))
		return -EIO;
	return 0;
}

static int s31_worker_xtal_check(struct s31_prepared_bench *p,
				 const u32 *ana_expected)
{
	return s31_worker_xtal_check_rc(p, ana_expected, NULL);
}

/* Only the vendor entry's bit2 prefix, with TX/RX still forced off.
 * RF initialization itself is NOT granted by this profile.
 */
static int s31_worker_rf_check_rc(struct s31_prepared_bench *p, u32 expected,
				  const u32 *ana_expected,
				  const struct s31_rc_trial *rc)
{
	if (!p->worker_xtal_checked || s31_worker_xtal_check_rc(p, ana_expected, rc) ||
	    readl(p->b->fe + 0x800) != expected ||
	    readl(p->b->fe + 0x800) != expected ||
	    s31_runtime_verify(p->runtime))
		return -EIO;
	return 0;
}

static int s31_worker_rf_check(struct s31_prepared_bench *p, u32 expected,
			       const u32 *ana_expected)
{
	return s31_worker_rf_check_rc(p, expected, ana_expected, NULL);
}

static int s31_worker_rf_restore(struct s31_prepared_bench *p)
{
	u32 saved = p->worker_rf_saved;

	if (!p->worker_rf_attempted)
		return 0;
	if (s31_worker_rf_check(p, saved | BIT(2), NULL))
		return -EIO;
	writel(saved, p->b->fe + 0x800);
	if (s31_worker_rf_check(p, saved, NULL))
		return -EIO;
	p->worker_rf_attempted = false;
	dev_info(p->dev, "modem-worker rf-prefix generation=%llu word=%08x restore=1\n",
		 p->runtime->session.lease.live.generation, saved);
	return 0;
}

#define S31_FREQ_ANA_HIGH	0x2900e448
#define S31_FREQ_ANA_LOW	0x2100e448
#define S31_FREQ_RESTART_BEFORE	0x00280062
#define S31_FREQ_CLEAR_WRITE	0x01080062
#define S31_FREQ_REASSERT_WRITE	0x01680062
#define S31_FREQ_RESTART_READ	0x00000062

static u32 s31_worker_freq_ana_expected(const struct s31_prepared_bench *p)
{
	if (p->freq_ana_state == S31_FREQ_ANA_PROVISIONAL)
		return p->freq_ana_observed;
	return p->freq_ana_verified;
}

static bool s31_worker_freq_ana_match(struct s31_prepared_bench *p, u32 word,
				      const char *fault)
{
	u32 expected = s31_worker_freq_ana_expected(p);

	if (p->freq_ana_state == S31_FREQ_ANA_FAULT)
		return false;
	if (!fault && word == expected)
		return true;
	if (!fault)
		fault = expected == S31_FREQ_ANA_LOW && word == S31_FREQ_ANA_HIGH ?
			"bit27-reasserted" : "ana18-drift";
	dev_err(p->dev,
		"modem-worker RFPLL ANA phase=%s boundary=%s cmd=%08x fault=%s observed=%08x expected=%08x verified=%08x\n",
		p->freq_ana_phase, p->freq_ana_boundary, p->freq_ana_command, fault,
		word, expected, p->freq_ana_verified);
	p->freq_ana_observed = word;
	p->freq_ana_state = S31_FREQ_ANA_FAULT;
	return false;
}

/* Known FE/PMU/analog windows only. The undocumented BB write
 * target 0x20107c80 remains unclaimed and untouched.
 * No clock opening or BBPLL mode write is admitted here.
 */
static int s31_worker_clock_sample_rc(struct s31_prepared_bench *p, u32 *sample,
				      const u32 *ana_expected,
				      const struct s31_rc_trial *rc)
{
	unsigned int i;
	u32 second[5];
	u32 expected = p->worker_rf_saved | BIT(2);

	if (p->worker_fe_clock_attempted)
		expected |= BIT(1);

	if (!p->worker_rf_attempted ||
	    s31_worker_rf_check_rc(p, expected, ana_expected, rc))
		return -EIO;
	sample[0] = readl(p->b->fe + 0x400);
	sample[1] = readl(p->b->fe + 0x800);
	sample[2] = readl(p->b->pmu + 0x1c);
	sample[3] = readl(p->b->ana + 0x18);
	sample[4] = readl(p->b->pmu + 0x208);
	if (s31_worker_rf_check_rc(p, expected, ana_expected, rc))
		return -EIO;
	second[0] = readl(p->b->fe + 0x400);
	second[1] = readl(p->b->fe + 0x800);
	second[2] = readl(p->b->pmu + 0x1c);
	second[3] = readl(p->b->ana + 0x18);
	second[4] = readl(p->b->pmu + 0x208);
	if (p->freq_ana_phase &&
	    (sample[3] == U32_MAX || sample[3] != second[3])) {
		s31_worker_freq_ana_match(p, second[3], "ana18-unstable");
		return -EIO;
	}
	for (i = 0; i < ARRAY_SIZE(second); i++)
		if (sample[i] == U32_MAX || sample[i] != second[i])
			return -EIO;
	return s31_worker_rf_check_rc(p, expected, ana_expected, rc);
}

static int s31_worker_clock_sample(struct s31_prepared_bench *p, u32 *sample,
				   const u32 *ana_expected)
{
	return s31_worker_clock_sample_rc(p, sample, ana_expected, NULL);
}

/*
 * Isolate the FE clock bit from the undocumented BB and PMU stores.
 * Retention metadata identifies BB+0x80, not its write semantics.
 * Observe only; never write the BB word or the PMU low bits.
 */
static int s31_worker_fe_clock_check_rc(struct s31_prepared_bench *p, u32 *bb,
					const u32 *ana_expected,
					const struct s31_rc_trial *rc)
{
	u32 clock[5], expected[5];

	if (!p->worker_clock_seen || !p->b->bb80 ||
	    s31_worker_clock_sample_rc(p, clock, ana_expected, rc))
		return -EIO;
	memcpy(expected, p->worker_clock_saved, sizeof(expected));
	if (p->worker_fe_clock_attempted)
		expected[1] |= BIT(1);
	if (p->worker_data_attempted)
		expected[0] = 0x1e7;
	/*
	 * ANA_STATUS0[31:24] is RO. Only the observed bit27 transition
	 * is admitted, only within the checked RF_PWC power interval.
	 * The double sample above must still match in every bit.
	 */
	if (p->worker_rf_pwr && p->worker_rf_status_active && ana_expected &&
	    expected[3] == 0x2100e408 &&
	    (clock[3] == 0x2900e408 || p->worker_master_stores == 2))
		expected[3] = p->worker_master_stores == 2 ? 0x2900e448 : 0x2900e408;
	if (p->freq_ana_phase) {
		/* Nominate a full word only in the stable sample after a fresh echo. */
		if ((p->freq_ana_state == S31_FREQ_ANA_POST_CLEAR &&
		     (clock[3] == S31_FREQ_ANA_HIGH || clock[3] == S31_FREQ_ANA_LOW)) ||
		    (p->freq_ana_state == S31_FREQ_ANA_POST_REASSERT &&
		     (clock[3] == p->freq_ana_verified ||
		      (p->freq_ana_verified == S31_FREQ_ANA_LOW &&
		       clock[3] == S31_FREQ_ANA_HIGH)))) {
			p->freq_ana_observed = clock[3];
			p->freq_ana_state = S31_FREQ_ANA_PROVISIONAL;
		}
		if (!s31_worker_freq_ana_match(p, clock[3], NULL))
			return -EIO;
		expected[3] = s31_worker_freq_ana_expected(p);
	}
	if (memcmp(clock, expected, sizeof(clock))) {
		if (ana_expected && !(p->worker_pbus_group && p->worker_pbus_pending))
			dev_err(p->dev, "modem-worker bias clock drift fe400=%08x/%08x fe800=%08x/%08x pmu1c=%08x/%08x ana18=%08x/%08x pmu208=%08x/%08x\n",
				clock[0], expected[0], clock[1], expected[1],
				clock[2], expected[2], clock[3], expected[3],
				clock[4], expected[4]);
		return -EIO;
	}
	if (!(readl(p->sys + 0x14) & BIT(10)))
		return -EIO;
	*bb = readl(p->b->bb80);
	if (*bb != readl(p->b->bb80) ||
	    !(readl(p->sys + 0x14) & BIT(10)) || s31_runtime_verify(p->runtime))
		return -EIO;
	return 0;
}

static int s31_worker_fe_clock_check(struct s31_prepared_bench *p, u32 *bb,
				     const u32 *ana_expected)
{
	return s31_worker_fe_clock_check_rc(p, bb, ana_expected, NULL);
}

static int s31_worker_fe_clock_start(struct s31_prepared_bench *p)
{
	u32 bb;

	if (p->worker_clock_saved[0] != 0x187 ||
	    p->worker_clock_saved[1] != 5 ||
	    p->worker_clock_saved[2] != 0x5dc00000 ||
	    p->worker_clock_saved[3] != 0x2100e408 ||
	    p->worker_clock_saved[4] != p->ana_power_expected ||
	    s31_worker_fe_clock_check(p, &bb, NULL))
		return -EIO;
	if (s31_runtime_now_ms(p) >= p->runtime->deadline_ms)
		return -ESTALE;
	p->worker_bb80 = bb;
	dev_info(p->dev, "modem-worker bb80 generation=%llu word=%08x writes=0\n",
		 p->runtime->session.lease.live.generation, bb);
	/* All-ones can be a real value or an inaccessible bus response. */
	if (bb == U32_MAX)
		return -EOPNOTSUPP;
	p->worker_fe_clock_attempted = true;
	writel(7, p->b->fe + 0x800);
	if (s31_worker_fe_clock_check(p, &bb, NULL) || bb != p->worker_bb80)
		return -EIO;
	dev_info(p->dev, "modem-worker fe-clock generation=%llu word=00000007 restore=0\n",
		 p->runtime->session.lease.live.generation);
	return 0;
}

static int s31_worker_fe_clock_restore(struct s31_prepared_bench *p)
{
	u32 bb;

	if (!p->worker_fe_clock_attempted)
		return 0;
	if (s31_worker_fe_clock_check(p, &bb, NULL) || bb != p->worker_bb80)
		return -EIO;
	writel(5, p->b->fe + 0x800);
	p->worker_fe_clock_attempted = false;
	if (s31_worker_fe_clock_check(p, &bb, NULL) || bb != p->worker_bb80) {
		p->worker_fe_clock_attempted = true;
		return -EIO;
	}
	dev_info(p->dev, "modem-worker fe-clock generation=%llu word=00000005 restore=1\n",
		 p->runtime->session.lease.live.generation);
	return 0;
}

/*
 * ECO0 vendor open/close supplies a fixed BB all-ones/zero pair.
 * This is a characterization trial on a measured zero baseline,
 * not a generic RW register contract. Keep TX/RX forced off.
 * Do not change the undocumented PMU low nibble.
 */
static int s31_worker_clock_pair_start(struct s31_prepared_bench *p)
{
	u32 bb;

	if (!p->worker_fe_clock_attempted || p->worker_bb80 ||
	    s31_worker_fe_clock_check(p, &bb, NULL) || bb)
		return -EIO;
	if (s31_runtime_now_ms(p) >= p->runtime->deadline_ms)
		return -ESTALE;

	p->worker_data_attempted = true;
	writel(0x1e7, p->b->fe + 0x400);
	if (s31_worker_fe_clock_check(p, &bb, NULL) || bb)
		return -EIO;
	dev_info(p->dev, "modem-worker fe-data generation=%llu word=000001e7 restore=0\n",
		 p->runtime->session.lease.live.generation);
	if (s31_runtime_now_ms(p) >= p->runtime->deadline_ms)
		return -ESTALE;

	p->worker_bb80_attempted = true;
	writel(U32_MAX, p->b->bb80);
	if (s31_worker_fe_clock_check(p, &bb, NULL))
		return -EIO;
	/*
	 * ECO0 first trial read back 0x3fffffff after the vendor
	 * all-ones operand. Pin that exact observation, not an
	 * assumed writable mask or semantics for individual bits.
	 */
	dev_info(p->dev, "modem-worker bb-pair generation=%llu readback=%08x restore=0\n",
		 p->runtime->session.lease.live.generation, bb);
	if (bb != 0x3fffffff)
		return -EIO;
	return 0;
}

static int s31_worker_clock_pair_restore(struct s31_prepared_bench *p)
{
	u32 bb;

	if (!p->worker_data_attempted && !p->worker_bb80_attempted)
		return 0;
	if (!p->worker_data_attempted || !p->worker_fe_clock_attempted ||
	    s31_worker_fe_clock_check(p, &bb, NULL) ||
	    bb != (p->worker_bb80_attempted ? 0x3fffffff : 0))
		return -EIO;

	if (p->worker_bb80_attempted) {
		writel(0, p->b->bb80);
		if (s31_worker_fe_clock_check(p, &bb, NULL) || bb)
			return -EIO;
		p->worker_bb80_attempted = false;
		dev_info(p->dev, "modem-worker bb-pair generation=%llu readback=00000000 restore=1\n",
			 p->runtime->session.lease.live.generation);
	}
	writel(0x187, p->b->fe + 0x400);
	p->worker_data_attempted = false;
	if (s31_worker_fe_clock_check(p, &bb, NULL) || bb) {
		p->worker_data_attempted = true;
		return -EIO;
	}
	dev_info(p->dev, "modem-worker fe-data generation=%llu word=00000187 restore=1\n",
		 p->runtime->session.lease.live.generation);
	return 0;
}

#define S31_BIAS_POLL_US		10000
#define S31_BIAS_MARGIN_MS	60
#define S31_ANA_RESULT_DATA	GENMASK(23, 16)
#define S31_RF_PWC		0x184
#define S31_RF_PWC_ON		GENMASK(31, 16)
#define S31_RF_BB_I2C		BIT(28)
#define S31_RF_WINDOW_US	100000
/* Extra scheduling/guard margin for the longer experimental TSENS chain. */
#define S31_TSENS_RF_MARGIN_US	150000
#define S31_TSENS_REG4_MARGIN_MS	120
#define S31_RF_OBSERVE_MS	30
/* Four 10 ms polls, plus full checks measured at roughly 6 ms each. */
#define S31_RF_FINAL_MS		150
/* Two additional 10 ms polls and four full resource checks. */
#define S31_RF_REG4_FINAL_MS	200
/* ADC phase includes up to six full resource checks, not just MMIO. */
#define S31_FE_ADC_DIGITAL		0x448
#define S31_FE_ADC_BASE			0x16100000
#define S31_ADC_DIGITAL_PHASE_MS	100
/* Two full guarded read passes before the first store and after each store. */
#define S31_PWDET_FE_PARTIAL_MS		400
#define S31_RC_MEASURE_MS		1500
#define S31_FILTER_RC_MEASURE_MS	2000
#define S31_SAR2_XTAL_MS	400
/* 339 stores with full resource checks and MMIO readback. */
#define S31_RX_BOOTSTRAP_MS	4000
#define S31_RX_ACTIVE_MS	250
#define S31_RX_ANALOG_MS	1750
#define S31_MAC_RX_MS		2000
#define S31_RX_ANALOG_HOLD_US	100000
#define S31_RX_HOLD_US		20000
#define S31_POST_CAP_MS		2000
#define S31_RFPLL_CHGP_MS		5000
#define S31_RFPLL_FREQ_MS		8000
#define S31_FILTER_PROGRAM_MS		4000
#define S31_TSENS_MEASURE_MS		400
#define S31_TSENS_SAMPLE_COUNT		8
#define S31_TSENS_CLK_EN		BIT(30)
#define S31_TSENS_RST			BIT(31)
#define S31_TSENS_RAW			GENMASK(7, 0)
#define S31_TSENS_READY			BIT(8)
#define S31_TSENS_POWER			BIT(22)
#define S31_TSENS_STATUS		(S31_TSENS_RAW | S31_TSENS_READY)
#define S31_TSENS_SAMPLE_EN		BIT(9)
#define S31_TSENS_WAKE_MASK		BIT(10)
#define S31_TSENS_INT_EN			BIT(12)
#define S31_TSENS_INT_ENA		0x10
#define S31_TSENS_INT_ENA_BIT		BIT(0)
#define S31_TSENS_CLK_CONF		0x18
#define S31_TSENS_REG_CLK_EN		BIT(0)
#define S31_TSENS_WAKEUP_CTRL		0x24
#define S31_TSENS_WAKE_EN		BIT(30)
#define S31_TSENS_OVER_UPPER		BIT(29)
#define S31_TSENS_SAMPLE_RATE		0x28
#define S31_TSENS_DAC_MS			400
#define S31_TSENS_DAC_READ		0x0669
#define S31_TSENS_DAC_CODE		0xf
#define S31_TSENS_DAC_ROUTE		(BIT(13) | BIT(2))
#define S31_TSENS_DAC_SELECTOR		0xf7ff
#define S31_ADC_DIGITAL_MS		(2 * S31_ADC_DIGITAL_PHASE_MS)
/* Two 10 ms commands and full resource checks, then a separate inverse. */
#define S31_POWERED_REG4_FORWARD_MS	80
#define S31_POWERED_REG4_INVERSE_MS	40
#define S31_POWERED_REG4_MS	(S31_POWERED_REG4_FORWARD_MS + S31_POWERED_REG4_INVERSE_MS)
#define S31_PBUS_TRIAL_MS	200
#define S31_PBUS_GROUP_MS	400
#define S31_SW_TIMING_MS	200
#define S31_RF_SDM_READ		0x0063
#define S31_RF_SDM_READY	0x005b0063
#define S31_RF_SDM_CONF		0xffed

static unsigned int s31_worker_rf_final_ms(const struct s31_prepared_bench *p)
{
	return p->worker_bbpll_reg4 ? S31_RF_REG4_FINAL_MS : S31_RF_FINAL_MS;
}

static bool s31_worker_bias_time_check(struct s31_prepared_bench *p, u64 margin,
				       bool report)
{
	u64 now = s31_runtime_now_ms(p);

	if (now >= p->runtime->deadline_ms ||
	    p->runtime->deadline_ms - now <= margin) {
		if (report)
			dev_err(p->dev, "modem-worker bias deadline now=%llu deadline=%llu margin=%llu\n",
				now, p->runtime->deadline_ms, margin);
		return false;
	}
	return true;
}

static bool s31_worker_bias_time(struct s31_prepared_bench *p, u64 margin)
{
	return s31_worker_bias_time_check(p, margin, true);
}

static int s31_worker_bias_sample(struct s31_prepared_bench *p, const u32 *expected)
{
	u32 sample[S31_ANA_OBS_COUNT];
	unsigned int i;

	if (!(readl(p->sys + 0x14) & BIT(10)) ||
	    s31_prepared_ana_sample(p, sample) ||
	    !(readl(p->sys + 0x14) & BIT(10))) {
		if (!(p->worker_pbus_group && p->worker_pbus_pending))
			dev_err(p->dev, "modem-worker bias analog sample refused\n");
		return -EIO;
	}

	/* The RF-off BBPLL path permits this RO selector status bit. */
	if (expected[S31_ANA_OBS_CFG] != 0x2d &&
	    expected[S31_ANA_OBS_CFG] != S31_RF_SDM_CONF &&
	    !(p->worker_powered_reg4_pending && p->worker_rf_status_active))
		sample[S31_ANA_OBS_TIMING1] &= ~BIT(24);
	for (i = 0; i < ARRAY_SIZE(sample); i++) {
		if (sample[i] != expected[i]) {
			if (!(p->worker_pbus_group && p->worker_pbus_pending) &&
			    !((p->worker_powered_reg4_pending ||
			       (p->worker_bbpll_reg4 && p->bbpll_route_attempted)) &&
			      i == S31_ANA_OBS_CTRL0))
				dev_err(p->dev, "modem-worker bias analog index=%u got=%08x expected=%08x\n",
					i, sample[i], expected[i]);
			return -EIO;
		}
	}
	return 0;
}

static int s31_worker_bias_check_rc(struct s31_prepared_bench *p,
				    const u32 *expected, bool full_check,
				    const struct s31_rc_trial *rc)
{
	u32 bb;

	if (!full_check)
		return s31_worker_bias_sample(p, expected);

	/* The full path checks the live selector and latch against this step. */
	if (s31_worker_fe_clock_check_rc(p, &bb, expected, rc)) {
		if (!(p->worker_pbus_group && p->worker_pbus_pending))
			dev_err(p->dev, "modem-worker bias full resource check refused\n");
		return -EIO;
	}
	if (bb != 0x3fffffff) {
		if (!(p->worker_pbus_group && p->worker_pbus_pending))
			dev_err(p->dev, "modem-worker bias BB80 drift=%08x\n", bb);
		return -EIO;
	}
	return 0;
}

static int s31_worker_bias_check(struct s31_prepared_bench *p,
				 const u32 *expected, bool full_check)
{
	return s31_worker_bias_check_rc(p, expected, full_check, NULL);
}

static const char *s31_worker_rf_pwr_fault(struct s31_prepared_bench *p,
					   const u32 *clocks, u32 power)
{
	static const char * const clock_faults[] = {
		"pmu-clock0", "pmu-clock1", "pmu-clock2", "pmu-clock3",
	};
	void __iomem *pmu = p->b->pmu;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(clock_faults); i++)
		if (readl(pmu + S31_PMU_CLK_STATE0 + i * sizeof(u32)) != clocks[i])
			return clock_faults[i];

	if (readl(pmu + 0x1c) != 0x5dc00000)
		return "pmu-hp-power";
	if (readl(pmu + 0x208) != 0xc0000000)
		return "pmu-peri-power";
	if (readl(pmu + S31_RF_PWC) != power)
		return "rf-power";
	return NULL;
}

static bool s31_worker_rf_pwr_match(struct s31_prepared_bench *p,
				    const u32 *clocks, u32 power)
{
	return !s31_worker_rf_pwr_fault(p, clocks, power);
}

struct s31_rf_read_diag {
	const char *stage;
	const char *fault;
	u32 before;
	u32 actual;
	bool sampled;
	bool fresh;
	u32 freq_write;
	bool (*live)(struct s31_prepared_bench *p, const void *context);
	const void *context;
	u64 reserve;
	s64 pre_us;
	s64 poll_us;
	s64 post_us;
};

static const char *s31_worker_rf_read_check_rc(struct s31_prepared_bench *p,
					       const u32 *expected,
					       const u32 *clocks, u32 power,
					       bool poll, bool report,
					       const struct s31_rc_trial *rc)
{
	const char *fault;

	if (poll) {
		if (s31_runtime_verify(p->runtime))
			return "live-lease";
	} else if (s31_worker_bias_check_rc(p, expected, true, rc)) {
		return "bias-resources";
	}
	fault = s31_worker_rf_pwr_fault(p, clocks, power);
	if (fault)
		return fault;
	if (!s31_worker_bias_time_check(p, 0, report))
		return "session-deadline";
	return NULL;
}

static const char *s31_worker_rf_read_check(struct s31_prepared_bench *p,
					    const u32 *expected,
					    const u32 *clocks, u32 power,
					    bool poll, bool report)
{
	return s31_worker_rf_read_check_rc(p, expected, clocks, power, poll, report, NULL);
}

static int s31_worker_rf_pwr_read(struct s31_prepared_bench *p, u32 *expected,
				  const u32 *clocks, u32 power, u32 command,
				  unsigned int master, ktime_t deadline,
				  struct s31_rf_read_diag *diag)
{
	void __iomem *ctrl = p->b->ana + master * 4;
	unsigned int latch = master ? S31_ANA_OBS_CTRL1 : S31_ANA_OBS_CTRL0;
	unsigned int sibling = master ? S31_ANA_OBS_CTRL0 : S31_ANA_OBS_CTRL1;
	ktime_t start = 0, now, busy_deadline = deadline;
	const char *fault;
	u32 status = 0;
	u32 echo_mask = ~S31_ANA_RESULT_DATA;
	bool sampled = false;
	bool fresh = diag && diag->fresh;

	if (fresh && (command & S31_ANA_WR))
		echo_mask = U32_MAX;

	if (diag) {
		start = ktime_get();
		diag->before = expected[latch];
		diag->stage = "precheck";
	}
	fault = s31_worker_rf_read_check(p, expected, clocks, power, false, !diag);
	if (!fault) {
		now = ktime_get();
		if (diag && diag->live && !diag->live(p, diag->context))
			fault = "pre-command-context";
		else if (fresh && !s31_worker_bias_time_check(p, diag->reserve, false))
			fault = "lease-reserve";
		else if (ktime_compare(fresh ? ktime_get() : now, deadline) >= 0)
			fault = diag ? "final-deadline" : "read-deadline";
	} else if (diag) {
		now = ktime_get();
	}
	if (diag)
		diag->pre_us = ktime_us_delta(now, start);
	if (fault)
		goto fail;

	/* Diagnostic reads also have a separate command budget. */
	if (diag) {
		diag->stage = "busy-poll";
		start = ktime_get();
		busy_deadline = ktime_add_us(start, S31_BIAS_POLL_US);
	}
	if (diag && diag->freq_write) {
		bool clear = diag->freq_write == S31_FREQ_CLEAR_WRITE;

		if (master != 1 || command != diag->freq_write ||
		    (!clear && command != S31_FREQ_REASSERT_WRITE) ||
		    p->freq_ana_state != (clear ? S31_FREQ_ANA_STRICT : S31_FREQ_ANA_VERIFIED) ||
		    (p->freq_ana_verified != S31_FREQ_ANA_HIGH &&
		     (clear || p->freq_ana_verified != S31_FREQ_ANA_LOW)) ||
		    diag->before != S31_FREQ_RESTART_BEFORE ||
		    expected[S31_ANA_OBS_CFG] != 0xffdf ||
		    expected[S31_ANA_OBS_ROUTE] != 0x2004 ||
		    readl(ctrl) != S31_FREQ_RESTART_BEFORE ||
		    readl(p->b->ana) != expected[sibling] ||
		    readl(p->b->ana + S31_ANA_CONF1) != 0xffdf ||
		    readl(p->b->ana + S31_ANA_CONF2) != 0x2004 ||
		    !s31_worker_freq_ana_match(p, readl(p->b->ana + 0x18), NULL) ||
		    !diag->live(p, diag->context) ||
		    !s31_worker_bias_time_check(p, diag->reserve, false) ||
		    !ktime_before(ktime_get(), busy_deadline) ||
		    !ktime_before(ktime_get(), deadline)) {
			fault = "ana18-arm-context";
			goto fail;
		}
		p->freq_ana_state = S31_FREQ_ANA_ARMED;
	}
	if (p->freq_ana_phase)
		p->freq_ana_boundary = "busy-poll";
	writel(command, ctrl);
	for (;;) {
		fault = s31_worker_rf_read_check(p, expected, clocks, power, true, !diag);
		if (fault)
			break;
		if (p->freq_ana_phase && p->freq_ana_state != S31_FREQ_ANA_ARMED &&
		    !s31_worker_freq_ana_match(p, readl(p->b->ana + 0x18), NULL)) {
			fault = "ana18-command-context";
			break;
		}
		if (fresh &&
		    (readl(p->b->ana + S31_ANA_CONF1) != expected[S31_ANA_OBS_CFG] ||
		     readl(p->b->ana + S31_ANA_CONF2) != expected[S31_ANA_OBS_ROUTE] ||
		     readl(p->b->ana + (master ? 0 : 4)) != expected[sibling] ||
		     (diag->live && !diag->live(p, diag->context)) ||
		     !s31_worker_bias_time_check(p, diag->reserve, false))) {
			fault = "command-context";
			break;
		}
		now = ktime_get();
		if (ktime_compare(now, deadline) >= 0) {
			fault = diag ? "final-deadline" : "read-deadline";
			break;
		}
		if (diag && ktime_compare(now, busy_deadline) >= 0) {
			fault = "busy-deadline";
			break;
		}
		status = readl(ctrl);
		sampled = true;
		if (diag) {
			now = ktime_get();
			if (ktime_compare(now, deadline) >= 0) {
				fault = "final-deadline";
				break;
			}
			if (ktime_compare(now, busy_deadline) >= 0) {
				fault = "busy-deadline";
				break;
			}
		}
		if (!(status & S31_ANA_BUSY))
			break;
		udelay(1);
	}
	if (diag) {
		now = ktime_get();
		diag->sampled = sampled;
		diag->actual = status;
		diag->poll_us = ktime_us_delta(now, start);
		start = now;
	}
	if (fault)
		goto fail;

	if (diag)
		diag->stage = "postcheck";
	if ((status & echo_mask) != command) {
		fault = "command-echo";
	} else if (fresh && status == diag->before) {
		fault = "stale-latch";
	} else {
		expected[latch] = status;
		if (p->freq_ana_phase)
			p->freq_ana_boundary = "postcheck";
		if (diag && diag->freq_write)
			p->freq_ana_state = diag->freq_write == S31_FREQ_CLEAR_WRITE ?
				S31_FREQ_ANA_POST_CLEAR : S31_FREQ_ANA_POST_REASSERT;
		fault = s31_worker_rf_read_check(p, expected, clocks, power, false, !diag);
		if (!fault && diag && diag->freq_write &&
		    p->freq_ana_state != S31_FREQ_ANA_PROVISIONAL)
			fault = "ana18-observation";
		if (!fault && ktime_compare(ktime_get(), deadline) >= 0)
			fault = diag ? "final-deadline" : "read-deadline";
	}
	if (diag)
		diag->post_us = ktime_us_delta(ktime_get(), start);
	if (!fault)
		return 0;

fail:
	if (diag)
		diag->fault = fault;
	return -EIO;
}

/*
 * The base FE resource ends at PBUS status (0x890). The opt-in
 * readback profile extends it through the last readback word (0x8a4).
 * Readback fields do not establish independent override ownership.
 */
static int s31_worker_rf_observe(struct s31_prepared_bench *p, const u32 *expected,
				 const u32 *clocks, ktime_t deadline)
{
	static const u32 fe_offsets[] = { 0x884, 0x890, 0x448 };
	static const u32 ana_offsets[] = { 0x24, 0x28, 0x2c, 0x18 };
	static const u32 pbus_offsets[] = {
		0x854, 0x858, 0x85c, 0x860, 0x864, 0x868, 0x88c,
		0x894, 0x898, 0x89c, 0x8a0, 0x8a4,
	};
	ktime_t start = ktime_get();
	ktime_t phase = ktime_add_us(start, S31_RF_OBSERVE_MS * 1000);
	u32 fe[ARRAY_SIZE(fe_offsets)], ana[ARRAY_SIZE(ana_offsets)];
	u32 pbus[ARRAY_SIZE(pbus_offsets)];
	const char *fault;
	unsigned int i;
	bool stable = true;

	fault = s31_worker_rf_read_check(p, expected, clocks, S31_RF_PWC_ON, false, false);
	if (fault)
		goto unsafe;
	if (ktime_compare(ktime_get(), deadline) >= 0)
		goto expired;
	if (ktime_compare(ktime_get(), phase) >= 0)
		goto phase_expired;

	for (i = 0; i < ARRAY_SIZE(fe); i++)
		fe[i] = readl(p->b->fe + fe_offsets[i]);
	for (i = 0; i < ARRAY_SIZE(ana); i++)
		ana[i] = readl(p->b->ana + ana_offsets[i]);
	if (p->worker_pbus_read)
		for (i = 0; i < ARRAY_SIZE(pbus); i++)
			pbus[i] = readl(p->b->fe + pbus_offsets[i]);
	for (i = 0; i < ARRAY_SIZE(fe); i++)
		if (fe[i] != readl(p->b->fe + fe_offsets[i]) || fe[i] == U32_MAX)
			stable = false;
	for (i = 0; i < ARRAY_SIZE(ana); i++)
		if (ana[i] != readl(p->b->ana + ana_offsets[i]) || ana[i] == U32_MAX)
			stable = false;
	if (p->worker_pbus_read)
		for (i = 0; i < ARRAY_SIZE(pbus); i++)
			if (pbus[i] != readl(p->b->fe + pbus_offsets[i]) ||
			    pbus[i] == U32_MAX)
				stable = false;

	fault = s31_worker_rf_read_check(p, expected, clocks, S31_RF_PWC_ON, false, false);
	if (fault)
		goto unsafe;
	if (ktime_compare(ktime_get(), deadline) >= 0)
		goto expired;
	if (ktime_compare(ktime_get(), phase) >= 0)
		goto phase_expired;

	/* Bit 1 is the command trigger. Status bit 31 marks BUSY. */
	if (!stable)
		fault = "unavailable-or-unstable";
	else if ((fe[0] & BIT(1)) || (fe[1] & BIT(31)))
		fault = "pbus-not-idle";
	else
		fault = NULL;
	dev_info(p->dev, "modem-worker rf-observe generation=%llu result=%s pbus=%08x/%08x adc=%08x timing=%08x/%08x/%08x master=%08x elapsed_us=%lld\n",
		 p->runtime->session.lease.live.generation, fault ?: "idle",
		 fe[0], fe[1], fe[2], ana[0], ana[1], ana[2], ana[3],
		 ktime_us_delta(ktime_get(), start));
	if (p->worker_pbus_read && !fault)
		dev_info(p->dev, "modem-worker pbus-read generation=%llu mode=%08x config=%08x/%08x/%08x/%08x/%08x/%08x fields=%08x/%08x/%08x/%08x/%08x\n",
			 p->runtime->session.lease.live.generation, pbus[6],
			 pbus[0], pbus[1], pbus[2], pbus[3], pbus[4], pbus[5],
			 pbus[7], pbus[8], pbus[9], pbus[10], pbus[11]);
	return fault ? -ENODATA : 0;

phase_expired:
	dev_info(p->dev, "modem-worker rf-observe result=phase-deadline\n");
	return -ENODATA;
expired:
	fault = "rf-window-deadline";
unsafe:
	dev_err(p->dev, "modem-worker rf-observe failed=%s\n", fault);
	return -EIO;
}

static unsigned int s31_worker_rx_active_ms(const struct s31_prepared_bench *p)
{
	if (p->worker_rx_analog)
		return S31_RX_ANALOG_MS;
	return p->worker_rx_active ? S31_RX_ACTIVE_MS : 0;
}

static unsigned int s31_worker_mac_clock_ms(const struct s31_prepared_bench *p)
{
	return (p->worker_mac_clock ? S31_MAC_CLOCK_MS : 0) +
	       (p->worker_mac_on_rx_analog ? S31_MAC_ON_RX_ANALOG_MS : 0) +
	       (p->worker_mac_on_rx_reload ? S31_MAC_ON_RX_RELOAD_MS : 0) +
	       (p->worker_mac_on_rx_enable ? S31_MAC_ON_RX_ENABLE_MS : 0) +
	       (p->worker_mac_on_tx_isolation ? S31_MAC_ON_TX_ISOLATION_MS : 0) +
	       (p->worker_mac_on_rx_window ? S31_MAC_ON_RX_WINDOW_MS : 0);
}

static unsigned int s31_worker_mac_clock_dwell_ms(const struct s31_prepared_bench *p)
{
	if (p->worker_mac_on_rx_window)
		return S31_RUNTIME_MAC_ON_RX_WINDOW_DWELL_MS;
	if (p->worker_mac_on_tx_isolation)
		return S31_RUNTIME_MAC_ON_TX_ISOLATION_DWELL_MS;
	if (p->worker_mac_on_rx_enable)
		return S31_RUNTIME_MAC_ON_RX_ENABLE_DWELL_MS;
	if (p->worker_mac_on_rx_reload)
		return S31_RUNTIME_MAC_ON_RX_RELOAD_DWELL_MS;
	return p->worker_mac_on_rx_analog ? S31_RUNTIME_MAC_ON_RX_ANALOG_DWELL_MS :
					  S31_RUNTIME_MAC_CLOCK_DWELL_MS;
}

static unsigned int s31_worker_mac_rx_ms(const struct s31_prepared_bench *p)
{
	return (p->worker_mac_rx ? S31_MAC_RX_MS : 0) +
	       (p->worker_mac_policy ? S31_MAC_POLICY_MS : 0) +
	       (p->worker_mac_tx ? S31_MAC_TX_MS : 0) +
	       (p->worker_mac_response ? S31_MAC_RESPONSE_MS : 0) +
	       s31_worker_mac_clock_ms(p);
}

static unsigned int s31_worker_sar2_xtal_ms(const struct s31_prepared_bench *p)
{
	return (p->worker_sar2_xtal ? S31_SAR2_XTAL_MS : 0) +
	       (p->worker_rx_bootstrap ? S31_RX_BOOTSTRAP_MS : 0) +
	       s31_worker_rx_active_ms(p) + s31_worker_mac_rx_ms(p);
}

static unsigned int s31_worker_post_cap_ms(const struct s31_prepared_bench *p)
{
	return (p->worker_post_cap ? S31_POST_CAP_MS : 0) + s31_worker_sar2_xtal_ms(p);
}

static unsigned int s31_worker_rfpll_freq_ms(const struct s31_prepared_bench *p)
{
	return (p->worker_rfpll_freq ? S31_RFPLL_FREQ_MS : 0) + s31_worker_post_cap_ms(p);
}

static unsigned int s31_worker_rc_chain_ms(const struct s31_prepared_bench *p)
{
	if (p->worker_filter)
		return S31_FILTER_RC_MEASURE_MS + S31_FILTER_PROGRAM_MS +
		       (p->worker_rfpll ? S31_RFPLL_CHGP_MS : 0) +
		       s31_worker_rfpll_freq_ms(p);
	return p->worker_rc ? S31_RC_MEASURE_MS : 0;
}

static unsigned int s31_worker_tsens_measure_ms(const struct s31_prepared_bench *p)
{
	return (p->b->tsens ? S31_TSENS_MEASURE_MS : 0) +
	       s31_worker_rc_chain_ms(p);
}

static unsigned int s31_worker_adc_window_ms(const struct s31_prepared_bench *p)
{
	return S31_ADC_DIGITAL_MS +
	       (p->worker_pwdet_fe_partial ? S31_PWDET_FE_PARTIAL_MS : 0) +
	       (p->worker_tsens_dac ? S31_TSENS_DAC_MS : 0) +
	       s31_worker_tsens_measure_ms(p);
}

static unsigned int s31_worker_rf_window_ms(const struct s31_prepared_bench *p)
{
	return (S31_RF_WINDOW_US + (p->b->tsens ? S31_TSENS_RF_MARGIN_US : 0)) / 1000 +
	       (p->worker_rf_observe ? S31_RF_OBSERVE_MS : 0) +
	       (p->worker_powered_reg4 ? S31_POWERED_REG4_MS +
		(p->b->tsens ? S31_TSENS_REG4_MARGIN_MS : 0) : 0) +
	       (p->worker_adc_digital ? s31_worker_adc_window_ms(p) : 0);
}

/*
 * ECO0 ROM order for the fixed selector 2, bank 1 inverse. All six
 * configuration words and the four other readback words stay constant.
 */
static const struct s31_pbus_state {
	u32 latch;
	u32 mode;
	u32 status;
	u32 target[2];
	u32 mask[2];
} s31_pbus_states[] = {
	{ 0x5ffa0000, 0x3ff87fff, 0x00800a50, {}, {} },
	{ 0x5ffa0001, 0x3bf87fff, S31_PBUS_DEBUG_STATUS, {}, {} },
	{ 0x5ffac009, 0x3bf87fff, S31_PBUS_DEBUG_STATUS, { 0x100 }, { 0x1ff } },
	{ 0x5ffa8009, 0x3bf87fff, S31_PBUS_DEBUG_STATUS, {}, { 0x1ff } },
	{ 0x5ffa8008, 0x3ff87fff, 0x00800a50, {}, {} },
	{ 0x5ffa0000, 0x3ff87fff, 0x00800a50, {}, {} },
};

/* Vendor clear order for the four independent fields, then its inverse. */
static const struct s31_pbus_state s31_pbus_group_states[] = {
	{ 0x5ffa0000, 0x3ff87fff, 0x00800a50, {}, {} },
	{ 0x5ffa0001, 0x3bf87fff, S31_PBUS_DEBUG_STATUS, {}, {} },
	{ 0x5ffac009, 0x3bf87fff, S31_PBUS_DEBUG_STATUS,
	  { 0x100, 0 }, { 0x000001ff, 0 } },
	{ 0x5ffac00d, 0x3bf87fff, S31_PBUS_DEBUG_STATUS,
	  { 0x100, 0x00020000 }, { 0, 0x0003fe00 } },
	{ 0x5ffb4009, 0x3bf87fff, S31_PBUS_DEBUG_STATUS,
	  { 0x100, 0x04020000 }, { 0, 0x07fc0000 } },
	{ 0x5ffb400d, 0x3bf87fff, S31_PBUS_DEBUG_STATUS,
	  { 0x100, 0x04020100 }, { 0, 0x000001ff } },
	{ 0x5ffb000d, 0x3bf87fff, S31_PBUS_DEBUG_STATUS,
	  { 0x100, 0x04020000 }, { 0, 0x000001ff } },
	{ 0x5ffb0009, 0x3bf87fff, S31_PBUS_DEBUG_STATUS,
	  { 0x100, 0x00020000 }, { 0, 0x07fc0000 } },
	{ 0x5ffa800d, 0x3bf87fff, S31_PBUS_DEBUG_STATUS,
	  { 0x100, 0 }, { 0, 0x0003fe00 } },
	{ 0x5ffa8009, 0x3bf87fff, S31_PBUS_DEBUG_STATUS,
	  {}, { 0x000001ff, 0 } },
	{ 0x5ffa8008, 0x3ff87fff, 0x00800a50, {}, {} },
	{ 0x5ffa0000, 0x3ff87fff, 0x00800a50, {}, {} },
};

static bool s31_worker_pbus_sample(struct s31_prepared_bench *p,
				   const struct s31_pbus_state *state,
				   u32 alternate_status,
				   const struct s31_pbus_state *trigger,
				   u32 fe894)
{
	static const u32 offsets[] = {
		0x854, 0x858, 0x85c, 0x860, 0x864, 0x868,
		0x884, 0x88c, 0x890, 0x894, 0x898, 0x89c, 0x8a0, 0x8a4,
	};
	const struct s31_rx_pbus_journal *j = &p->rx_pbus;
	const u32 words[] = {
		0x06050400, 0x110f0e07, 0x16151412,
		0x1d1c1b17, 0x2826251e, 0x2d2c2b29,
		j->active ? j->latch : state->latch, j->active ? j->mode : state->mode,
		j->active || p->worker_rx_clock_on ? s31_worker_fe_rx_word(p) : state->status,
		j->active ? j->words[0] : fe894,
		j->active ? j->words[1] : state->target[0],
		j->active ? j->words[2] : state->target[1],
		j->active ? j->words[3] : 0,
		j->active ? j->words[4] : 0,
	};
	unsigned int pass, i;

	if ((j->active || p->worker_rx_clock_on) &&
	    (state != &s31_pbus_group_states[0] || trigger))
		return false;

	for (pass = 0; pass < 2; pass++) {
		for (i = 0; i < ARRAY_SIZE(offsets); i++) {
			u32 mask = 0, value;

			if (trigger && (offsets[i] == 0x898 || offsets[i] == 0x89c)) {
				/* Preserve the qualified single-target sampling sequence. */
				if (!p->worker_pbus_group && offsets[i] == 0x898)
					continue;
				mask = trigger->mask[(offsets[i] - 0x898) / 4];
			}
			value = readl(p->b->fe + offsets[i]);
			if (((value ^ words[i]) & ~mask) &&
			    !(offsets[i] == 0x890 && !j->active && !p->worker_rx_clock_on &&
			      value == alternate_status))
				return false;
		}
	}
	return true;
}

static bool s31_worker_pbus_context_rc(struct s31_prepared_bench *p,
				       const u32 *clocks,
				       const struct s31_rc_trial *rc)
{
	return !s31_runtime_verify(p->runtime) &&
	       s31_worker_rf_pwr_match(p, clocks, S31_RF_PWC_ON) &&
	       s31_worker_bb_matches(p, rc) &&
	       s31_worker_bias_time_check(p, 0, false);
}

static bool s31_worker_pbus_context(struct s31_prepared_bench *p,
				    const u32 *clocks)
{
	return s31_worker_pbus_context_rc(p, clocks, NULL);
}

static bool s31_worker_pbus_live(struct s31_prepared_bench *p,
				 const u32 *clocks, ktime_t deadline)
{
	return s31_worker_pbus_context(p, clocks) &&
	       ktime_compare(ktime_get(), deadline) < 0;
}

static int s31_worker_pbus_trial(struct s31_prepared_bench *p,
				 const u32 *expected, const u32 *clocks,
				 ktime_t rf_deadline, u64 inverse_margin,
				 bool group_admitted)
{
	bool group = p->worker_pbus_group;
	const struct s31_pbus_state *states = group ? s31_pbus_group_states : s31_pbus_states;
	unsigned int count = group ? ARRAY_SIZE(s31_pbus_group_states) :
				     ARRAY_SIZE(s31_pbus_states);
	unsigned int trial_ms = group ? S31_PBUS_GROUP_MS : S31_PBUS_TRIAL_MS;
	void __iomem *fe = p->b->fe;
	ktime_t deadline = ktime_add_us(ktime_get(), trial_ms * 1000);
	u64 margin = trial_ms + s31_worker_rf_window_ms(p) +
		     (group ? inverse_margin : s31_worker_rf_final_ms(p)) +
		     (p->worker_sw_timing ? S31_SW_TIMING_MS : 0);
	unsigned int stage = 0;
	u32 peak[2] = {};
	bool match;

	if (p->worker_pbus_pending ||
	    s31_worker_rf_read_check(p, expected, clocks, S31_RF_PWC_ON, false, false))
		goto fail;
	match = s31_worker_pbus_sample(p, &states[0], states[0].status, NULL, 0);
	if (s31_worker_rf_read_check(p, expected, clocks, S31_RF_PWC_ON, false, false))
		goto fail;
	if (!match || (group && !group_admitted) ||
	    !s31_worker_bias_time_check(p, margin, false)) {
		if (group)
			dev_info(p->dev, "modem-worker PBUS group preflight match=%u admitted=%u now=%llu deadline=%llu margin=%llu rf_us=%lld\n",
				 match, group_admitted, s31_runtime_now_ms(p),
				 p->runtime->deadline_ms, margin,
				 ktime_us_delta(rf_deadline, ktime_get()));
		return -ENODATA;
	}

	for (stage = 1; stage < count; stage++) {
		const struct s31_pbus_state *old = &states[stage - 1];
		const struct s31_pbus_state *next = &states[stage];
		u32 offset = 0x884, word = next->latch;
		bool triggered = next->mask[0] || next->mask[1];

		if (group && !s31_worker_pbus_sample(p, old, old->status, NULL, 0))
			goto fail;

		if (!s31_worker_pbus_context(p, clocks))
			goto fail;
		if (ktime_compare(ktime_get(), deadline) >= 0) {
			if (!p->worker_pbus_pending)
				return -ENODATA;
			goto fail;
		}
		if (group && stage == 1 &&
		    (ktime_compare(ktime_get(), rf_deadline) >= 0 ||
		     !s31_worker_bias_time_check(p, margin, false))) {
			dev_info(p->dev, "modem-worker PBUS group prestore now=%llu deadline=%llu margin=%llu rf_us=%lld\n",
				 s31_runtime_now_ms(p), p->runtime->deadline_ms,
				 margin, ktime_us_delta(rf_deadline, ktime_get()));
			return -ENODATA;
		}
		p->worker_pbus_pending = true;
		if (stage < count - 1) {
			struct s31_pbus_state between = *old;
			u32 first_word = next->latch;
			u32 first_offset = 0x884;
			ktime_t pair_deadline;

			if (triggered) {
				first_word |= BIT(1);
			} else if (stage == 1) {
				first_offset = 0x88c;
				first_word = next->mode;
			} else {
				p->worker_pbus_debug = false;
			}
			writel(first_word, fe + first_offset);
			pair_deadline = ktime_add_us(ktime_get(), S31_BIAS_POLL_US);
			if (triggered) {
				u32 status;

				do {
					if (!s31_worker_pbus_live(p, clocks, deadline) ||
					    readl(fe + 0x884) != first_word ||
					    readl(fe + 0x88c) != old->mode ||
					    ktime_compare(ktime_get(), pair_deadline) >= 0 ||
					    ktime_compare(ktime_get(), deadline) >= 0)
						goto fail;
					status = readl(fe + 0x890);
					if ((status & ~BIT(31)) != old->status)
						goto fail;
					if (status & BIT(31))
						udelay(1);
				} while (status & BIT(31));

				between.latch = first_word;
			} else if (stage == 1) {
				between.mode = next->mode;
			} else {
				between.latch = next->latch;
				offset = 0x88c;
				word = next->mode;
			}
			if (!s31_worker_pbus_live(p, clocks, deadline) ||
			    !s31_worker_pbus_sample(p, &between, next->status,
						    triggered ? next : NULL, 0) ||
			    !s31_worker_pbus_live(p, clocks, deadline) ||
			    ktime_compare(ktime_get(), pair_deadline) >= 0)
				goto fail;
		}
		writel(word, fe + offset);
		if (!s31_worker_pbus_live(p, clocks, deadline) ||
		    !s31_worker_pbus_sample(p, next, next->status, NULL, 0))
			goto fail;
		p->worker_pbus_debug = next->status == S31_PBUS_DEBUG_STATUS;
		if (s31_worker_rf_read_check(p, expected, clocks, S31_RF_PWC_ON, false, false) ||
		    !s31_worker_pbus_live(p, clocks, deadline) ||
		    !s31_worker_pbus_sample(p, next, next->status, NULL, 0))
			goto fail;
		if (group && stage == 5) {
			peak[0] = next->target[0];
			peak[1] = next->target[1];
		}
	}
	if (!s31_worker_pbus_live(p, clocks, deadline))
		goto fail;
	p->worker_pbus_pending = false;
	if (group)
		dev_info(p->dev, "modem-worker PBUS group verified generation=%llu peak=%08x/%08x restored=1\n",
			 p->runtime->session.lease.live.generation, peak[0], peak[1]);
	else
		dev_info(p->dev, "modem-worker PBUS inverse verified\n");
	return 0;

fail:
	dev_err(p->dev, "modem-worker PBUS inverse stage=%u refused\n", stage);
	return -EIO;
}

/* Only the software SDA guard and SCL duration words are writable here. */
static int s31_worker_sw_timing_trial(struct s31_prepared_bench *p, const u32 *baseline,
				      const u32 *clocks, u64 margin)
{
	static const struct {
		unsigned int master;
		u32 word;
	} steps[] = {
		{ 0, 0x82 }, { 0, 0x84 }, { 1, 0x82 }, { 1, 0x84 },
		{ 0, 0x44 }, { 0, 0x42 }, { 1, 0x44 }, { 1, 0x42 },
	};
	const struct s31_pbus_state *restored = &s31_pbus_group_states[0];
	ktime_t deadline = ktime_add_us(ktime_get(), S31_SW_TIMING_MS * 1000);
	u32 expected[S31_ANA_OBS_COUNT];
	unsigned int i = 0;

	if (!p->worker_pbus_group || p->worker_pbus_pending ||
	    p->worker_sw_timing_pending ||
	    baseline[S31_ANA_OBS_ARB] != 0x42 ||
	    baseline[S31_ANA_OBS_SW0] != 0x42 || baseline[S31_ANA_OBS_SW1] != 0x42)
		goto fail;
	memcpy(expected, baseline, sizeof(expected));

	/* Each double snapshot closes the preceding store and admits the next. */
	for (;;) {
		if (s31_worker_rf_read_check(p, expected, clocks, S31_RF_PWC_ON, false, false) ||
		    !s31_worker_pbus_sample(p, restored, restored->status, NULL, 0) ||
		    !s31_worker_pbus_context(p, clocks))
			goto fail;
		if (ktime_compare(ktime_get(), deadline) >= 0 ||
		    !s31_worker_bias_time_check(p, margin + (i ? 0 : S31_SW_TIMING_MS), false)) {
			if (!i)
				return -ENODATA;
			goto fail;
		}
		if (i == ARRAY_SIZE(steps))
			break;

		p->worker_sw_timing_pending = true;
		expected[S31_ANA_OBS_SW0 + steps[i].master] = steps[i].word;
		writel(steps[i].word, p->b->ana + 0x24 + steps[i].master * sizeof(u32));
		i++;
	}

	p->worker_sw_timing_pending = false;
	dev_info(p->dev, "modem-worker REGI2C SW timing verified generation=%llu stores=8 restored=1 hw=00000042\n",
		 p->runtime->session.lease.live.generation);
	return 0;

fail:
	dev_err(p->dev, "modem-worker REGI2C SW timing boundary=%u refused\n", i);
	return -EIO;
}

static bool s31_worker_powered_ana_check(struct s31_prepared_bench *p, u32 master)
{
	u32 word = readl(p->b->ana + 0x18);

	if (p->freq_ana_phase)
		return s31_worker_freq_ana_match(p, word, NULL);
	return word == master;
}

static bool s31_worker_powered_reg4_check_rc(struct s31_prepared_bench *p,
					     const u32 *expected, const u32 *clocks,
					     ktime_t deadline, u64 reserve, u32 fe894,
					     const struct s31_rc_trial *rc)
{
	const struct s31_pbus_state *restored = &s31_pbus_group_states[0];
	u32 master = p->worker_master_stores == 2 ? 0x2900e448 : 0x2900e408;

	return s31_worker_pbus_context_rc(p, clocks, rc) &&
	       s31_worker_bias_time_check(p, reserve, false) &&
	       ktime_compare(ktime_get(), deadline) < 0 &&
	       s31_worker_pbus_sample(p, restored, restored->status, NULL, fe894) &&
	       s31_worker_pbus_context_rc(p, clocks, rc) &&
	       s31_worker_powered_ana_check(p, master) &&
	       !s31_worker_rf_read_check_rc(p, expected, clocks, S31_RF_PWC_ON, false, false, rc) &&
	       s31_worker_powered_ana_check(p, master) &&
	       s31_worker_pbus_context_rc(p, clocks, rc) &&
	       s31_worker_bias_time_check(p, reserve, false) &&
	       ktime_compare(ktime_get(), deadline) < 0;
}

static bool s31_worker_powered_reg4_check(struct s31_prepared_bench *p,
					  const u32 *expected, const u32 *clocks,
					  ktime_t deadline, u64 reserve, u32 fe894)
{
	return s31_worker_powered_reg4_check_rc(p, expected, clocks, deadline,
						 reserve, fe894, NULL);
}

/* Only the physically qualified powered BBPLL read has a live command entry. */
static int s31_worker_analog_read(struct s31_prepared_bench *p, u32 *expected,
				  const u32 *clocks, u32 command, ktime_t deadline)
{
	struct s31_rf_read_diag diag = {};
	unsigned int master;
	u32 route = expected[S31_ANA_OBS_ROUTE];

	lockdep_assert_held(&s31_icg_bench_lock);
	if (command != S31_ANA_BBPLL_REG4 || !p->worker_powered_reg4_pending ||
	    expected[S31_ANA_OBS_CFG] != 0xff7d ||
	    route != (4 | S31_ANA_BBPLL_ROUTE))
		return -EIO;

	/* The command helper checks these exact route and selector words live. */
	master = route & S31_ANA_BBPLL_ROUTE ? 0 : 1;
	if (s31_worker_rf_pwr_read(p, expected, clocks, S31_RF_PWC_ON,
				   command, master, deadline, &diag)) {
		dev_err(p->dev, "modem-worker BBPLL cmd=%08x stage=%s fault=%s before=%08x actual=%08x pre_us=%lld poll_us=%lld post_us=%lld\n",
			command, diag.stage, diag.fault, diag.before, diag.actual,
			diag.pre_us, diag.poll_us, diag.post_us);
		return -EIO;
	}
	return 0;
}

static int s31_worker_powered_reg4(struct s31_prepared_bench *p, u32 *expected,
				   const u32 *clocks, ktime_t start, u64 reserve)
{
	void __iomem *ana = p->b->ana;
	unsigned int forward_ms = S31_POWERED_REG4_FORWARD_MS +
		(p->b->tsens ? S31_TSENS_REG4_MARGIN_MS : 0);
	ktime_t forward = ktime_add_us(start, forward_ms * 1000);
	ktime_t inverse;
	u64 forward_reserve = reserve + S31_POWERED_REG4_INVERSE_MS;
	unsigned int stage = 0, i;
	u32 result = 0;

	if (!p->worker_rf_status_active || !p->worker_sw_timing ||
	    !p->worker_pbus_group || p->worker_powered_reg4_pending ||
	    p->worker_sw_timing_pending || p->worker_pbus_pending ||
	    p->bbpll_route_attempted ||
	    expected[S31_ANA_OBS_ROUTE] != 4 ||
	    expected[S31_ANA_OBS_CFG] != S31_RF_SDM_CONF ||
	    expected[S31_ANA_OBS_CTRL1] != S31_RF_SDM_READY ||
	    expected[S31_ANA_OBS_TIMING0] != 0x07000000 ||
	    expected[S31_ANA_OBS_TIMING1] != 0x07000000 ||
	    expected[S31_ANA_OBS_BURST] != 0x40000001 ||
	    !s31_worker_powered_reg4_check(p, expected, clocks, forward, forward_reserve, 0))
		goto fail;

	if (!s31_worker_bias_time_check(p, reserve + forward_ms +
					S31_POWERED_REG4_INVERSE_MS, false))
		return -ENODATA;

	p->worker_powered_reg4_pending = true;
	stage++;
	expected[S31_ANA_OBS_ROUTE] = 4 | S31_ANA_BBPLL_ROUTE;
	writel(expected[S31_ANA_OBS_ROUTE], ana + S31_ANA_CONF2);
	if (!s31_worker_powered_reg4_check(p, expected, clocks, forward, forward_reserve, 0))
		goto fail;

	stage++;
	expected[S31_ANA_OBS_CFG] = 0xff7d;
	writel(0xff7d, ana + S31_ANA_CONF1);
	if (!s31_worker_powered_reg4_check(p, expected, clocks, forward, forward_reserve, 0))
		goto fail;

	for (i = 0; i < 2; i++) {
		stage++;
		if (s31_worker_analog_read(p, expected, clocks, S31_ANA_BBPLL_REG4, forward) ||
		    !s31_worker_powered_reg4_check(p, expected, clocks, forward,
						   forward_reserve, 0) ||
		    (i && expected[S31_ANA_OBS_CTRL0] != result))
			goto fail;
		result = expected[S31_ANA_OBS_CTRL0];
	}

	/* Keep the verified read latch through RF-off and BIAS inverse. */
	inverse = ktime_add_us(ktime_get(), S31_POWERED_REG4_INVERSE_MS * 1000);
	stage++;
	expected[S31_ANA_OBS_CFG] = S31_RF_SDM_CONF;
	writel(S31_RF_SDM_CONF, ana + S31_ANA_CONF1);
	if (!s31_worker_powered_reg4_check(p, expected, clocks, inverse, reserve, 0))
		goto fail;

	stage++;
	expected[S31_ANA_OBS_ROUTE] = 4;
	writel(4, ana + S31_ANA_CONF2);
	if (!s31_worker_powered_reg4_check(p, expected, clocks, inverse, reserve, 0))
		goto fail;
	return 0;

fail:
	dev_err(p->dev, "modem-worker powered BBPLL reg4 boundary=%u refused elapsed_us=%lld forward_left_us=%lld\n",
		stage, ktime_us_delta(ktime_get(), start),
		ktime_us_delta(forward, ktime_get()));
	return -EIO;
}

static bool s31_worker_adc_sample(struct s31_prepared_bench *p, u32 word)
{
	void __iomem *adc = p->b->fe + S31_FE_ADC_DIGITAL;
	u32 first = readl(adc);
	u32 second = readl(adc);

	return first == word && second == word;
}

static bool s31_worker_master_check_rc(struct s31_prepared_bench *p,
				       const u32 *expected, const u32 *clocks,
				       ktime_t deadline, u64 reserve, u32 fe894,
				       const struct s31_rc_trial *rc)
{
	return s31_worker_powered_reg4_check_rc(p, expected, clocks, deadline,
						 reserve, fe894, rc) &&
	       s31_worker_adc_sample(p, 0x16100003) &&
	       !s31_worker_freq_check_rc(p, 3, expected, rc) &&
	       ktime_compare(ktime_get(), deadline) < 0 &&
	       s31_worker_bias_time_check(p, reserve, false);
}

static bool s31_worker_master_check(struct s31_prepared_bench *p,
				    const u32 *expected, const u32 *clocks,
				    ktime_t deadline, u64 reserve, u32 fe894)
{
	return s31_worker_master_check_rc(p, expected, clocks, deadline, reserve, fe894, NULL);
}

enum s31_pwdet_fe_word {
	S31_FE_808, S31_FE_810, S31_FE_814, S31_FE_818, S31_FE_408, S31_FE_40C,
	S31_FE_420, S31_FE_438, S31_FE_444, S31_FE_448, S31_FE_86C, S31_FE_894,
};

static const u32 s31_pwdet_fe_offsets[] = {
	0x808, 0x810, 0x814, 0x818, 0x408, 0x40c,
	0x420, 0x438, 0x444, S31_FE_ADC_DIGITAL, 0x86c, 0x894,
};

static int s31_worker_pwdet_fe_inventory(struct s31_prepared_bench *p,
					 const u32 *expected, const u32 *clocks,
					 ktime_t deadline)
{
	u32 first[ARRAY_SIZE(s31_pwdet_fe_offsets)];
	unsigned int pass, i;

	/* The caller has checked the powered master endpoint before pass 0. */
	for (pass = 0; pass < 2; pass++) {
		for (i = 0; i < ARRAY_SIZE(first); i++) {
			u32 word;

			if (ktime_compare(ktime_get(), deadline) >= 0 ||
			    !s31_worker_bias_time_check(p, 0, false))
				return -EIO;
			word = readl(p->b->fe + s31_pwdet_fe_offsets[i]);
			if (!pass)
				first[i] = word;
			else if (first[i] != word)
				return -EIO;
		}
		if (!s31_worker_master_check(p, expected, clocks, deadline, 0, 0))
			return -EIO;
	}

	dev_info(p->dev,
		 "S31_PWDET_FE_INVENTORY_RESET_REQUIRED generation=%llu fe808=%08x fe810=%08x fe814=%08x fe818=%08x fe408=%08x fe40c=%08x fe420=%08x fe438=%08x fe444=%08x fe448=%08x fe86c=%08x fe894=%08x\n",
		 p->runtime->session.lease.live.generation,
		 first[0], first[1], first[2], first[3], first[4], first[5],
		 first[6], first[7], first[8], first[9], first[10], first[11]);

	return S31_PHY_WORKER_MASTER_TERMINAL;
}

static void s31_worker_pwdet_fe_report(struct s31_prepared_bench *p,
				       const char *phase, const u32 *words)
{
	dev_info(p->dev,
		 "modem-worker partial PWDET/FE generation=%llu phase=%s fe808=%08x fe810=%08x fe814=%08x fe818=%08x fe408=%08x fe40c=%08x fe420=%08x fe438=%08x fe444=%08x fe448=%08x fe86c=%08x fe894=%08x\n",
		 p->runtime->session.lease.live.generation, phase,
		 words[0], words[1], words[2], words[3], words[4], words[5],
		 words[6], words[7], words[8], words[9], words[10], words[11]);
}

/*
 * The existing master check brackets reads of the shared LP registers
 * and the FE background-control word. No slave command is issued here.
 */
static int s31_worker_analog_inventory(struct s31_prepared_bench *p,
				       const u32 *expected, const u32 *clocks,
				       ktime_t deadline, u64 reserve)
{
	u32 fe[2], tsens_clk[2], sar2[2];
	unsigned int pass;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (!p->b->lp_aon || !p->b->lp_peri ||
	    !s31_worker_master_check(p, expected, clocks, deadline, reserve, BIT(20)))
		return -EIO;

	for (pass = 0; pass < ARRAY_SIZE(fe); pass++) {
		fe[pass] = readl(p->b->fe + 0x80c);
		tsens_clk[pass] = readl(p->b->lp_peri + S31_LP_TSENS_CTRL);
		if (ktime_compare(ktime_get(), deadline) >= 0 ||
		    !s31_worker_bias_time_check(p, reserve, false) ||
		    regmap_read(p->b->lp_aon, S31_LP_AON_SAR2_PWDET, &sar2[pass]) ||
		    !s31_worker_master_check(p, expected, clocks, deadline, reserve, BIT(20)))
			return -EIO;
	}
	if (fe[0] != fe[1] || tsens_clk[0] != tsens_clk[1] || sar2[0] != sar2[1] ||
	    fe[0] == U32_MAX || tsens_clk[0] == U32_MAX || sar2[0] == U32_MAX)
		return -EIO;

	if (p->worker_tsens_dac &&
	    (fe[0] != 0x0001c000 || tsens_clk[0] || sar2[0] ||
	     expected[S31_ANA_OBS_CTRL0] != 0x00630466 ||
	     expected[S31_ANA_OBS_CTRL1] != 0x005b0063 ||
	     expected[S31_ANA_OBS_CFG] != 0xffed ||
	     expected[S31_ANA_OBS_ROUTE] != 4))
		return -EIO;

	dev_info(p->dev,
		 "S31_ANALOG_INVENTORY_RESET_REQUIRED generation=%llu fe80c=%08x lpperi30=%08x aon68=%08x ctrl0=%08x ctrl1=%08x cfg=%08x route=%08x\n",
		 p->runtime->session.lease.live.generation, fe[0], tsens_clk[0], sar2[0],
		 expected[S31_ANA_OBS_CTRL0], expected[S31_ANA_OBS_CTRL1],
		 expected[S31_ANA_OBS_CFG], expected[S31_ANA_OBS_ROUTE]);
	return 0;
}

/*
 * The exact LP clock word is phase-specific. Check it on both sides of
 * the master guard before touching the TSENS bank or the clock word.
 */
static bool s31_worker_tsens_measure_check_rc(struct s31_prepared_bench *p,
					      const u32 *expected, const u32 *clocks,
					      ktime_t deadline, u64 reserve, u32 clock,
					      const struct s31_rc_trial *rc)
{
	void __iomem *lp_clk = p->b->lp_peri + S31_LP_TSENS_CTRL;

	return cpu_online(0) && cpu_online(1) &&
	       readl(lp_clk) == clock &&
	       s31_worker_master_check_rc(p, expected, clocks, deadline, reserve, BIT(20), rc) &&
	       readl(lp_clk) == clock &&
	       ktime_before(ktime_get(), deadline) &&
	       s31_worker_bias_time_check(p, reserve, false);
}

static bool s31_worker_tsens_measure_check(struct s31_prepared_bench *p,
					   const u32 *expected, const u32 *clocks,
					   ktime_t deadline, u64 reserve, u32 clock)
{
	return s31_worker_tsens_measure_check_rc(p, expected, clocks, deadline,
						  reserve, clock, NULL);
}

struct s31_tsens_state {
	u32 ctrl, clk, wake, int_ena, rate;
};

static bool s31_tsens_state_matches(void __iomem *base, const struct s31_tsens_state *state,
				    u32 *ctrl)
{
	*ctrl = readl(base);
	return (*ctrl & ~S31_TSENS_STATUS) == state->ctrl &&
	       readl(base + S31_TSENS_CLK_CONF) == state->clk &&
	       (readl(base + S31_TSENS_WAKEUP_CTRL) & ~S31_TSENS_OVER_UPPER) == state->wake &&
	       readl(base + S31_TSENS_INT_ENA) == state->int_ena &&
	       readl(base + S31_TSENS_SAMPLE_RATE) == state->rate;
}

enum s31_mac_reload_state {
	S31_MAC_RELOAD_INACTIVE,
	S31_MAC_RELOAD_POLL,
	S31_MAC_RELOAD_CLEARED,
};

struct s31_mac_on_rx {
	enum s31_mac_reload_state reload_state;
	void __iomem **regs, **state_regs;
	unsigned int state_checkpoints, state_pairs;
	const u32 *expected;
	unsigned int guard_checks;
	u32 clock, ctrl, base;
	u32 gate, agc;
	bool agc_tracked;
};

struct s31_mac_reload;

#define S31_D75_BB_OFFSET	0x18
#define S31_D75_BB_RX		BIT(1)

struct s31_d75_pair {
	u32 words[2];
	ktime_t at;
};

struct s31_d75_edge {
	struct s31_d75_pair before, after;
	ktime_t begin, store, end;
	bool verified;
};

struct s31_d75_window {
	struct s31_mac_reload *reload;
	u64 generation;
	struct s31_d75_edge set, restore, disable;
	struct s31_d75_pair enabled, bad_bb, mpdu_before, mpdu_after;
	ktime_t begin, enable_store, inverse_cutoff;
	bool active;
};

struct s31_rc_trial {
	struct s31_d75_window *d75;
	const struct s31_d75_pair *d75_candidate;
	struct s31_mac_reload *rx_window;
	struct s31_mac_on_rx *joint;
	struct s31_prepared_bench *p;
	const struct s31_tsens_state *tsens;
	const u32 *clocks;
	u32 *expected;
	ktime_t deadline;
	u64 reserve;
	unsigned int commands;
	int params[6];
	u8 chgp;
	u32 freq_write;
};

#define S31_RC_GATE_SLAVE	0x61
#define S31_RC_CAL_SLAVE	0x6b
#define S31_RC_GATE_SELECT	BIT(8)
#define S31_RC_CAL_SELECT	BIT(3)
#define S31_RC_ROUTE_MASK	(BIT(10) | BIT(5))
#define S31_RC_TSENS_SELECT	BIT(11)
#define S31_FILTER_SLAVE	0x67
#define S31_FILTER_SELECT	BIT(2)
#define S31_FILTER_ROUTE	BIT(4)
#define S31_FILTER_SELECT_MASK	(S31_FILTER_SELECT | S31_RC_GATE_SELECT | \
				 S31_RC_CAL_SELECT | S31_RC_TSENS_SELECT)
#define S31_RC_WAIT_US		100

static bool s31_worker_rc_live(struct s31_prepared_bench *p, const void *context)
{
	const struct s31_tsens_state *state = context;
	u32 ctrl;

	return p->worker_rc && p->worker_master_trial && p->worker_master_stores == 2 &&
	       p->worker_pwdet_fe_stores == 13 && p->dev &&
	       p->dev == READ_ONCE(s31_owner_dev) && cpu_online(0) && cpu_online(1) &&
	       readl(p->b->lp_peri + S31_LP_TSENS_CTRL) == S31_TSENS_CLK_EN &&
	       s31_tsens_state_matches(p->b->tsens, state, &ctrl);
}

static bool s31_worker_mac_on_rx_live(const struct s31_rc_trial *rc);
static bool s31_worker_mac_on_rx_guard(const struct s31_rc_trial *rc);
static bool s31_worker_mac_rx_state(struct s31_rc_trial *rc, const char *stage);
static bool s31_worker_rc_check(const struct s31_rc_trial *rc)
{
	return s31_worker_rc_live(rc->p, rc->tsens) &&
	       s31_worker_tsens_measure_check_rc(rc->p, rc->expected, rc->clocks,
						 rc->deadline, rc->reserve,
						 S31_TSENS_CLK_EN, rc->d75 ? rc : NULL) &&
	       s31_worker_rc_live(rc->p, rc->tsens) &&
	       (!rc->joint || s31_worker_mac_on_rx_guard(rc));
}

static noinline void s31_worker_xtal_inverse_refused(const struct s31_rc_trial *rc,
						     unsigned int inverse,
						     const char *boundary,
						     u32 mask, u32 value,
						     bool old_read, u32 old,
						     bool store_attempted)
{
	struct s31_prepared_bench *p = rc->p;
	struct device *dev = p->dev;
	u32 expected_old, expected_next;
	s64 local_slack_us, outer_slack_ms;
	ktime_t now;
	char actual[9] = "unread";

	if (!dev || !p->b->timg0 ||
	    !p->worker_d70b2_xtal_diag)
		return;

	/* These slacks describe the refusal boundary, after the guard returned. */
	now = ktime_get();
	local_slack_us = ktime_us_delta(rc->deadline, now);
	outer_slack_ms = (s64)p->runtime->deadline_ms - ktime_to_ms(now) -
			 (s64)rc->reserve;
	expected_old = store_attempted ? old : rc->expected[S31_ANA_OBS_CFG];
	expected_next = (expected_old & ~mask) | value;
	if (old_read)
		snprintf(actual, sizeof(actual), "%08x", old);

	dev_info(dev,
		 "S31_D70B2_XTAL_RESTORE_REFUSED generation=%llu inverse=%u boundary=%s store_attempted=%u actual_old=%s expected_old=%08x expected_next=%08x expected_selector=%08x expected_route=%08x post_failure_local_slack_us=%lld post_failure_outer_slack_ms=%lld reserve_ms=%llu\n",
		 p->runtime->session.lease.live.generation, inverse, boundary,
		 store_attempted, actual, expected_old, expected_next,
		 rc->expected[S31_ANA_OBS_CFG], rc->expected[S31_ANA_OBS_ROUTE],
		 local_slack_us, outer_slack_ms, rc->reserve);
}

static __always_inline int
s31_worker_rc_conf_checked(struct s31_rc_trial *rc, unsigned int index,
			   u32 offset, u32 mask, u32 value, unsigned int inverse)
{
	u32 old, next;

	if (!s31_worker_rc_check(rc)) {
		if (inverse)
			s31_worker_xtal_inverse_refused(rc, inverse, "pre-guard", mask,
							value, false, 0, false);
		return -EIO;
	}
	old = readl(rc->p->b->ana + offset);
	if (old != rc->expected[index]) {
		if (inverse)
			s31_worker_xtal_inverse_refused(rc, inverse, "old-mismatch", mask,
							value, true, old, false);
		return -EIO;
	}
	next = (old & ~mask) | value;
	if (next != old) {
		rc->expected[index] = next;
		writel(next, rc->p->b->ana + offset);
	}
	if (s31_worker_rc_check(rc))
		return 0;
	if (inverse)
		s31_worker_xtal_inverse_refused(rc, inverse, "post-guard", mask,
						value, true, old, next != old);
	return -EIO;
}

static int s31_worker_rc_conf(struct s31_rc_trial *rc, unsigned int index,
			      u32 offset, u32 mask, u32 value)
{
	return s31_worker_rc_conf_checked(rc, index, offset, mask, value, 0);
}

static int s31_worker_xtal_restore(struct s31_rc_trial *rc)
{
	if (s31_worker_rc_conf_checked(rc, S31_ANA_OBS_CFG, S31_ANA_CONF1,
				       S31_RC_GATE_SELECT, S31_RC_GATE_SELECT, 1) ||
	    s31_worker_rc_conf_checked(rc, S31_ANA_OBS_CFG, S31_ANA_CONF1,
				       S31_RC_TSENS_SELECT, 0, 2))
		return -EIO;
	return 0;
}

static int s31_worker_rc_master_command(struct s31_rc_trial *rc, u32 command,
					unsigned int master)
{
	struct s31_rf_read_diag diag = {
		.fresh = true,
		.reserve = rc->reserve,
		.freq_write = command == rc->freq_write ? rc->freq_write : 0,
		.live = s31_worker_rc_live,
		.context = rc->tsens,
	};

	rc->commands++;
	if (s31_worker_rf_pwr_read(rc->p, rc->expected, rc->clocks, S31_RF_PWC_ON,
				   command, master, rc->deadline, &diag)) {
		dev_err(rc->p->dev,
			"modem-worker master=%u cmd=%08x before=%08x status=%08x sampled=%u stage=%s fault=%s poll_us=%lld\n",
			master, command, diag.before, diag.actual, diag.sampled, diag.stage,
			diag.fault, diag.poll_us);
		return -EIO;
	}

	return s31_worker_rc_check(rc) ? 0 : -EIO;
}

static int s31_worker_rc_command(struct s31_rc_trial *rc, u32 select, u32 command)
{
	if (s31_worker_rc_conf(rc, S31_ANA_OBS_CFG, S31_ANA_CONF1,
			       S31_RC_GATE_SELECT | S31_RC_CAL_SELECT | S31_RC_TSENS_SELECT,
			       select) ||
	    (rc->expected[S31_ANA_OBS_ROUTE] & S31_RC_ROUTE_MASK))
		return -EIO;

	return s31_worker_rc_master_command(rc, command, 1);
}

static int s31_worker_rc_read(struct s31_rc_trial *rc, u8 slave, u8 reg, u8 *data)
{
	u32 select = slave == S31_RC_GATE_SLAVE ?
		     S31_RC_CAL_SELECT | S31_RC_TSENS_SELECT :
		     S31_RC_GATE_SELECT | S31_RC_TSENS_SELECT;
	u32 command = (reg << 8) | slave;

	/*
	 * With no write between two reads of the same address, use a harmless
	 * read of calibration reg17 to make stale command completion detectable.
	 */
	if ((rc->expected[S31_ANA_OBS_CTRL1] & ~S31_ANA_RESULT_DATA) == command &&
	    (slave != S31_RC_CAL_SLAVE || reg == 17 ||
	     s31_worker_rc_command(rc, select, (17 << 8) | slave)))
		return -EIO;

	if (s31_worker_rc_command(rc, select, command))
		return -EIO;
	*data = (rc->expected[S31_ANA_OBS_CTRL1] & S31_ANA_RESULT_DATA) >> 16;
	return 0;
}

static int s31_worker_rc_update(struct s31_rc_trial *rc, u8 slave, u8 reg,
				u8 mask, u8 value, u8 *result)
{
	u32 select = slave == S31_RC_GATE_SLAVE ?
		     S31_RC_CAL_SELECT | S31_RC_TSENS_SELECT :
		     S31_RC_GATE_SELECT | S31_RC_TSENS_SELECT;
	u8 next;

	if (s31_worker_rc_read(rc, slave, reg, result))
		return -EIO;
	next = (*result & ~mask) | value;
	if (next == *result)
		return 0;
	if (s31_worker_rc_command(rc, select, S31_ANA_WR | (next << 16) | (reg << 8) | slave) ||
	    s31_worker_rc_read(rc, slave, reg, result) || *result != next)
		return -EIO;
	return 0;
}

static void s31_worker_rc_params(u8 code, int *params)
{
	static const int divisors[] = { 36, 40, 22, 32 };
	static const int limits[] = { 30, 20, 30, 20 };
	int x = (code > 45 ? 50 : code) + 56;
	unsigned int i;

	params[0] = clamp(82 * x / 200 - 8, 2, 40);
	params[1] = clamp(82 * x / 400 - 8, 2, 20);
	for (i = 0; i < ARRAY_SIZE(divisors); i++)
		params[i + 2] = clamp(820 * x / (104 * divisors[i]) - 8, 0, limits[i]);
}

static int s31_worker_guarded_master1_command(struct s31_rc_trial *rc, u32 command)
{
	if (rc->p->freq_ana_state == S31_FREQ_ANA_PROVISIONAL &&
	    command != S31_FREQ_RESTART_READ)
		return -EIO;
	if (rc->p->freq_ana_phase) {
		rc->p->freq_ana_command = command;
		rc->p->freq_ana_boundary = "precheck";
	}
	if (!s31_worker_rc_check(rc))
		return -EIO;
	return s31_worker_rc_master_command(rc, command, 1);
}

/*
 * The vendor route audit pairs CONF1 selector n with CONF2 route n + 2.
 * RFPLL is the fourth slave (selector bit 5), on master 1 (route bit 7 clear).
 */
#define S31_RFPLL_SLAVE		0x62
#define S31_RFPLL_SELECT		BIT(5)
#define S31_RFPLL_ROUTE		BIT(7)
#define S31_RFPLL_STATUS_REG	14
#define S31_RFPLL_CONTROL_REG	15
#define S31_RFPLL_STATUS_POLLS	32
#define S31_RFPLL_WAIT_US		20

static int s31_worker_rfpll_read(struct s31_rc_trial *rc, u8 reg, u8 *value)
{
	u32 spacer = (S31_RFPLL_CONTROL_REG << 8) | S31_RFPLL_SLAVE;
	u32 command = (reg << 8) | S31_RFPLL_SLAVE;

	/* Separate repeated status reads so command echo can prove bus freshness. */
	if ((rc->expected[S31_ANA_OBS_CTRL1] & ~S31_ANA_RESULT_DATA) == command &&
	    (reg != S31_RFPLL_STATUS_REG ||
	     s31_worker_guarded_master1_command(rc, spacer)))
		return -EIO;
	if (s31_worker_guarded_master1_command(rc, command))
		return -EIO;
	*value = FIELD_GET(S31_ANA_RESULT_DATA, rc->expected[S31_ANA_OBS_CTRL1]);
	return 0;
}

static int s31_worker_rfpll_store(struct s31_rc_trial *rc, u8 reg, u8 value, u8 *readback)
{
	u32 command = S31_ANA_WR | (value << 16) | (reg << 8) | S31_RFPLL_SLAVE;

	if (s31_worker_guarded_master1_command(rc, command) ||
	    s31_worker_rfpll_read(rc, reg, readback) || *readback != value)
		return -EIO;
	return 0;
}

#define S31_SDM_SLAVE		0x63
#define S31_SDM_SELECT		BIT(4)
#define S31_FREQ_CAL_DONE	BIT(1)
#define S31_RFPLL_CAP_HIGH_IN	BIT(2)
#define S31_RFPLL_CAP_HIGH_OUT	BIT(6)
#define S31_FREQ_CHANNEL	6
#define S31_FREQ_MHZ		2437
#define S31_FREQ_WORD		0x189dddd
#define S31_FREQ_CH7_CHANNEL	7
#define S31_FREQ_CH7_MHZ	2442
#define S31_FREQ_CH7_WORD	0x18b3333
/* Leave time for guarded selector restoration after polling and readback. */
#define S31_FREQ_RESTORE_US	500000

/*
 * CONF2 is already 0x2004, with both master-1 route bits clear.
 * Isolate the current slave before opening the next selector.
 */
static int s31_worker_freq_select(struct s31_rc_trial *rc, u32 select)
{
	u32 cfg = rc->expected[S31_ANA_OBS_CFG];
	u32 active = cfg ^ 0xffff;

	rc->p->freq_ana_command = 0;
	rc->p->freq_ana_boundary = "selector";

	if (rc->expected[S31_ANA_OBS_ROUTE] != S31_TSENS_DAC_ROUTE ||
	    (active && active != S31_RC_TSENS_SELECT &&
	     active != S31_RFPLL_SELECT && active != S31_SDM_SELECT))
		return -EIO;
	if (active && s31_worker_rc_conf(rc, S31_ANA_OBS_CFG, S31_ANA_CONF1,
					 active, active))
		return -EIO;
	return s31_worker_rc_conf(rc, S31_ANA_OBS_CFG, S31_ANA_CONF1, select, 0);
}

static int s31_worker_freq_read(struct s31_rc_trial *rc, u8 slave, u8 reg, u8 *value)
{
	u32 select = slave == S31_RFPLL_SLAVE ? S31_RFPLL_SELECT : S31_SDM_SELECT;
	u8 alternate = slave == S31_RFPLL_SLAVE ? S31_RFPLL_CONTROL_REG : 0;
	u32 command = (reg << 8) | slave;

	if (rc->expected[S31_ANA_OBS_CFG] != (0xffff ^ select) ||
	    rc->expected[S31_ANA_OBS_ROUTE] != S31_TSENS_DAC_ROUTE)
		return -EIO;

	/* Separate identical reads with a passive read from the same slave. */
	if ((rc->expected[S31_ANA_OBS_CTRL1] & ~S31_ANA_RESULT_DATA) == command) {
		if (reg == alternate)
			alternate = slave == S31_RFPLL_SLAVE ? 11 : 6;
		if (s31_worker_guarded_master1_command(rc, (alternate << 8) | slave))
			return -EIO;
	}

	if (s31_worker_guarded_master1_command(rc, command))
		return -EIO;
	*value = FIELD_GET(S31_ANA_RESULT_DATA, rc->expected[S31_ANA_OBS_CTRL1]);
	return 0;
}

static int s31_worker_freq_update(struct s31_rc_trial *rc, u8 slave, u8 reg,
				  u8 mask, u8 value)
{
	u8 old, next, readback;
	u32 command;

	if (s31_worker_freq_read(rc, slave, reg, &old))
		return -EIO;
	next = (old & ~mask) | value;
	command = S31_ANA_WR | (next << 16) | (reg << 8) | slave;
	if (rc->freq_write && (old != 0x28 || command != rc->freq_write)) {
		dev_err(rc->p->dev,
			"modem-worker RFPLL restart phase=%s byte=%02x cmd=%08x expected=%08x refused\n",
			rc->p->freq_ana_phase, old, command, rc->freq_write);
		return -EIO;
	}
	if (next == old)
		return 0;
	if (s31_worker_guarded_master1_command(rc, command) ||
	    s31_worker_freq_read(rc, slave, reg, &readback))
		return -EIO;
	if (readback != next) {
		if (rc->freq_write)
			dev_err(rc->p->dev,
				"modem-worker RFPLL ANA phase=%s cmd=%08x fault=byte-readback byte=%02x expected=%02x observed=%08x verified=%08x\n",
				rc->p->freq_ana_phase, rc->p->freq_ana_command, readback,
				next, rc->p->freq_ana_observed, rc->p->freq_ana_verified);
		return -EIO;
	}
	if (rc->freq_write) {
		struct s31_prepared_bench *p = rc->p;

		if (p->freq_ana_state != S31_FREQ_ANA_PROVISIONAL ||
		    p->freq_ana_command != S31_FREQ_RESTART_READ)
			return -EIO;
		dev_info(p->dev,
			 "S31_RFPLL_FREQ_ANA_VERIFIED phase=%s write=%08x read=%08x byte=%02x before=%08x after=%08x edge=%u\n",
			 p->freq_ana_phase, rc->freq_write, p->freq_ana_command,
			 readback, p->freq_ana_verified, p->freq_ana_observed,
			 p->freq_ana_verified != p->freq_ana_observed);
		p->freq_ana_verified = p->freq_ana_observed;
		p->freq_ana_state = S31_FREQ_ANA_VERIFIED;
		rc->freq_write = 0;
	}
	return 0;
}

#define S31_CMD_RAM_WORDS	45
#define S31_FE_UPDATE_LATCH	4
#define S31_FE_UPDATE_DAC_MASK	GENMASK(23, 8)
#define S31_FE_UPDATE_LATCH_MASK	(BIT(25) | BIT(26))
#define S31_FE_UPDATE_ADC_MASK	GENMASK(1, 0)
#define S31_CMD_WORD(slave, reg, value) ((slave) | ((reg) << 8) | ((u32)(value) << 16))

static void s31_worker_cmd_words(const struct s31_rc_trial *rc, u32 *words)
{
	static const u8 bias[] = {
		0x01, 0x73, 0xba, 0x88, 0x01, 0x11, 0xfd, 0xbb,
		0x02, 0x08, 0x04, 0xa7, 0x7a, 0xf4, 0x81,
	};
	static const u8 filter_regs[] = {
		4, 5, 6, 7, 12, 13, 14, 15, 20, 21, 22, 23, 24, 25, 28, 29, 30, 31,
	};
	const int *q = rc->params;
	const u8 filter[] = {
		q[0], q[0], q[1], q[1], q[0], q[0], q[1], q[1],
		clamp(q[2] + 6, 2, 60), clamp(q[2] + 6, 2, 60),
		clamp(q[2] - 2, 2, 60), q[2], q[3] + 2, q[3] + 2,
		q[5], q[5], q[5] | BIT(6), q[5],
	};
	unsigned int i, n = 0;

	words[n++] = S31_CMD_WORD(0x67, 2, 0x07);
	for (i = 0; i < ARRAY_SIZE(bias); i++)
		words[n++] = S31_CMD_WORD(0x6b, i + 1, bias[i]);
	words[n++] = S31_CMD_WORD(0x62, 0, 0x68);
	words[n++] = S31_CMD_WORD(0x62, 4, 0xa8);
	words[n++] = S31_CMD_WORD(0x62, 11, 0x44);
	words[n++] = S31_CMD_WORD(0x62, 13, 0x0a);
	words[n++] = S31_CMD_WORD(0x62, 15, rc->chgp);
	words[n++] = S31_CMD_WORD(0x62, 21, 0x08);
	words[n++] = S31_CMD_WORD(0x66, 2, 0x70);
	words[n++] = S31_CMD_WORD(0x67, 2, 0x27);
	for (i = 0; i < ARRAY_SIZE(filter_regs); i++)
		words[n++] = S31_CMD_WORD(0x67, filter_regs[i], filter[i]);
	words[n++] = S31_CMD_WORD(0x63, 6, 0x00);
	words[n++] = S31_CMD_WORD(0x6a, 0, 0xaf);
	words[n] = S31_CMD_WORD(0x6a, 1, 0x7f);
}

#define S31_SAR2_SLAVE		0x69
#define S31_SAR2_CODE_REG	4
#define S31_SAR2_INIT_REG	3
#define S31_SAR2_CODE_MASK	GENMASK(3, 0)
#define S31_SAR2_CODE		(1400 >> 8)
#define S31_SAR2_INIT		0x78
#define S31_XTAL_SELECTOR	(0xffff ^ S31_RC_GATE_SELECT)

static int s31_worker_sar2_xtal_command(struct s31_rc_trial *rc, u32 command,
					unsigned int master, u8 *data)
{
	unsigned int latch = master ? S31_ANA_OBS_CTRL1 : S31_ANA_OBS_CTRL0;
	u32 selector = master ? S31_XTAL_SELECTOR : S31_TSENS_DAC_SELECTOR;

	if (rc->expected[S31_ANA_OBS_CFG] != selector ||
	    rc->expected[S31_ANA_OBS_ROUTE] != S31_TSENS_DAC_ROUTE ||
	    !s31_worker_rc_check(rc) ||
	    s31_worker_rc_master_command(rc, command, master))
		return -EIO;
	*data = FIELD_GET(S31_ANA_RESULT_DATA, rc->expected[latch]);
	return 0;
}

static int s31_worker_sar2_store(struct s31_rc_trial *rc, u32 command, u8 value, u8 *data)
{
	if (s31_worker_sar2_xtal_command(rc, S31_ANA_WR | (value << 16) | command, 0, data) ||
	    s31_worker_sar2_xtal_command(rc, command, 0, data) || *data != value)
		return -EIO;
	return 0;
}

#define S31_RX_GAIN_ENTRIES	79
#define S31_RX_GAIN_CTRL	0x844
#define S31_RX_GAIN_DATA	0x848
#define S31_RX_GAIN_KEEP	GENMASK(31, 20)
#define S31_RX_GAIN_STROBE	BIT(19)
#define S31_RX_AGC_CTRL		0x2c
#define S31_RX_AGC_PULSE	BIT(23)
#define S31_RX_AGC_GATE		0x30
#define S31_RX_AGC_DISABLE	BIT(29)

static int s31_worker_rx_store(struct s31_rc_trial *rc, void __iomem *addr,
			       u32 mask, u32 value)
{
	if (!s31_worker_rc_check(rc))
		return -EIO;
	if (mask != U32_MAX) {
		u32 old = readl(addr);

		if (old == U32_MAX ||
		    (addr == rc->p->b->rx_agc + S31_RX_AGC_CTRL && old & S31_RX_AGC_PULSE))
			return -EIO;
		value |= old & ~mask;
	}
	writel(value, addr);
	return readl(addr) == value ? 0 : -EIO;
}

static bool s31_worker_rx_word_matches(void __iomem *addr, u32 word)
{
	return readl(addr) == word && readl(addr) == word;
}

static int s31_worker_rx_clock(struct s31_rc_trial *rc, bool on)
{
	struct s31_prepared_bench *p = rc->p;
	void __iomem *addr = p->b->fe + 0x890;
	u32 next = (s31_worker_fe_rx_word(p) & ~S31_FE_RX_CLOCKS) |
		   (on ? S31_FE_RX_CLOCKS : 0);

	/* Both exact words keep the TX clock bits zero and force-off intact. */
	if (p->worker_rx_clock_on == on || p->worker_pbus_pending ||
	    !s31_worker_rc_check(rc) ||
	    !s31_worker_rx_word_matches(addr, s31_worker_fe_rx_word(p)))
		return -EIO;
	writel(next, addr);
	if (!s31_worker_rx_word_matches(addr, next))
		return -EIO;
	if (p->rx_pbus.active)
		p->rx_pbus.status = next;
	p->worker_rx_clock_on = on;
	return s31_worker_rc_check(rc) ? 0 : -EIO;
}

static int s31_worker_rx_agc_store(struct s31_rc_trial *rc, void __iomem *addr,
				   u32 old, u32 next)
{
	if (!rc->p->worker_rx_clock_on || !s31_worker_rc_check(rc) ||
	    !s31_worker_rx_word_matches(addr, old))
		return -EIO;
	writel(next, addr);
	if (!s31_worker_rx_word_matches(addr, next))
		return -EIO;
	if (!rc->joint)
		return 0;
	if (addr == rc->p->b->rx_agc + S31_RX_AGC_GATE)
		rc->joint->gate = next;
	else
		rc->joint->agc = next;
	return s31_worker_rc_check(rc) ? 0 : -EIO;
}

static int s31_worker_rx_agc_pulse(struct s31_rc_trial *rc, u32 ctrl,
				   unsigned int *verified)
{
	void __iomem *addr = rc->p->b->rx_agc + S31_RX_AGC_CTRL;
	u32 high = ctrl | S31_RX_AGC_PULSE;

	if (s31_worker_rx_agc_store(rc, addr, ctrl, high))
		return -EIO;
	(*verified)++;
	if (s31_worker_rx_agc_store(rc, addr, high, ctrl))
		return -EIO;
	(*verified)++;
	return 0;
}

struct s31_rx_pbus_command {
	u8 dev, reg, word, shift;
	u16 value;
};

/* Word indices are relative to FE+0x894. */
static const struct s31_rx_pbus_command s31_rx_pbus_on[] = {
	{ 4, 1, 3,  0,   0 },
	{ 4, 2, 4, 18,   1 },
	{ 5, 1, 4,  9,   0 },
	{ 0, 1, 3, 18,  64 },
	{ 0, 2, 3,  9, 0xbf },
	{ 1, 1, 0,  9, 393 },
	{ 1, 2, 0,  0,   0 },
};

static const struct s31_rx_pbus_command s31_rx_pbus_off[] = {
	{ 0, 1, 3, 18, 0 },
	{ 1, 1, 0,  9, 0 },
	{ 1, 2, 0,  0, 0 },
	{ 0, 2, 3,  9, 0 },
	{ 4, 2, 4, 18, 0 },
};

/* A mode transition can expose either exact status until both bits settle. */
static bool s31_worker_rx_pbus_transition(struct s31_rc_trial *rc)
{
	struct s31_prepared_bench *p = rc->p;
	u32 status = readl(p->b->fe + 0x890);

	switch (status) {
	case 0x00800a50:
		p->rx_pbus.status = 0x00800a50;
		break;
	case S31_PBUS_DEBUG_STATUS:
		p->rx_pbus.status = S31_PBUS_DEBUG_STATUS;
		break;
	default:
		return false;
	}
	return s31_worker_rc_check(rc);
}

static int s31_worker_rx_pbus_enter(struct s31_rc_trial *rc)
{
	struct s31_prepared_bench *p = rc->p;
	struct s31_rx_pbus_journal *j = &p->rx_pbus;
	void __iomem *fe = p->b->fe;

	if (j->active || p->worker_rx_clock_on || !s31_worker_rc_check(rc))
		return -EIO;
	*j = (struct s31_rx_pbus_journal) {
		.latch = 0x5ffa0000,
		.mode = 0x3bf87fff,
		.status = 0x00800a50,
		.words = { 0x00100000 },
		.active = true,
	};
	writel(j->mode, fe + 0x88c);
	if (!s31_worker_rx_pbus_transition(rc))
		return -EIO;

	j->latch |= BIT(0);
	j->status = S31_PBUS_DEBUG_STATUS;
	writel(j->latch, fe + 0x884);
	return s31_worker_rc_check(rc) ? 0 : -EIO;
}

static int s31_worker_rx_pbus_sequence(struct s31_rc_trial *rc,
				       const struct s31_rx_pbus_command *commands,
				       unsigned int count)
{
	struct s31_prepared_bench *p = rc->p;
	struct s31_rx_pbus_journal *j = &p->rx_pbus;
	void __iomem *fe = p->b->fe;
	unsigned int i;

	if (!j->active || !p->worker_rx_clock_on || !s31_worker_rc_check(rc))
		return -EIO;
	for (i = 0; i < count; i++) {
		const struct s31_rx_pbus_command *cmd = &commands[i];
		u32 field = (cmd->dev << 2) | (cmd->reg << 15) | (cmd->value << 6);
		u32 command = (j->latch & 0xfffe0001) | (field & 0x1fffc);
		u32 status = U32_MAX, latch = U32_MAX, mode = U32_MAX;
		ktime_t start = ktime_get(), deadline;
		const char *fault;

		if (rc->joint && !s31_worker_rc_check(rc)) {
			fault = "pre-guard";
			goto failed;
		}
		/* The command timeout starts after the potentially slow joint guard. */
		start = ktime_get();
		deadline = ktime_add_us(start, S31_BIAS_POLL_US);
		j->latch = command | BIT(1);
		writel(j->latch, fe + 0x884);
		do {
			if (rc->joint && !s31_worker_mac_on_rx_live(rc)) {
				fault = "mac-live";
				goto failed;
			}
			if (!s31_worker_pbus_live(p, rc->clocks, rc->deadline)) {
				fault = "pbus-live";
				goto failed;
			}
			if (!ktime_before(ktime_get(), deadline)) {
				fault = "poll-deadline";
				goto failed;
			}
			latch = readl(fe + 0x884);
			if (latch != j->latch) {
				fault = "latch";
				goto failed;
			}
			mode = readl(fe + 0x88c);
			if (mode != j->mode) {
				fault = "mode";
				goto failed;
			}
			status = readl(fe + 0x890);
			if ((status & ~BIT(31)) != j->status) {
				fault = "status";
				goto failed;
			}
			if (status & BIT(31))
				udelay(1);
		} while (status & BIT(31));

		j->words[cmd->word] &= ~(0x1ffU << cmd->shift);
		j->words[cmd->word] |= (u32)cmd->value << cmd->shift;
		if (!s31_worker_rc_check(rc)) {
			fault = "trigger-readback";
			goto failed;
		}

		j->latch = command;
		writel(j->latch, fe + 0x884);
		if (!s31_worker_rc_check(rc)) {
			fault = "clear-readback";
			goto failed;
		}
		j->commands++;
		continue;
failed:
		if (rc->joint)
			dev_info(p->dev,
				 "S31_MAC_ON_RX_PBUS_FAIL cmd=%u fault=%s elapsed_us=%lld latch=%08x/%08x mode=%08x/%08x status=%08x/%08x\n",
				 j->commands, fault, ktime_us_delta(ktime_get(), start),
				 latch, j->latch, mode, j->mode, status, j->status);
		return -EIO;
	}
	return 0;
}

static int s31_worker_rx_pbus_exit(struct s31_rc_trial *rc)
{
	struct s31_prepared_bench *p = rc->p;
	struct s31_rx_pbus_journal *j = &p->rx_pbus;
	void __iomem *fe = p->b->fe;

	if (!j->active || p->worker_rx_clock_on || !s31_worker_rc_check(rc))
		return -EIO;
	j->latch &= ~BIT(0);
	writel(j->latch, fe + 0x884);
	if (!s31_worker_rx_pbus_transition(rc))
		return -EIO;

	j->mode |= BIT(26);
	j->status = 0x00800a50;
	writel(j->mode, fe + 0x88c);
	if (!s31_worker_rc_check(rc))
		return -EIO;
	j->latch = 0x5ffa0000;
	writel(j->latch, fe + 0x884);
	if (!s31_worker_rc_check(rc))
		return -EIO;
	j->active = false;
	return s31_worker_rc_check(rc) ? 0 : -EIO;
}

static void s31_worker_mac_on_rx_check_log(struct s31_rc_trial *rc, const char *stage)
{
	struct s31_mac_on_rx *joint = rc->joint;
	struct s31_prepared_bench *p = rc->p;

	/* The exact guard has just verified these sampled and tracked words. */
	dev_info(p->dev,
		 "S31_MAC_ON_RX_CHECK stage=%s clock=%08x ctrl=%08x base=%08x fe=%08x pa=%08x/%08x gate=%08x agc=%08x guard_checks=%u\n",
		 stage, joint->clock, joint->ctrl, joint->base, s31_worker_fe_rx_word(p),
		 p->rx_pbus.active ? p->rx_pbus.words[3] : 0,
		 p->rx_pbus.active ? p->rx_pbus.words[4] : 0,
		 joint->gate, joint->agc, joint->guard_checks);
}

static int s31_worker_rx_raw_sample(struct s31_rc_trial *rc, const char *phase)
{
	void __iomem *agc = rc->p->b->rx_agc;
	u32 noise_word, rssi_word;
	s32 noise;
	s16 rssi;

	if (rc->joint && !s31_worker_rc_check(rc))
		return -EIO;
	noise_word = readl(agc + 0x50);
	rssi_word = readl(agc + 0x6c);
	if (rc->joint && !s31_worker_rc_check(rc))
		return -EIO;
	noise = (s32)(noise_word | 0xfffffc00);
	rssi = (s16)((noise >> 2) + ((rssi_word >> 8) & 0xff));

	if (rc->joint)
		dev_info(rc->p->dev,
			 "S31_MAC_ON_RX_RAW phase=%s agc50=%08x agc6c=%08x noise=%d rssi=%d\n",
			 phase, noise_word, rssi_word, noise, rssi);
	else
		dev_info(rc->p->dev,
			 "S31_RX_RAW phase=%s agc50=%08x agc6c=%08x noise=%d rssi=%d\n",
			 phase, noise_word, rssi_word, noise, rssi);
	return 0;
}

static const u32 s31_rx_noise_phys[] = {
	S31_RX_NOISE_AGC_PHYS, S31_RX_NOISE_AGC_PHYS,
	S31_RX_NOISE_44_PHYS, S31_RX_NOISE_50_PHYS,
};

static bool s31_worker_rx_noise_check(struct s31_rc_trial *rc, void __iomem *addr,
				      unsigned int index, const char *stage,
				      const char *check, u32 old, u32 expected)
{
	u32 first = readl(addr);
	u32 second = readl(addr);

	if (first == expected && second == expected)
		return true;
	dev_info(rc->p->dev, "S31_RX_NOISE_FAILURE stage=%s check=%s index=%u addr=%08x old=%08x expected=%08x first=%08x second=%08x\n",
		 stage, check, index, s31_rx_noise_phys[index], old, expected, first, second);
	return false;
}

static int s31_worker_rx_noise_store(struct s31_rc_trial *rc, void __iomem *addr,
				     unsigned int index, const char *stage,
				     u32 old, u32 required, u32 next, bool valid)
{
	if (!valid || old != required ||
	    !rc->p->worker_rx_clock_on || !s31_worker_rc_check(rc)) {
		dev_info(rc->p->dev, "S31_RX_NOISE_FAILURE stage=%s check=guard-before-store index=%u addr=%08x old=%08x expected=%08x first=unread second=unread\n",
			 stage, index, s31_rx_noise_phys[index], old, required);
		return -EIO;
	}
	if (!s31_worker_rx_noise_check(rc, addr, index, stage, "before-store", old, old))
		return -EIO;
	writel(next, addr);
	return s31_worker_rx_noise_check(rc, addr, index, stage, "readback", old, next) ?
		0 : -EIO;
}

static int s31_worker_rx_observe(struct s31_rc_trial *rc, u64 reserve)
{
	struct s31_prepared_bench *p = rc->p;
	void __iomem *gate = p->b->rx_agc + S31_RX_AGC_GATE;
	void __iomem *ctrl = p->b->rx_agc + S31_RX_AGC_CTRL;
	void __iomem *noise_addr[] = {
		p->b->rx_agc + 0x18, p->b->rx_noise[0], p->b->rx_noise[1],
	};
	static const u32 noise_bits[] = { BIT(23), BIT(28), BIT(0), BIT(0) };
	static const unsigned int noise_index[] = { 0, 0, 1, 2 };
	u32 noise_saved[ARRAY_SIZE(noise_bits)], noise_set[ARRAY_SIZE(noise_bits)];
	unsigned int budget = s31_worker_rx_active_ms(p);
	unsigned int hold = p->worker_rx_analog ? S31_RX_ANALOG_HOLD_US : S31_RX_HOLD_US;
	unsigned int clocks = 0, gates = 0, pulse = 0, samples = 0, i;
	u32 old = U32_MAX, enabled = U32_MAX, control = U32_MAX;
	const char *stage = "entry";
	int ret = -EIO;

	if (!rc->joint) {
		rc->reserve = reserve;
		rc->deadline = ktime_add_us(ktime_get(), budget * 1000);
	}
	if ((!rc->joint && !s31_worker_bias_time_check(p, reserve + budget, false)) ||
	    !s31_worker_rc_check(rc) || p->worker_rx_clock_on)
		goto report;
	old = readl(gate);
	control = readl(ctrl);
	if (old == U32_MAX || control == U32_MAX || control & S31_RX_AGC_PULSE ||
	    !s31_worker_rx_word_matches(gate, old) ||
	    !s31_worker_rx_word_matches(ctrl, control))
		goto report;
	enabled = old & ~S31_RX_AGC_DISABLE;
	if (rc->joint) {
		rc->joint->gate = old;
		rc->joint->agc = control;
		rc->joint->agc_tracked = true;
		if (!s31_worker_rc_check(rc))
			goto report;
		s31_worker_mac_on_rx_check_log(rc, stage);
	}

	if (p->worker_rx_analog) {
		if (s31_worker_rx_raw_sample(rc, "before"))
			goto report;
		if (rc->joint && p->worker_mac_on_rx_state &&
		    !s31_worker_mac_rx_state(rc, stage))
			goto report;
		stage = "pbus-enter";
		if (s31_worker_rx_pbus_enter(rc))
			goto report;
	}

	stage = "clock-enable";
	if (s31_worker_rx_clock(rc, true))
		goto report;
	clocks++;
	if (p->worker_rx_analog) {
		stage = "pbus-rx-on";
		if (s31_worker_rx_pbus_sequence(rc, s31_rx_pbus_on, ARRAY_SIZE(s31_rx_pbus_on)))
			goto report;
	}
	if (p->worker_rx_noise) {
		stage = "noise-setup";
		for (i = 0; i < ARRAY_SIZE(noise_bits); i++) {
			void __iomem *addr = noise_addr[noise_index[i]];

			noise_saved[i] = readl(addr);
			noise_set[i] = noise_saved[i] | noise_bits[i];
			if (s31_worker_rx_noise_store(rc, addr, i, stage, noise_saved[i],
						      i == 1 ? noise_set[0] : noise_saved[i],
						      noise_set[i], noise_saved[i] != U32_MAX))
				goto report;
		}
	}
	stage = "agc-enable";
	if (s31_worker_rx_agc_store(rc, gate, old, enabled))
		goto report;
	gates++;
	stage = "agc-pulse";
	if (s31_worker_rx_agc_pulse(rc, control, &pulse))
		goto report;

	stage = "observe";
	while (samples < 2) {
		const char *sample = samples ? "active-second" : "active-first";

		if (rc->joint)
			stage = sample;
		if (!s31_worker_rc_check(rc) ||
		    !s31_worker_rx_word_matches(gate, enabled) ||
		    !s31_worker_rx_word_matches(ctrl, control))
			goto report;
		if (p->worker_rx_noise)
			for (i = 1; i < ARRAY_SIZE(noise_bits); i++)
				if (!s31_worker_rx_noise_check(rc, noise_addr[noise_index[i]],
							       i, stage, "readback",
							       noise_saved[i], noise_set[i]))
					goto report;
		if (p->worker_rx_analog && s31_worker_rx_raw_sample(rc, sample))
			goto report;
		if (rc->joint)
			s31_worker_mac_on_rx_check_log(rc, stage);
		if (rc->joint && p->worker_mac_on_rx_state &&
		    !s31_worker_mac_rx_state(rc, stage))
			goto report;
		if (++samples == 1)
			usleep_range(hold, hold + 1000);
	}

	stage = "agc-restore";
	if (s31_worker_rx_agc_store(rc, gate, enabled, old))
		goto report;
	gates++;
	if (p->worker_rx_noise) {
		stage = "noise-restore";
		for (i = ARRAY_SIZE(noise_bits); i-- > 0;) {
			void __iomem *addr = noise_addr[noise_index[i]];

			if (s31_worker_rx_noise_store(rc, addr, i, stage, noise_set[i],
						      noise_set[i], noise_saved[i], true))
				goto report;
		}
	}
	if (p->worker_rx_analog) {
		stage = "pbus-rx-off";
		if (s31_worker_rx_pbus_sequence(rc, s31_rx_pbus_off, ARRAY_SIZE(s31_rx_pbus_off)))
			goto report;
	}
	stage = "clock-restore";
	if (s31_worker_rx_clock(rc, false))
		goto report;
	clocks++;
	if (p->worker_rx_analog) {
		stage = "pbus-exit";
		if (s31_worker_rx_pbus_exit(rc))
			goto report;
	}
	stage = "final";
	if (s31_worker_rx_word_matches(gate, old) &&
	    s31_worker_rx_word_matches(ctrl, control) && s31_worker_rc_check(rc))
		ret = 0;
report:
	if (rc->joint) {
		if (!ret && (p->rx_pbus.commands != 12 || clocks != 2 || gates != 2 ||
			     pulse != 2 || samples != 2 || p->rx_pbus.active ||
			     p->worker_rx_clock_on))
			ret = -EIO;
		if (!ret) {
			s31_worker_mac_on_rx_check_log(rc, stage);
			if (p->worker_mac_on_rx_state && !s31_worker_mac_rx_state(rc, stage))
				ret = -EIO;
		}
		dev_info(p->dev,
			 "S31_MAC_ON_RX outcome=%s stage=%s commands=%u clocks=%u gates=%u pulses=%u samples=%u guard_checks=%u armed=0\n",
			 ret ? "failed" : "restored", stage, p->rx_pbus.commands,
			 clocks, gates, pulse, samples, rc->joint->guard_checks);
		return ret;
	}
	if (p->worker_rx_analog)
		dev_info(p->dev, "S31_RX_ANALOG_RESET_REQUIRED outcome=%s stage=%s commands_verified=%u pbus_latch=%08x pbus_mode=%08x pbus_status=%08x noise=%s\n",
			 ret ? "failed" : "restored", stage, p->rx_pbus.commands, p->rx_pbus.latch,
			 p->rx_pbus.mode, p->rx_pbus.status,
			 !p->worker_rx_noise ? "skipped" : ret ? "unverified" : "verified");
	dev_info(p->dev,
		 "S31_RX_ACTIVE_RESET_REQUIRED generation=%llu outcome=%s stage=%s clock_verified=%u agc_verified=%u pulse_edges=%u samples=%u agc_gate=%08x/%08x agc_ctrl=%08x\n",
		 p->runtime->session.lease.live.generation, ret ? "failed" : "restored",
		 stage, clocks, gates, pulse, samples, old, enabled, control);
	return ret;
}

/* D91 receiving ELF: hal_mac_set_rxbuf_reload_use_hw_beacon_enable. */
#define S31_MAC_RX_HW_BEACON_RELOAD	BIT(27)
#define S31_MAC_RX_ENABLE	BIT(31)
#define S31_MAC_RX_BASE		0x04
#define S31_MAC_RX_D51_DMA	0x2f034000
#define S31_MAC_RX_D51_BASE	0x00034000
#define S31_MAC_RX_WINDOW_HI	0x2f000000

static bool s31_worker_mac_rx_guard(struct s31_rc_trial *rc)
{
	struct s31_prepared_bench *p = rc->p;

	/* WIFI_APB is on and WIFI_MAC is off in this exact clock word. */
	return !p->worker_rx_clock_on && !p->rx_pbus.active &&
	       s31_worker_rc_check(rc) &&
	       readl(p->sys + S31_MODEM_CLK_CONF1) == S31_MAC_RX_CLK1 &&
	       !readl(p->sys + S31_MODEM_RST_CONF) && !readl(p->sys + 0x18) &&
	       s31_worker_rx_word_matches(p->b->fe + 0x890, s31_fe_states[2]);
}

static bool s31_worker_mac_rx_pair(struct s31_rc_trial *rc, void __iomem *reg,
				   u32 *words)
{
	unsigned int i;

	for (i = 0; i < 2; i++) {
		if (!s31_worker_mac_rx_guard(rc))
			return false;
		words[i] = readl(reg);
	}
	return words[0] != U32_MAX && words[0] == words[1];
}

static bool s31_worker_mac_rx_disabled(struct s31_rc_trial *rc,
				       void __iomem *reg, u32 *words)
{
	return s31_worker_mac_rx_pair(rc, reg, words) && words[0] == 0x0005b000;
}

enum s31_mac_snapshot_phase {
	S31_MAC_SNAPSHOT_POLICY,
	S31_MAC_SNAPSHOT_TX,
	S31_MAC_SNAPSHOT_RESPONSE,
};

static const u32 s31_mac_tx_addresses[] = {
	/* lmac_stop_hw_txq supplies q = 0..4, a partial inventory. */
	0x20104d70, 0x20104d60, 0x20104d50, 0x20104d40, 0x20104d30,
	/* hal_disable_mac RMW and hal_mac_init/deinit retention RMW. */
	0x20104c00, 0x20104cac,
};

static const u32 s31_mac_response_addresses[] = {
	/* hal_mac_rx_set_policy: bits 30:31 and bit 16, q = 0..2. */
	0x20104004, 0x2010400c, 0x20104014,
	0x20104060, 0x20104068, 0x20104070,
	/* librftest bb_common: auto_ack_test/tx_ack_init RMW. */
	0x20104ca0,
};

static int s31_worker_mac_snapshot(struct s31_rc_trial *rc, u64 reserve,
				   void __iomem *rx_ctrl, enum s31_mac_snapshot_phase phase)
{
	static const u32 policy_addresses[] = {
		/* hal_mac_rx_set_policy bounds q to 0..2. */
		0x201040d8, 0x201040dc, 0x201040e0,
		/* hal_sniffer_enable and hal_sniffer_rx_set_promis selector 0. */
		0x201040e4, 0x20104c40,
	};
	const u32 *addresses;
	size_t count;
	unsigned int duration;
	const char *label;
	struct s31_prepared_bench *p = rc->p;
	const char *stage = "entry";
	u32 words[ARRAY_SIZE(s31_mac_tx_addresses)][2];
	unsigned int reads[ARRAY_SIZE(s31_mac_tx_addresses)] = {};
	unsigned int i, completed = 0;
	u64 generation = p->runtime->session.lease.live.generation;
	u32 ctrl[2];
	int ret = -EIO;

	switch (phase) {
	case S31_MAC_SNAPSHOT_POLICY:
		addresses = policy_addresses;
		count = ARRAY_SIZE(policy_addresses);
		duration = S31_MAC_POLICY_MS;
		label = "S31_MAC_POLICY";
		break;
	case S31_MAC_SNAPSHOT_TX:
		addresses = s31_mac_tx_addresses;
		count = ARRAY_SIZE(s31_mac_tx_addresses);
		duration = S31_MAC_TX_MS;
		label = "S31_MAC_TX";
		break;
	case S31_MAC_SNAPSHOT_RESPONSE:
		addresses = s31_mac_response_addresses;
		count = ARRAY_SIZE(s31_mac_response_addresses);
		duration = S31_MAC_RESPONSE_MS;
		label = "S31_MAC_RESPONSE";
		break;
	default:
		return -EINVAL;
	}

	memset(words, 0xff, sizeof(words));
	rc->reserve = reserve;
	rc->deadline = ktime_add_us(ktime_get(), duration * 1000);
	if (!s31_worker_bias_time_check(p, reserve + duration, false))
		goto report;

	for (i = 0; i < count; i++) {
		u32 addr = addresses[i];
		void __iomem *reg;

		stage = "claim";
		if (!request_mem_region(addr, sizeof(u32), dev_name(p->dev)))
			goto report;
		stage = "map";
		reg = ioremap(addr, sizeof(u32));
		if (reg) {
			stage = "guard";
			while (reads[i] < 2) {
				if (!s31_worker_mac_rx_disabled(rc, rx_ctrl, ctrl) ||
				    !s31_worker_mac_rx_guard(rc))
					break;
				words[i][reads[i]++] = readl(reg);
			}
			iounmap(reg);
		}
		release_mem_region(addr, sizeof(u32));
		if (reads[i] != 2)
			goto report;
		stage = "pair";
		if (words[i][0] == U32_MAX || words[i][0] != words[i][1])
			goto report;
		completed++;
	}

	stage = "final";
	if (!s31_worker_mac_rx_disabled(rc, rx_ctrl, ctrl) ||
	    !s31_worker_mac_rx_guard(rc))
		goto report;
	stage = "stable";
	ret = 0;

report:
	for (i = 0; i < count; i++) {
		if (phase == S31_MAC_SNAPSHOT_TX) {
			int q = i < 5 ? (int)i : -1;
			bool queue_pair = q >= 0 && i < completed;

			dev_info(p->dev,
				 "S31_MAC_TX_WORD generation=%llu addr=%08x reads=%u pair=%08x/%08x q=%d valid_bit=%d enabled_bit=%d\n",
				 generation, addresses[i], reads[i], words[i][0], words[i][1],
				 q, queue_pair ? (int)!!(words[i][0] & BIT(30)) : -1,
				 queue_pair ? (int)!!(words[i][0] & BIT(31)) : -1);
		} else if (phase == S31_MAC_SNAPSHOT_RESPONSE) {
			dev_info(p->dev,
				 "S31_MAC_RESPONSE_WORD generation=%llu addr=%08x reads=%u pair=%08x/%08x q=%d field=%s\n",
				 generation, addresses[i], reads[i], words[i][0], words[i][1],
				 i < 6 ? (int)(i % 3) : -1,
				 i < 3 ? "policy_bits_30_31" :
				 i < 6 ? "policy_bit_16" : "ack_test_bits_0_1");
		} else {
			dev_info(p->dev,
				 "S31_MAC_POLICY_WORD generation=%llu addr=%08x reads=%u pair=%08x/%08x\n",
				 generation, addresses[i], reads[i], words[i][0], words[i][1]);
		}
	}
	if (phase == S31_MAC_SNAPSHOT_TX)
		dev_info(p->dev,
			 "S31_MAC_TX_RESET_REQUIRED generation=%llu outcome=%s stage=%s completed=%u total=%zu inventory=partial\n",
			 generation, ret ? "failed" : "observed", stage, completed, count);
	else
		dev_info(p->dev,
			 "%s_RESET_REQUIRED generation=%llu outcome=%s stage=%s completed=%u total=%zu\n",
			 label, generation, ret ? "failed" : "observed", stage, completed, count);
	return ret;
}

/* RX CTRL, original list base, and idle next/last use the D52 claim. */
static const u32 s31_mac_clock_rx_expected[] = { 0x0005b000, 0x00800000, 0, 0 };
static const u32 s31_mac_clock_tx_expected[] = { 0, 0, 0, 0, 0, 0, 0x0000e000 };
static const u32 s31_mac_clock_response_expected[] = {
	0x80000000, 0, 0, 0x00010000, 0, 0, 0,
};

#define S31_MAC_CLOCK_RX_WORDS ARRAY_SIZE(s31_mac_clock_rx_expected)
#define S31_MAC_CLOCK_MAC_WORDS (ARRAY_SIZE(s31_mac_tx_addresses) + \
				 ARRAY_SIZE(s31_mac_response_addresses))
#define S31_MAC_CLOCK_WORDS (S31_MAC_CLOCK_RX_WORDS + S31_MAC_CLOCK_MAC_WORDS)
#define S31_MAC_CLOCK_CAC (S31_MAC_CLOCK_RX_WORDS + ARRAY_SIZE(s31_mac_tx_addresses) - 1)

struct s31_mac_clock_sample {
	u32 clock[2];
	u32 words[S31_MAC_CLOCK_WORDS][2];
};

/* Raw clock readback must be possible before the new word is verified. */
static bool s31_worker_mac_clock_live(struct s31_rc_trial *rc)
{
	struct s31_prepared_bench *p = rc->p;
	struct s31_runtime *r = p->runtime;
	struct s31_cal_lease *lease = &r->session.lease;

	return p->worker_mac_clock && p->worker_mac_response &&
	       !p->worker_rx_clock_on && !p->rx_pbus.active &&
	       s31_worker_rc_live(p, rc->tsens) && p->b->granted &&
	       p->b->runtime_owner == p && r->session.handle.owner == &r->session &&
	       !s31_cal_check(lease, r->session.handle) &&
	       lease->phase == S31_CAL_PREPARED &&
	       s31_runtime_clock_grant(p) == 1 &&
	       ktime_before(ktime_get(), rc->deadline) &&
	       s31_worker_bias_time_check(p, rc->reserve, false);
}

static bool s31_worker_mac_clock_guard(struct s31_rc_trial *rc)
{
	struct s31_prepared_bench *p = rc->p;

	return s31_worker_mac_clock_live(rc) && s31_worker_rc_check(rc) &&
	       !readl(p->sys + S31_MODEM_RST_CONF) && !readl(p->sys + 0x18) &&
	       s31_worker_rx_word_matches(p->b->fe + 0x890, s31_fe_states[2]) &&
	       s31_worker_mac_clock_live(rc);
}

/* A stable cAC-only difference permits only the immediate MAC-off edge. */
static int s31_worker_mac_clock_sample(struct s31_rc_trial *rc, void __iomem **regs,
				       struct s31_mac_clock_sample *sample,
				       const u32 *expected)
{
	struct s31_prepared_bench *p = rc->p;
	unsigned int i, pass;
	bool cac_changed = false;

	for (pass = 0; pass < 2; pass++) {
		if (!s31_worker_mac_clock_live(rc))
			return -EIO;
		sample->clock[pass] = readl(p->sys + S31_MODEM_CLK_CONF1);
	}
	if (sample->clock[0] != s31_prepared_clk1(p) ||
	    sample->clock[0] == U32_MAX || sample->clock[0] != sample->clock[1] ||
	    !s31_worker_mac_clock_guard(rc))
		return -EIO;

	for (i = 0; i < S31_MAC_CLOCK_WORDS; i++) {
		u32 *pair = sample->words[i];

		for (pass = 0; pass < 2; pass++) {
			if (!s31_worker_mac_clock_live(rc))
				return -EIO;
			pair[pass] = readl(regs[i]);
		}
		if (pair[0] == U32_MAX || pair[0] != pair[1])
			return -EIO;
		if (pair[0] != expected[i]) {
			/* cAC is the last D54 word. Check every other word. */
			if (i != S31_MAC_CLOCK_CAC ||
			    p->mac_clock_attempted != 2)
				return -EIO;
			cac_changed = true;
		}
	}

	if (!s31_worker_mac_clock_guard(rc))
		return -EIO;
	return cac_changed ? -EAGAIN : 0;
}

/*
 * Fourth context high words and filter, RX end/list address, and
 * production sniffer controls. Cached S31 HAL reads each as a word.
 */
#define S31_MAC_RX_POLICY_ADDR		0x201040e4
#define S31_MAC_RX_POLICY_BASELINE	0x0001e7c0

static const u32 s31_mac_rx_survey_addresses[] = {
	0x2010401c, 0x20104078, S31_MAC_RX_POLICY_ADDR, 0x201040a8,
	0x20104c40, 0x201040fc, 0x20104100, 0x20104108, 0x20104c70,
};

#define S31_MAC_RX_SURVEY_WORDS ARRAY_SIZE(s31_mac_rx_survey_addresses)

static bool s31_worker_mac_rx_survey(struct s31_rc_trial *rc, void __iomem **regs,
				     u32 pairs[][2])
{
	unsigned int i, pass;
	bool stable = true;

	for (i = 0; i < S31_MAC_RX_SURVEY_WORDS; i++) {
		for (pass = 0; pass < 2; pass++) {
			if (!s31_worker_mac_clock_live(rc))
				return false;
			pairs[i][pass] = readl(regs[S31_MAC_CLOCK_WORDS + i]);
		}
		if (pairs[i][0] == U32_MAX || pairs[i][0] != pairs[i][1])
			stable = false;
	}
	return s31_worker_mac_clock_guard(rc) && stable;
}

/* D57 measured clock-on survey and D52 window/event baseline. */
static const u32 s31_mac_on_survey_expected[] = {
	0, 0, S31_MAC_RX_POLICY_BASELINE, 0, 0, 0x87800000, 0x87800000, 0x87800000,
	S31_MAC_RX_WINDOW_HI,
};

static const u32 s31_mac_on_extra_addresses[] = {
	0x20104c68, 0x20104c6c, 0x20104c48,
};

static const u32 s31_mac_on_extra_expected[] = { 0x0007ffff, 0, 0 };

enum s31_mac_on_stage {
	S31_MAC_ON_BEFORE_FORWARD,
	S31_MAC_ON_AFTER_FORWARD,
	S31_MAC_ON_BEFORE_INVERSE,
	S31_MAC_ON_AFTER_INVERSE,
	S31_MAC_ON_STAGES,
};

#define S31_MAC_ON_WORDS (S31_MAC_CLOCK_WORDS + S31_MAC_RX_SURVEY_WORDS + \
			  ARRAY_SIZE(s31_mac_on_extra_expected))

enum s31_mac_reload_index {
	S31_MAC_RELOAD_CTRL = 0,
	S31_MAC_RELOAD_BASE = 1,
	S31_MAC_RELOAD_NEXT = 2,
	S31_MAC_RELOAD_LAST = 3,
	S31_MAC_RELOAD_WINDOW = S31_MAC_CLOCK_WORDS + S31_MAC_RX_SURVEY_WORDS,
	S31_MAC_RELOAD_SIZE,
	S31_MAC_RELOAD_EVENT,
	S31_MAC_RX_POLICY = S31_MAC_CLOCK_WORDS + 2,
};

#define S31_MAC_RELOAD_CMD	BIT(0)
#define S31_MAC_RELOAD_POLLS	16

struct s31_mac_on_sample {
	u32 clock[2];
	u32 pairs[S31_MAC_ON_WORDS][2];
	unsigned int sampled;
	bool descriptors_checked, descriptors_match;
};

static bool s31_worker_mac_on_sample(struct s31_rc_trial *rc, void __iomem **regs,
				     struct s31_mac_on_sample *sample, const u32 *expected,
				     const u8 *cpu, u32 dma, bool forward, u32 *raw_base)
{
	struct s31_prepared_bench *p = rc->p;
	u8 desc[2][S31_RX_DMA_DESC_BYTES], fresh[S31_RX_DMA_DESC_BYTES];
	unsigned int i, pass;

	memset(sample->pairs, 0xff, sizeof(sample->pairs));
	if (p->mac_clock_attempted != 2 || p->mac_clock_verified != 2 ||
	    !s31_worker_mac_clock_guard(rc))
		return false;

	for (pass = 0; pass < 2; pass++) {
		if (!s31_worker_mac_clock_live(rc))
			return false;
		sample->clock[pass] = readl(p->sys + S31_MODEM_CLK_CONF1);
		if (sample->clock[pass] != s31_mac_clock_words[2])
			return false;
	}
	for (i = 0; i < ARRAY_SIZE(sample->pairs); i++) {
		u32 *pair = sample->pairs[i];

		sample->sampled = i + 1;
		for (pass = 0; pass < 2; pass++) {
			if (!s31_worker_mac_clock_live(rc))
				return false;
			pair[pass] = readl(regs[i]);
		}
		if (pair[0] != pair[1])
			return false;
		if (i == S31_MAC_RX_BASE / sizeof(u32) && forward) {
			if (pair[0] != dma &&
			    (dma != S31_MAC_RX_D51_DMA || pair[0] != S31_MAC_RX_D51_BASE))
				return false;
			*raw_base = pair[0];
		} else if (pair[0] != expected[i]) {
			return false;
		}
	}

	if (!s31_rx_dma_build_capacity(fresh, dma, dma + S31_RX_DMA_DESC_BYTES,
				       rc->p->rx_dma_capacity))
		return false;
	dma_rmb();
	for (pass = 0; pass < ARRAY_SIZE(desc); pass++)
		for (i = 0; i < sizeof(fresh); i++)
			desc[pass][i] = READ_ONCE(cpu[i]);
	sample->descriptors_checked = true;
	sample->descriptors_match = !memcmp(desc[0], fresh, sizeof(fresh)) &&
				    !memcmp(desc[1], fresh, sizeof(fresh));
	return sample->descriptors_match && s31_worker_mac_clock_guard(rc);
}

static bool s31_worker_mac_on_base(struct s31_rc_trial *rc, void __iomem **regs,
				   struct s31_mac_on_sample *samples, u32 *expected,
				   const u8 *cpu, dma_addr_t dma, u32 *encoding)
{
	struct s31_prepared_bench *p = rc->p;
	const unsigned int base = S31_MAC_RX_BASE / sizeof(u32);
	u32 raw_base;

	if (!cpu || !s31_rx_dma_range(dma, S31_RX_DMA_BYTES) ||
	    (dma & GENMASK(31, 20)) != S31_MAC_RX_WINDOW_HI ||
	    p->mac_on_base_attempted || p->mac_on_base_verified ||
	    !s31_worker_mac_on_sample(rc, regs, &samples[S31_MAC_ON_BEFORE_FORWARD],
				      expected, cpu, dma, false, &raw_base))
		return false;

	dma_wmb();
	if (!s31_worker_mac_clock_guard(rc))
		return false;
	p->mac_on_base_attempted = 1;
	writel(dma, regs[base]);
	if (!s31_worker_mac_on_sample(rc, regs, &samples[S31_MAC_ON_AFTER_FORWARD],
				      expected, cpu, dma, true, &raw_base))
		return false;
	p->mac_on_base_verified = 1;
	*encoding = raw_base;

	expected[base] = raw_base;
	if (!s31_worker_mac_on_sample(rc, regs, &samples[S31_MAC_ON_BEFORE_INVERSE],
				      expected, cpu, dma, false, &raw_base))
		return false;
	expected[base] = s31_mac_clock_rx_expected[base];
	p->mac_on_base_attempted = 2;
	writel(expected[base], regs[base]);
	if (!s31_worker_mac_on_sample(rc, regs, &samples[S31_MAC_ON_AFTER_INVERSE],
				      expected, cpu, dma, false, &raw_base))
		return false;
	p->mac_on_base_verified = 2;
	return true;
}

/* Joint only: the RX FE and PBUS state is checked by the original RC guard. */
static bool s31_worker_mac_on_rx_access(const struct s31_rc_trial *rc)
{
	struct s31_prepared_bench *p = rc->p;
	struct s31_runtime *r = p->runtime;
	struct s31_cal_lease *lease = &r->session.lease;

	return rc->joint && p->worker_mac_on_rx_analog && p->worker_mac_on_base &&
	       p->worker_mac_clock && p->worker_rx_analog && !p->worker_rx_noise &&
	       p->mac_clock_attempted == 2 && p->mac_clock_verified == 2 &&
	       p->mac_on_base_attempted == 2 && p->mac_on_base_verified == 2 &&
	       p->b->granted && p->b->runtime_owner == p &&
	       r->session.handle.owner == &r->session &&
	       !s31_cal_check(lease, r->session.handle) &&
	       lease->phase == S31_CAL_PREPARED && s31_runtime_clock_grant(p) == 1 &&
	       ktime_before(ktime_get(), rc->deadline) &&
	       s31_worker_bias_time_check(p, rc->reserve, false) &&
	       s31_worker_rc_live(p, rc->tsens) &&
	       s31_worker_rx_word_matches(p->sys + S31_MODEM_RST_CONF, 0);
}

static bool s31_d75_scope(const struct s31_rc_trial *rc)
{
	const struct s31_d75_window *d75 = rc->d75;
	const struct s31_prepared_bench *p = rc->p;

	lockdep_assert_held(&s31_icg_bench_lock);
	return d75 && p->worker_mac_on_rx_d75 && p->worker_mac_on_rx_d74 &&
	       p->worker_mac_on_rx_d73 && p->worker_mac_on_rx_d72 &&
	       p->worker_mac_on_rx_d71 && !p->worker_mac_on_rx_coex &&
	       rc->joint && rc->rx_window && rc->rx_window == d75->reload &&
	       p->runtime->session.lease.live.generation == d75->generation;
}

static void s31_d75_read_pair(void __iomem *reg, struct s31_d75_pair *pair)
{
	pair->at = ktime_get();
	pair->words[0] = readl(reg);
	pair->words[1] = readl(reg);
}

static bool s31_d75_pair_is(const struct s31_d75_pair *pair, u32 word)
{
	return pair->at && pair->words[0] == word && pair->words[1] == word;
}

static bool s31_d75_bb_read(const struct s31_rc_trial *rc, struct s31_d75_pair *sample)
{
	struct s31_d75_window *d75 = rc->d75;
	void __iomem *bb = rc->p->sys + S31_D75_BB_OFFSET;
	struct s31_d75_pair pair;
	u32 expected;

	if (!d75)
		return s31_worker_rx_word_matches(bb, 0);
	if (!s31_d75_scope(rc) || d75->bad_bb.at)
		return false;

	/* Edge-local callers carry a freshly discovered exact endpoint. */
	expected = d75->active ? S31_D75_BB_RX : 0;
	if (rc->d75_candidate) {
		if (!s31_d75_pair_is(rc->d75_candidate, 0) &&
		    !s31_d75_pair_is(rc->d75_candidate, S31_D75_BB_RX))
			return false;
		expected = rc->d75_candidate->words[0];
	}
	s31_d75_read_pair(bb, &pair);
	if (sample)
		*sample = pair;
	if (s31_d75_pair_is(&pair, expected))
		return true;
	d75->bad_bb = pair;
	return false;
}

static bool s31_d75_bb_live(const struct s31_rc_trial *rc)
{
	return s31_d75_bb_read(rc, NULL);
}

static bool s31_worker_mac_on_rx_live(const struct s31_rc_trial *rc)
{
	return s31_worker_mac_on_rx_access(rc) && s31_d75_bb_live(rc) &&
	       s31_worker_rx_word_matches(rc->p->sys + S31_MODEM_CLK_CONF1,
					  s31_mac_clock_words[2]);
}

static bool s31_worker_mac_on_rx_guard(const struct s31_rc_trial *rc)
{
	struct s31_mac_on_rx *joint = rc->joint;
	struct s31_prepared_bench *p = rc->p;
	const struct s31_rx_pbus_journal *j = &p->rx_pbus;
	unsigned int i, pass;
	u32 word;

	if (!joint->regs || !joint->expected ||
	    s31_worker_fe_rx_word(p) & GENMASK(17, 16) ||
	    (j->active && ((j->words[3] & GENMASK(8, 0)) ||
			   (j->words[4] & GENMASK(17, 9)))))
		return false;

	for (i = 0; i < S31_MAC_ON_WORDS; i++) {
		for (pass = 0; pass < 2; pass++) {
			if (!s31_worker_mac_on_rx_live(rc))
				return false;
			word = readl(joint->regs[i]);
			/* The command can self-clear and update only these observations. */
			if (joint->reload_state != S31_MAC_RELOAD_INACTIVE) {
				if (word == U32_MAX)
					return false;
				if (i == S31_MAC_RELOAD_NEXT || i == S31_MAC_RELOAD_LAST ||
				    i == S31_MAC_RELOAD_EVENT)
					continue;
				if (i == S31_MAC_RELOAD_CTRL &&
				    joint->reload_state == S31_MAC_RELOAD_POLL &&
				    word == (joint->expected[i] | S31_MAC_RELOAD_CMD))
					continue;
			}
			if (word != joint->expected[i])
				return false;
		}
		if (i == 0)
			joint->ctrl = word;
		if (i == S31_MAC_RX_BASE / sizeof(u32))
			joint->base = word;
	}
	if (!s31_worker_mac_on_rx_live(rc) ||
	    (joint->agc_tracked &&
	     (!s31_worker_rx_word_matches(p->b->rx_agc + S31_RX_AGC_GATE, joint->gate) ||
	      !s31_worker_rx_word_matches(p->b->rx_agc + S31_RX_AGC_CTRL, joint->agc))) ||
	    !s31_worker_mac_on_rx_live(rc))
		return false;
	joint->clock = s31_mac_clock_words[2];
	joint->guard_checks++;
	return true;
}

/* Exact word loads in the cached HAL RX end-info and trigger-flow getters. */
static const u32 s31_mac_rx_state_addresses[] = {
	0x20104e30, 0x20104e34, 0x201043bc, 0x201043b8, 0x201043b4, 0x20104cb4,
};

static bool s31_worker_mac_rx_state(struct s31_rc_trial *rc, const char *stage)
{
	struct s31_mac_on_rx *joint = rc->joint;
	unsigned int i, pass;

	for (i = 0; i < ARRAY_SIZE(s31_mac_rx_state_addresses); i++) {
		u32 pair[2];
		bool guarded;

		if (!s31_worker_rc_check(rc))
			return false;
		for (pass = 0; pass < ARRAY_SIZE(pair); pass++) {
			if (!s31_worker_mac_on_rx_live(rc))
				return false;
			pair[pass] = readl(joint->state_regs[i]);
		}
		guarded = s31_worker_rc_check(rc);
		dev_info(rc->p->dev, "S31_MAC_RX_STATE_WORD stage=%s addr=%08x pair=%08x/%08x\n",
			 stage, s31_mac_rx_state_addresses[i], pair[0], pair[1]);
		if (!guarded || pair[0] == U32_MAX || pair[0] != pair[1])
			return false;
		joint->state_pairs++;
	}
	joint->state_checkpoints++;
	return true;
}

static int s31_worker_mac_on_rx_trial(struct s31_rc_trial *rc, struct s31_mac_on_rx *joint)
{
	ktime_t combined = rc->deadline;
	ktime_t deadline = ktime_add_us(ktime_get(), S31_MAC_ON_RX_ANALOG_MS * 1000);
	u64 reserve = rc->reserve;
	int ret;

	if (rc->joint)
		return -EIO;
	rc->deadline = min(deadline, combined);
	rc->joint = joint;
	ret = s31_worker_rx_observe(rc, reserve);
	rc->joint = NULL;
	rc->deadline = combined;
	rc->reserve = reserve;
	return ret;
}

static const u32 s31_mac_reload_format_addresses[] = { 0x2010407c, 0x20104098 };
static const u32 s31_mac_reload_format_masks[] = { GENMASK(7, 0), BIT(23) };
static const u32 s31_mac_reload_format_baseline[] = { 0x1000000c, 0x00280100 };

/* Production RX policy and TX/response-related inventory. */
static const u32 s31_mac_tx_isolation_addresses[] = {
	0x201040d8, 0x201040dc, 0x201040e0, 0x20104104, 0x20104114, 0x20104118,
	0x20104c80, 0x20104c8c, 0x20104c98, 0x20104cbc, 0x20104e04,
};

struct s31_mac_reload {
	void __iomem *regs[ARRAY_SIZE(s31_mac_reload_format_addresses)];
	u32 format[ARRAY_SIZE(s31_mac_reload_format_addresses)];
	unsigned int claimed, attempted, verified, polls;
	bool format_attempted, format_verified, complete;
	bool d92_set_attempted, d92_set_verified;
	bool d92_restore_attempted, d92_restore_verified;
	const char *enable_stage;
	unsigned int enable_attempted, enable_verified, enable_checkpoints;
	void __iomem *tx_regs[ARRAY_SIZE(s31_mac_tx_isolation_addresses)];
	u32 tx_before[ARRAY_SIZE(s31_mac_tx_isolation_addresses)];
	const char *tx_stage;
	unsigned int tx_claimed, tx_checkpoints, tx_pairs;
};

static bool s31_worker_mac_reload_pair(const struct s31_rc_trial *rc, void __iomem *reg,
				       u32 addr, u32 *value, bool log, const char *enable_stage)
{
	u32 pair[2];
	unsigned int pass;

	for (pass = 0; pass < ARRAY_SIZE(pair); pass++) {
		if (!s31_worker_mac_on_rx_live(rc))
			return false;
		pair[pass] = readl(reg);
		if (!s31_worker_mac_on_rx_live(rc))
			return false;
	}
	if (enable_stage)
		dev_info(rc->p->dev, "S31_MAC_RX_ENABLE_WORD stage=%s addr=%08x pair=%08x/%08x\n",
			 enable_stage, addr, pair[0], pair[1]);
	else if (log)
		dev_info(rc->p->dev, "S31_MAC_RX_RELOAD_WORD addr=%08x pair=%08x/%08x\n",
			 addr, pair[0], pair[1]);
	*value = pair[0];
	return pair[0] != U32_MAX && pair[0] == pair[1];
}

static bool s31_worker_mac_reload_formats(const struct s31_rc_trial *rc,
					  struct s31_mac_reload *reload, bool initial)
{
	unsigned int i;
	bool valid = true;

	for (i = 0; i < ARRAY_SIZE(reload->regs); i++) {
		u32 word;

		if (!s31_worker_mac_reload_pair(rc, reload->regs[i],
						s31_mac_reload_format_addresses[i],
						&word, initial, NULL)) {
			valid = false;
			continue;
		}
		if (initial) {
			reload->format[i] = word;
			if (rc->p->worker_mac_on_rx_format &&
			    word != s31_mac_reload_format_baseline[i])
				valid = false;
		}
		if (word != reload->format[i])
			valid = false;
		if (word & s31_mac_reload_format_masks[i] &&
		    !(rc->p->worker_mac_on_rx_format && !i &&
		      !reload->format_attempted &&
		      word == s31_mac_reload_format_baseline[0]))
			valid = false;
	}
	return valid;
}

static bool s31_worker_mac_reload_guard(struct s31_rc_trial *rc, struct s31_mac_reload *reload)
{
	/* The clock guard includes the joint RC guard and exact FE=00800a50. */
	return s31_worker_mac_clock_guard(rc) &&
	       s31_worker_mac_reload_formats(rc, reload, false) &&
	       s31_worker_mac_clock_live(rc);
}

static bool s31_worker_mac_reload_desc(const u8 *cpu, u32 dma,
				       struct s31_rc_trial *rc, bool check_live)
{
	u8 fresh[S31_RX_DMA_DESC_BYTES];
	unsigned int i, pass;

	if (!s31_rx_dma_build_capacity(fresh, dma, dma + S31_RX_DMA_DESC_BYTES,
				       rc->p->rx_dma_capacity))
		return false;
	for (pass = 0; pass < 2; pass++) {
		dma_rmb();
		for (i = 0; i < sizeof(fresh); i++)
			if ((check_live && !s31_worker_mac_on_rx_live(rc)) ||
			    READ_ONCE(cpu[i]) != fresh[i])
				return false;
	}
	return true;
}

static int s31_worker_mac_reload_trial(struct s31_rc_trial *rc, struct s31_mac_reload *reload,
				       u32 *expected, const u8 *cpu, dma_addr_t dma,
				       u32 encoding, const char **stage)
{
	static const struct {
		unsigned int index;
		u32 addr, value;
		const char *stage;
	} stores[] = {
		{ S31_MAC_RELOAD_WINDOW, 0x20104c68, 0x000fffff, "window" },
		{ S31_MAC_RELOAD_SIZE, 0x20104c6c, 4, "size" },
		{ S31_MAC_RELOAD_BASE, 0x20104084, 0, "base" },
		{ S31_MAC_RELOAD_CTRL, 0x20104080, 0x0005b001, "reload" },
	};
	static const struct {
		unsigned int index;
		u32 addr;
	} result[] = {
		{ S31_MAC_RELOAD_CTRL, 0x20104080 },
		{ S31_MAC_RELOAD_NEXT, 0x20104088 },
		{ S31_MAC_RELOAD_LAST, 0x2010408c },
		{ S31_MAC_RELOAD_EVENT, 0x20104c48 },
	};
	struct s31_mac_on_rx *joint = rc->joint;
	unsigned int i;

	*stage = "preflight";
	if (joint->state_checkpoints != S31_MAC_ON_STAGES ||
	    joint->state_pairs != S31_MAC_ON_STAGES * ARRAY_SIZE(s31_mac_rx_state_addresses) ||
	    !s31_worker_mac_clock_guard(rc))
		return -EIO;
	*stage = "format";
	if (!s31_worker_mac_reload_formats(rc, reload, true))
		return -EIO;
	*stage = "descriptors";
	if (!s31_worker_mac_reload_desc(cpu, dma, rc, false))
		return -EIO;

	for (i = 0; i < ARRAY_SIZE(stores); i++) {
		unsigned int index = stores[i].index;
		u32 value = index == S31_MAC_RELOAD_BASE ? (u32)dma : stores[i].value;

		/* mac_rxbuf_init clears the format low byte before publishing base. */
		if (index == S31_MAC_RELOAD_BASE && rc->p->worker_mac_on_rx_format) {
			*stage = "format-prep";
			if (reload->attempted != 2 || reload->verified != 2 ||
			    reload->format[0] != s31_mac_reload_format_baseline[0] ||
			    reload->format_attempted ||
			    !s31_worker_mac_reload_guard(rc, reload) ||
			    !s31_worker_mac_reload_desc(cpu, dma, rc, false) ||
			    !s31_worker_mac_on_rx_live(rc))
				return -EIO;
			reload->format_attempted = true;
			dev_info(rc->p->dev,
				 "S31_MAC_RX_FORMAT_STORE addr=2010407c from=1000000c to=10000000\n");
			reload->format[0] &= ~s31_mac_reload_format_masks[0];
			writel(reload->format[0], reload->regs[0]);
			if (!s31_worker_mac_reload_guard(rc, reload) ||
			    !s31_worker_mac_reload_desc(cpu, dma, rc, false) ||
			    !s31_worker_mac_on_rx_live(rc))
				return -EIO;
			reload->format_verified = true;
		}
		*stage = stores[i].stage;
		if (!s31_worker_mac_reload_guard(rc, reload) ||
		    !s31_worker_mac_reload_desc(cpu, dma, rc, false) ||
		    !s31_worker_mac_on_rx_live(rc))
			return -EIO;
		dev_info(rc->p->dev, "S31_MAC_RX_RELOAD_STORE attempt=%u addr=%08x value=%08x\n",
			 ++reload->attempted, stores[i].addr, value);
		if (index == S31_MAC_RELOAD_BASE || index == S31_MAC_RELOAD_CTRL)
			dma_wmb();
		writel(value, joint->regs[index]);
		if (index == S31_MAC_RELOAD_CTRL) {
			joint->reload_state = S31_MAC_RELOAD_POLL;
			break;
		}
		expected[index] = index == S31_MAC_RELOAD_BASE ? encoding : value;
		if (!s31_worker_mac_reload_guard(rc, reload) ||
		    !s31_worker_mac_reload_desc(cpu, dma, rc, false))
			return -EIO;
		reload->verified++;
	}

	*stage = "poll";
	while (reload->polls < S31_MAC_RELOAD_POLLS) {
		reload->polls++;
		if (!s31_worker_mac_reload_guard(rc, reload))
			return -EIO;
		if (!(joint->ctrl & S31_MAC_RELOAD_CMD))
			break;
	}
	if (joint->ctrl & S31_MAC_RELOAD_CMD)
		return -ETIMEDOUT;

	*stage = "post-reload";
	joint->reload_state = S31_MAC_RELOAD_CLEARED;
	for (i = 0; i < ARRAY_SIZE(result); i++) {
		unsigned int index = result[i].index;
		u32 word;

		if (!s31_worker_mac_reload_pair(rc, joint->regs[index], result[i].addr,
						&word, true, NULL) ||
		    (index == S31_MAC_RELOAD_CTRL && word != expected[index]))
			return -EIO;
	}
	if (!s31_worker_mac_reload_desc(cpu, dma, rc, false) ||
	    !s31_worker_mac_reload_guard(rc, reload))
		return -EIO;
	reload->verified++;
	reload->complete = true;
	*stage = "complete";
	return 0;
}

static bool s31_worker_mac_tx_isolation(struct s31_rc_trial *rc,
					struct s31_mac_reload *reload)
{
	unsigned int i, pass;

	reload->tx_stage = reload->enable_stage;
	if (!s31_worker_mac_reload_guard(rc, reload))
		return false;

	for (i = 0; i < ARRAY_SIZE(s31_mac_tx_isolation_addresses); i++) {
		u32 pair[2];

		for (pass = 0; pass < ARRAY_SIZE(pair); pass++) {
			if (!s31_worker_mac_on_rx_live(rc))
				return false;
			pair[pass] = readl(reload->tx_regs[i]);
			if (!s31_worker_mac_on_rx_live(rc))
				return false;
		}
		dev_info(rc->p->dev,
			 "S31_MAC_TX_ISOLATION_WORD stage=%s addr=%08x pair=%08x/%08x\n",
			 reload->tx_stage, s31_mac_tx_isolation_addresses[i],
			 pair[0], pair[1]);
		if (pair[0] == U32_MAX || pair[0] != pair[1] ||
		    (reload->tx_checkpoints && pair[0] != reload->tx_before[i]))
			return false;
		reload->tx_before[i] = pair[0];
		reload->tx_pairs++;
	}

	if (!s31_worker_mac_reload_guard(rc, reload))
		return false;
	reload->tx_checkpoints++;
	reload->tx_stage = "d63";
	return true;
}

static bool s31_worker_mac_rx_enable_checkpoint(struct s31_rc_trial *rc,
						struct s31_mac_reload *reload,
						const u8 *cpu, dma_addr_t dma)
{
	static const struct {
		unsigned int index;
		u32 addr;
	} words[] = {
		{ S31_MAC_RELOAD_CTRL, 0x20104080 },
		{ S31_MAC_RELOAD_NEXT, 0x20104088 },
		{ S31_MAC_RELOAD_LAST, 0x2010408c },
		{ S31_MAC_RELOAD_EVENT, 0x20104c48 },
	};
	struct s31_mac_on_rx *joint = rc->joint;
	unsigned int i;

	if (!s31_worker_mac_reload_guard(rc, reload))
		return false;
	for (i = 0; i < ARRAY_SIZE(words); i++) {
		unsigned int index = words[i].index;
		u32 word;

		if (!s31_worker_mac_reload_pair(rc, joint->regs[index], words[i].addr,
						&word, false, reload->enable_stage) ||
		    (index == S31_MAC_RELOAD_CTRL && word != joint->expected[index]))
			return false;
	}
	if (rc->p->worker_mac_on_tx_isolation && !s31_worker_mac_tx_isolation(rc, reload))
		return false;
	if (!s31_worker_mac_reload_desc(cpu, dma, rc, true) ||
	    !s31_worker_mac_reload_guard(rc, reload) ||
	    !s31_worker_mac_on_rx_live(rc))
		return false;
	reload->enable_checkpoints++;
	return true;
}

static int s31_worker_mac_rx_enable_trial(struct s31_rc_trial *rc,
					  struct s31_mac_reload *reload, u32 *expected,
					  const u8 *cpu, dma_addr_t dma, u32 encoding)
{
	static const char * const stages[] = { "before", "active", "after" };
	static const u32 ctrl[] = { 0x0005b000, 0x8005b000, 0x0005b000 };
	struct s31_mac_on_rx *joint = rc->joint;
	unsigned int i;

	reload->enable_stage = "preflight";
	if (!reload->complete || !reload->format_verified ||
	    reload->attempted != 4 || reload->verified != 4 ||
	    reload->format[0] != 0x10000000 || reload->format[1] != 0x00280100 ||
	    joint->reload_state != S31_MAC_RELOAD_CLEARED ||
	    encoding == U32_MAX || expected[S31_MAC_RELOAD_BASE] != encoding ||
	    expected[S31_MAC_RELOAD_CTRL] != ctrl[0])
		return -EIO;

	for (i = 0; i < ARRAY_SIZE(stages); i++) {
		reload->enable_stage = stages[i];
		if (!s31_worker_mac_rx_enable_checkpoint(rc, reload, cpu, dma))
			return -EIO;
		reload->enable_verified = i;
		if (i == ARRAY_SIZE(stages) - 1)
			break;

		/* The inverse is allowed only after the complete active checkpoint. */
		if (!i)
			dma_wmb();
		if (!s31_worker_mac_on_rx_live(rc))
			return -EIO;
		dev_info(rc->p->dev, "S31_MAC_RX_ENABLE_STORE attempt=%u addr=20104080 value=%08x\n",
			 ++reload->enable_attempted, ctrl[i + 1]);
		if (!s31_worker_mac_on_rx_live(rc))
			return -EIO;
		writel(ctrl[i + 1], joint->regs[S31_MAC_RELOAD_CTRL]);
		expected[S31_MAC_RELOAD_CTRL] = ctrl[i + 1];
	}
	reload->enable_stage = "complete";
	return 0;
}

#define S31_MAC_RX_WINDOW_US	200000
#define S31_D71_INVERSE_RESERVE_MS 500
/* D71 measured ~106 ms per paired edge and ~516 ms beyond the RX hold. */
#define S31_D72_GATE_EDGE_RESERVE_MS 250
#define S31_D72_POST_RX_RESERVE_MS 750
#define S31_D73_COEX_EDGE_RESERVE_MS 250
#define S31_D74_MPDU_ADDR	0x2010430c
#define S31_D78_BRX_ADDR	0x20104314
#define S31_D78_BRX_MASK	GENMASK(9, 0)
#define S31_D75_SET_MS		350
#define S31_D75_INVERSE_MS	500
#define S31_D74_SAMPLE_MS	125
#define S31_D74_INVERSE_MS	(S31_D71_INVERSE_RESERVE_MS + \
				 S31_D72_GATE_EDGE_RESERVE_MS + S31_D73_COEX_EDGE_RESERVE_MS)
#define S31_MAC_RX_WINDOW_BYTES	128
#define S31_MAC_RX_FE_FORCED_OFF	0x4080ca50
#define S31_MAC_RX_FE_RELEASED	0x4080c850

struct s31_mac_rx_window_sample {
	u8 desc[S31_RX_DMA_DESC_BYTES];
	u8 data[S31_RX_DMA_COUNT][S31_MAC_RX_WINDOW_BYTES];
	u16 tail_nonzero[S31_RX_DMA_COUNT];
};

enum s31_rx_phy_phase {
	S31_RX_PHY_PRE,
	S31_RX_PHY_POST_RX,
	S31_RX_PHY_POST_WINDOW,
	S31_RX_PHY_PHASES,
};

/* Fixed v1 vector in PMU, SYSCON, LPCON, ANA master order. */
static const u16 s31_rx_phy_pmu[] = {
	0x01c, S31_RF_PWC, S31_PMU_CLK_STATE0, 0x1cc, 0x1d0, 0x1d4, 0x208,
};

static const u16 s31_rx_phy_sys[] = { 0x04, 0x0c, S31_MODEM_CLK_CONF1 };
static const u16 s31_rx_phy_lp[] = { S31_LPCON_CLK_CONF, 0x20 };
static const u16 s31_rx_phy_ana[] = { 0x00, 0x04, 0x18, S31_ANA_CONF1, S31_ANA_CONF2 };

#define S31_RX_PHY_LPCON_CLK (ARRAY_SIZE(s31_rx_phy_pmu) + ARRAY_SIZE(s31_rx_phy_sys))
#define S31_RX_PHY_WORDS (S31_RX_PHY_LPCON_CLK + ARRAY_SIZE(s31_rx_phy_lp) + \
			  ARRAY_SIZE(s31_rx_phy_ana))

#define S31_LP_AON_ROOT_CLK_CONF    0x000
#define S31_LP_AON_CLK_PO_EN        0x004
/* LP_ACTIVE in the HAL, HP_SLEEP_LP_CK_POWER in the register header. */
#define S31_PMU_LP_ACTIVE_CK_POWER  0x0d0

struct s31_rx_lp_root_snapshot {
	u32 root, probe, power;
};

#define S31_TIMG_SAMPLES 5
#define S31_TIMG_CALICFG 0x68
#define S31_TIMG_CALICFG_RDY BIT(15)
#define S31_TIMG_CALICFG1 0x6c
#define S31_TIMG_CALICFG2 0x80
#define S31_TIMG_TIMEOUT_CONFIG 0xffffff98

struct s31_rx_timg_snapshot {
	ktime_t begin, end;
	const char *reason;
	u32 access[4][5];
	u32 config[2][8];
	u32 raw[S31_TIMG_SAMPLES], timeout[S31_TIMG_SAMPLES];
	unsigned int samples;
	bool valid, changed;
};

struct s31_d71_words {
	u32 route, gate, force, map, ctrl, root, probe, power, fe;
};

struct s31_d71_pair {
	struct s31_d71_words words[2];
	ktime_t begin, end;
	unsigned int reads;
	bool valid;
};

struct s31_d71_edge {
	struct s31_d71_pair before, after;
	ktime_t begin, store, end;
	bool verified;
};

struct s31_rx_phy_snapshot {
	ktime_t timestamp;
	const char *reason;
	u32 valid;
	u32 words[S31_RX_PHY_WORDS];
	u32 lp_route;
	const char *lp_route_reason;
	bool lp_route_valid;
	struct s31_rx_lp_root_snapshot lp_root;
	const char *lp_root_reason;
	bool lp_root_valid;
	struct s31_rx_timg_snapshot timg;
	struct s31_d71_pair d71;
};

struct s31_d74_sample {
	ktime_t begin, end, cutoff;
	s64 local_ns, session_ms;
	const char *reason;
	u32 word;
	bool attempted, read, valid, pre_guard, post_guard;
};

struct s31_d78_sample {
	void __iomem *reg;
	const char *map_reason;
	ktime_t mpdu_begin, mpdu_end, brx_begin, brx_end;
	u32 word;
	bool read;
};

struct s31_d74_observer {
	struct s31_d78_sample brx;
	void __iomem *reg;
	const char *map_reason;
	u64 generation;
	struct s31_d74_sample samples[2];
};

struct s31_mac_rx_window {
	struct s31_mac_rx_window_sample before, after[2];
	struct s31_rx_phy_snapshot phy[S31_RX_PHY_PHASES];
	struct s31_d71_edge d71_set, d71_restore;
	struct s31_d71_edge d72_set, d72_restore;
	struct s31_d74_observer mpdu;
	struct s31_d75_window d75;
	struct s31_d71_edge d73_set, d73_restore;
};

static bool s31_worker_mac_rx_window_inventory(const struct s31_rc_trial *rc)
{
	struct s31_mac_reload *reload = rc->rx_window;
	unsigned int i;

	if (!s31_worker_mac_reload_formats(rc, reload, false))
		return false;
	for (i = 0; i < ARRAY_SIZE(reload->tx_regs); i++) {
		u32 word;

		if (!s31_worker_mac_reload_pair(rc, reload->tx_regs[i],
						s31_mac_tx_isolation_addresses[i],
						&word, false, NULL) ||
		    word != reload->tx_before[i])
			return false;
	}
	return s31_worker_mac_on_rx_live(rc);
}

static bool s31_worker_mac_rx_window_active(struct s31_rc_trial *rc, u32 fe)
{
	struct s31_prepared_bench *p = rc->p;

	return s31_worker_rc_check(rc) &&
	       p->rx_pbus.active && p->worker_rx_clock_on &&
	       s31_worker_rx_word_matches(p->b->fe + 0x890, fe) &&
	       s31_worker_rx_word_matches(p->b->fe + 0x8a0, 0x01017e00) &&
	       s31_worker_rx_word_matches(p->b->fe + 0x8a4, 0x00040000) &&
	       s31_worker_mac_rx_window_inventory(rc) &&
	       s31_worker_mac_on_rx_live(rc);
}

static void s31_rx_phy_read(struct s31_rx_phy_snapshot *sample, void __iomem *base,
			    const u16 *offsets, unsigned int count, unsigned int first)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		u32 word = readl(base + offsets[i]);
		unsigned int index = first + i;

		sample->words[index] = word;
		/* PMU CLK_STATE1/2 legitimately reset/read as all ones. */
		if (word != U32_MAX || index == 3 || index == 4)
			sample->valid |= BIT(index);
	}
}

static bool s31_rx_lp_route_guard(struct s31_rc_trial *rc, u32 fe)
{
	return ktime_before(ktime_get(), rc->deadline) &&
	       s31_worker_mac_rx_window_active(rc, fe) &&
	       s31_worker_bias_time_check(rc->p, rc->reserve, false) &&
	       ktime_before(ktime_get(), rc->deadline);
}

/*
 * The existing exclusive LPCON claim and runtime clock grant reserve this
 * policy on the fixed bench image (LP disabled, PAU reset, suspend blocked).
 * PREPARED deliberately does not depend on the selector being changed.
 */
static bool s31_d71_live(struct s31_rc_trial *rc, u32 fe)
{
	return s31_rx_lp_route_guard(rc, fe) &&
	       s31_runtime_clock_check(&rc->p->journal) &&
	       s31_worker_rf_pwr_match(rc->p, rc->clocks, S31_RF_PWC_ON) &&
	       ktime_before(ktime_get(), rc->deadline) &&
	       s31_worker_bias_time_check(rc->p, rc->reserve, false);
}

static bool s31_d71_pair_matches(const struct s31_d71_pair *pair, u32 map, u32 ctrl, u32 fe,
				 u32 gate)
{
	const struct s31_d71_words *w = &pair->words[0];

	return pair->reads == ARRAY_SIZE(pair->words) &&
	       !memcmp(w, &pair->words[1], sizeof(*w)) &&
	       (w->route == 0 || w->route == S31_LPCON_WIFI_RC_SLOW) &&
	       w->gate == gate && !(w->force & S31_LPCON_DEST_FORCE) &&
	       map == S31_LPCON_D71_STATE_MAP && w->map == map && w->ctrl == ctrl && w->fe == fe &&
	       w->root == 0x04000000 && !w->probe && w->power == 0x40000000;
}

/*
 * The transition invokes the full RX guard with a freshly observed exact
 * endpoint. Nested session verification uses this callback only while the
 * bench mutex is held and the candidate is being checked.
 */
static int s31_d72_clock_check(struct s31_prepared_journal *j)
{
	struct s31_prepared_bench *p = container_of(j, struct s31_prepared_bench, journal);

	return s31_runtime_clock_grant(p) == 1 &&
	       s31_prepared_check_policy(j, p->d72_check_gate) &&
	       readl(p->lp + S31_LPCON_CLK_CONF) == p->d72_check_gate &&
	       s31_runtime_clock_grant(p) == 1;
}

enum s31_gate_scope {
	S31_GATE_TRACKED,
	S31_GATE_D72,
	S31_GATE_D73,
};

static bool s31_d72_live(struct s31_rc_trial *rc, u32 fe, u32 gate,
			 enum s31_gate_scope scope)
{
	struct s31_prepared_bench *p = rc->p;
	bool live;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (!p->worker_mac_on_rx_d72 || !p->worker_mac_on_rx_d71 ||
	    p->worker_mac_on_rx_coex || p->mac_rx_coex_on ||
	    p->journal.check != s31_runtime_clock_check)
		return false;

	if (scope == S31_GATE_D73) {
		const u32 wifipwr = S31_LPCON_CLK_BASE | S31_LPCON_CLK_WIFIPWR;

		if (!p->worker_mac_on_rx_d73 || !p->mac_rx_wifipwr_on ||
		    (gate != wifipwr && gate != (wifipwr | S31_LPCON_CLK_COEX)))
			return false;
	} else if (p->mac_rx_d73_coex_on || p->d73_uncertain ||
		   (gate != S31_LPCON_CLK_BASE &&
		    gate != (S31_LPCON_CLK_BASE | S31_LPCON_CLK_WIFIPWR))) {
		return false;
	}

	p->d72_check_gate = gate;
	p->journal.check = s31_d72_clock_check;
	live = s31_d72_clock_check(&p->journal) && s31_rx_lp_route_guard(rc, fe) &&
	       s31_worker_rf_pwr_match(p, rc->clocks, S31_RF_PWC_ON) &&
	       s31_d72_clock_check(&p->journal) &&
	       ktime_before(ktime_get(), rc->deadline) &&
	       s31_worker_bias_time_check(p, rc->reserve, false);
	p->journal.check = s31_runtime_clock_check;
	return live;
}

static bool s31_d71_pair_live(struct s31_rc_trial *rc, u32 fe, u32 gate,
			      enum s31_gate_scope scope)
{
	return scope == S31_GATE_TRACKED ? s31_d71_live(rc, fe) :
	       s31_d72_live(rc, fe, gate, scope);
}

static bool s31_d71_read(struct s31_rc_trial *rc, struct s31_d71_pair *pair, u32 fe,
			 u32 gate, enum s31_gate_scope scope)
{
	struct s31_prepared_bench *p = rc->p;
	struct s31_icg_bench *b = p->b;
	u32 ctrl = rc->joint->expected[S31_MAC_RELOAD_CTRL];
	unsigned int i;

	if (!s31_d71_pair_live(rc, fe, gate, scope))
		return false;
	pair->begin = ktime_get();
	for (i = 0; i < ARRAY_SIZE(pair->words); i++) {
		struct s31_d71_words *w = &pair->words[i];

		w->ctrl = readl(rc->joint->regs[S31_MAC_RELOAD_CTRL]);
		w->fe = readl(b->fe + 0x890);
		w->route = readl(p->lp + S31_LPCON_WIFI_LP_CLK_CONF);
		w->gate = readl(p->lp + S31_LPCON_CLK_CONF);
		w->force = readl(p->lp + S31_LPCON_CLK_FORCE);
		w->map = readl(p->lp + S31_LPCON_CLK_MAP);
		if (regmap_read(b->lp_aon, S31_LP_AON_ROOT_CLK_CONF, &w->root) ||
		    regmap_read(b->lp_aon, S31_LP_AON_CLK_PO_EN, &w->probe))
			return false;
		w->power = readl(b->pmu + S31_PMU_LP_ACTIVE_CK_POWER);
		pair->reads++;
		if (!s31_d71_pair_live(rc, fe, gate, scope))
			return false;
	}
	pair->end = ktime_get();
	pair->valid = s31_d71_pair_matches(pair, p->journal.expected[S31_PREP_LP], ctrl, fe, gate);
	return pair->valid;
}

static void s31_rx_lp_route_capture(struct s31_rc_trial *rc,
				    struct s31_rx_phy_snapshot *sample, u32 fe, u32 gate)
{
	sample->lp_route_reason = "guard";
	if (sample->words[S31_RX_PHY_LPCON_CLK] != gate ||
	    !s31_rx_lp_route_guard(rc, fe))
		return;

	sample->lp_route = readl(rc->p->lp + S31_LPCON_WIFI_LP_CLK_CONF);
	if (!s31_rx_lp_route_guard(rc, fe))
		return;

	sample->lp_route_valid = sample->lp_route != U32_MAX;
	sample->lp_route_reason = sample->lp_route_valid ? "ok" : "invalid-word";
}

static void s31_rx_lp_root_capture(struct s31_rc_trial *rc,
				   struct s31_rx_phy_snapshot *sample, u32 fe, u32 route)
{
	struct s31_icg_bench *b = rc->p->b;
	struct s31_rx_lp_root_snapshot words[2];
	unsigned int pass;

	sample->lp_root_reason = "route";
	if (!sample->lp_route_valid || sample->lp_route != route)
		return;

	for (pass = 0; pass < ARRAY_SIZE(words); pass++) {
		sample->lp_root_reason = "guard";
		if (!s31_rx_lp_route_guard(rc, fe))
			return;

		sample->lp_root_reason = "read";
		if (regmap_read(b->lp_aon, S31_LP_AON_ROOT_CLK_CONF, &words[pass].root) ||
		    regmap_read(b->lp_aon, S31_LP_AON_CLK_PO_EN, &words[pass].probe))
			return;
		words[pass].power = readl(b->pmu + S31_PMU_LP_ACTIVE_CK_POWER);
		if (words[pass].root == U32_MAX || words[pass].probe == U32_MAX ||
		    words[pass].power == U32_MAX)
			return;
	}

	sample->lp_root_reason = "guard";
	if (!s31_rx_lp_route_guard(rc, fe))
		return;

	sample->lp_root_reason = "unstable";
	if (words[0].root != words[1].root || words[0].probe != words[1].probe ||
	    words[0].power != words[1].power)
		return;

	sample->lp_root = words[0];
	sample->lp_root_valid = true;
	sample->lp_root_reason = "ok";
}

/* The exact D70-B native policy and retained-boot TIMG0 access profile. */
static const char *s31_rx_timg_guard(struct s31_rc_trial *rc, u32 fe, u32 route, u32 gate,
				     u32 *access)
{
	struct s31_prepared_bench *p = rc->p;
	struct s31_icg_bench *b = p->b;
	u32 root, probe;

	if (!s31_rx_lp_route_guard(rc, fe))
		return "guard";
	if (readl(p->lp + S31_LPCON_CLK_CONF) != gate ||
	    readl(p->lp + S31_LPCON_WIFI_LP_CLK_CONF) != route ||
	    regmap_read(b->lp_aon, S31_LP_AON_ROOT_CLK_CONF, &root) ||
	    regmap_read(b->lp_aon, S31_LP_AON_CLK_PO_EN, &probe) ||
	    root != 0x04000000 || probe ||
	    readl(b->pmu + S31_PMU_LP_ACTIVE_CK_POWER) != 0x40000000)
		return "lp-config";

	access[0] = readl(b->timg_tee);
	access[1] = readl(b->timg_pms_self);
	if (access[0] != 3 || access[1] != 0x11)
		return "permission";
	access[2] = readl(b->timg_pms_timer);
	if (access[2] != 0x11)
		return "permission";
	if (regmap_read(b->hp, 0x114, &access[3]) ||
	    regmap_read(b->hp, 0x118, &access[4]) ||
	    access[3] != 0x921 || access[4] != 0x11)
		return "clock";
	return ktime_before(ktime_get(), rc->deadline) ? NULL : "guard";
}

static const char *s31_rx_timg_config(void __iomem *base, u32 *words)
{
	static const u8 offsets[] = {
		0xf8, 0xfc, 0x00, 0x24, 0x48, 0x70, S31_TIMG_CALICFG, S31_TIMG_CALICFG2,
	};
	static const u32 expected[] = {
		0x02209142, 0x70000000, 0x60002000, 0x60002000,
		0, 0, 0x00011000, S31_TIMG_TIMEOUT_CONFIG,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		u32 value;

		words[i] = readl(base + offsets[i]);
		value = words[i];
		/* Preserve the raw RO one-shot completion status, not configuration. */
		if (offsets[i] == S31_TIMG_CALICFG)
			value &= ~S31_TIMG_CALICFG_RDY;
		if (value != expected[i])
			return i == 7 && (words[i] & BIT(0)) ? "timeout" : "timg-config";
	}
	return NULL;
}

static noinline void s31_rx_timg_capture(struct s31_rc_trial *rc,
					 struct s31_rx_phy_snapshot *s, u32 fe, u32 route, u32 gate)
{
	struct s31_rx_timg_snapshot *t = &s->timg;
	void __iomem *base = rc->p->b->timg0;
	unsigned int i;
	bool changed = false;

	if (!base)
		return;

	t->reason = "root";
	if (!s->lp_root_valid || s->lp_root.root != 0x04000000 ||
	    s->lp_root.probe || s->lp_root.power != 0x40000000)
		return;

	t->reason = s31_rx_timg_guard(rc, fe, route, gate, t->access[0]);
	if (t->reason)
		return;
	t->reason = s31_rx_timg_config(base, t->config[0]);
	if (t->reason)
		return;
	t->reason = s31_rx_timg_guard(rc, fe, route, gate, t->access[1]);
	if (t->reason)
		return;

	/* The firmware's periodic engine is left running at its existing cadence. */
	t->begin = ktime_get();
	t->reason = "guard";
	for (i = 0; i < S31_TIMG_SAMPLES; i++) {
		if (!ktime_before(ktime_get(), rc->deadline))
			return;
		t->raw[i] = readl(base + S31_TIMG_CALICFG1);
		t->timeout[i] = readl(base + S31_TIMG_CALICFG2);
		t->samples++;
		/* Space reads by more than one observed RC_SLOW period. */
		if (i + 1 < S31_TIMG_SAMPLES)
			udelay(8);
	}
	t->end = ktime_get();

	t->reason = s31_rx_timg_guard(rc, fe, route, gate, t->access[2]);
	if (t->reason)
		return;
	t->reason = s31_rx_timg_config(base, t->config[1]);
	if (t->reason)
		return;
	t->reason = s31_rx_timg_guard(rc, fe, route, gate, t->access[3]);
	if (t->reason)
		return;

	for (i = 0; i < S31_TIMG_SAMPLES; i++) {
		u32 count = t->raw[i] >> 7;

		if (t->timeout[i] != S31_TIMG_TIMEOUT_CONFIG) {
			t->reason = t->timeout[i] & BIT(0) ? "timeout" : "timg-config";
			return;
		}
		/* One RC_SLOW cycle, measured in 40 MHz XTAL cycles (80-220 kHz). */
		if ((t->raw[i] & GENMASK(6, 0)) != BIT(0) || count < 182 || count > 500) {
			t->reason = "invalid-sample";
			return;
		}
		changed |= t->raw[i] != t->raw[0];
	}
	t->changed = changed;
	t->valid = true;
	t->reason = "ok";
}

static u32 s31_mac_rx_window_active_ctrl(const struct s31_prepared_bench *p)
{
	return 0x0005b000 | S31_MAC_RX_ENABLE |
	       (p->worker_mac_rx_beacon_reload_d93 ? S31_MAC_RX_HW_BEACON_RELOAD : 0);
}

/* Call only at an existing successful window guard, under the worker mutex. */
static noinline void s31_rx_phy_capture(struct s31_rc_trial *rc,
					struct s31_rx_phy_snapshot *sample,
					enum s31_rx_phy_phase phase, u32 fe)
{
	struct s31_prepared_bench *p = rc->p;
	u32 ctrl = phase == S31_RX_PHY_PRE ? 0x0005b000 : s31_mac_rx_window_active_ctrl(p);
	u32 route = p->worker_mac_on_rx_d71 && phase != S31_RX_PHY_PRE ?
		    S31_LPCON_WIFI_RC_SLOW : 0;
	u32 gate = S31_LPCON_CLK_BASE |
		   (p->worker_mac_on_rx_d72 && phase != S31_RX_PHY_PRE ?
		    S31_LPCON_CLK_WIFIPWR : 0) |
		   (p->worker_mac_on_rx_d73 && phase != S31_RX_PHY_PRE ?
		    S31_LPCON_CLK_COEX : 0);
	unsigned int ana_first = S31_RX_PHY_LPCON_CLK + ARRAY_SIZE(s31_rx_phy_lp);

	sample->timestamp = ktime_get();
	sample->reason = "guard";
	if (rc->joint->expected[S31_MAC_RELOAD_CTRL] != ctrl ||
	    !ktime_before(sample->timestamp, rc->deadline) ||
	    !s31_worker_bias_time_check(p, rc->reserve, false))
		return;

	sample->reason = "unmapped";
	if (!p->b->pmu || !p->sys || !p->lp)
		return;

	s31_rx_phy_read(sample, p->b->pmu, s31_rx_phy_pmu, ARRAY_SIZE(s31_rx_phy_pmu), 0);
	/* Reuse the RF power predicate's exact endpoint for the modem reads. */
	sample->reason = "power";
	if (sample->words[0] != 0x5dc00000 || sample->words[1] != S31_RF_PWC_ON ||
	    sample->words[6] != 0xc0000000)
		return;

	sample->reason = "unmapped";
	s31_rx_phy_read(sample, p->sys, s31_rx_phy_sys, ARRAY_SIZE(s31_rx_phy_sys),
			ARRAY_SIZE(s31_rx_phy_pmu));
	s31_rx_phy_read(sample, p->lp, s31_rx_phy_lp, ARRAY_SIZE(s31_rx_phy_lp),
			S31_RX_PHY_LPCON_CLK);
	if (!p->b->ana)
		return;

	sample->reason = "ana-gate";
	if (!(sample->valid & BIT(S31_RX_PHY_LPCON_CLK)) ||
	    !(sample->words[S31_RX_PHY_LPCON_CLK] & BIT(2)))
		return;

	s31_rx_phy_read(sample, p->b->ana, s31_rx_phy_ana, ARRAY_SIZE(s31_rx_phy_ana),
			ana_first);
	sample->reason = sample->valid == GENMASK(S31_RX_PHY_WORDS - 1, 0) ?
			 "ok" : "invalid-word";
	if (p->worker_mac_on_rx_lp_route &&
	    sample->valid == GENMASK(S31_RX_PHY_WORDS - 1, 0))
		s31_rx_lp_route_capture(rc, sample, fe, gate);
	if (p->worker_mac_on_rx_lp_root)
		s31_rx_lp_root_capture(rc, sample, fe, route);
	s31_rx_timg_capture(rc, sample, fe, route, gate);
	if (p->worker_mac_on_rx_d71)
		s31_d71_read(rc, &sample->d71, fe, gate, S31_GATE_TRACKED);
}

static void s31_d71_report_pair(const struct s31_rc_trial *rc, const char *phase,
				const char *side, const struct s31_d71_pair *pair,
				unsigned int trial)
{
	dev_info(rc->p->dev,
		 "S31_D%u_PAIR v=1 generation=%llu attempt=1 phase=%s side=%s begin=%lld end=%lld reads=%u valid=%u raw_le=%*phN/%*phN\n",
		 trial, rc->p->runtime->session.lease.live.generation,
		 phase, side,
		 (s64)pair->begin, (s64)pair->end, pair->reads, pair->valid,
		 (int)sizeof(pair->words[0]), &pair->words[0],
		 (int)sizeof(pair->words[1]), &pair->words[1]);
}

static noinline void s31_rx_phy_report(const struct s31_rc_trial *rc,
				       const struct s31_mac_rx_window *window)
{
	static const char * const phases[] = { "PRE", "POST_RX", "POST_WINDOW" };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(phases); i++) {
		const struct s31_rx_phy_snapshot *s = &window->phy[i];
		const u32 *w = s->words;

		if (i && rc->p->worker_mac_on_rx_d75)
			break;

		dev_info(rc->p->dev,
			 "S31_RX_PHY_SNAPSHOT v=1 generation=%llu attempt=1 phase=%s ns=%lld valid=%05x reason=%s lock=LOCK_UNKNOWN raw=%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x/%08x\n",
			 rc->p->runtime->session.lease.live.generation, phases[i],
			 (s64)s->timestamp, s->valid, s->reason ?: "not-reached",
			 w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7], w[8],
			 w[9], w[10], w[11], w[12], w[13], w[14], w[15], w[16]);
		if (rc->p->worker_mac_on_rx_lp_route)
			dev_info(rc->p->dev,
				 "S31_RX_LP_ROUTE v=1 generation=%llu attempt=1 phase=%s ns=%lld addr=2010f00c valid=%u reason=%s raw=%08x\n",
				 rc->p->runtime->session.lease.live.generation, phases[i],
				 (s64)s->timestamp, s->lp_route_valid,
				 s->lp_route_reason ?: "snapshot", s->lp_route);
		if (rc->p->worker_mac_on_rx_lp_root)
			dev_info(rc->p->dev,
				 "S31_RX_LP_ROOT v=1 generation=%llu attempt=1 phase=%s ns=%lld valid=%u reason=%s live=unknown root=%08x probe=%08x power=%08x\n",
				 rc->p->runtime->session.lease.live.generation, phases[i],
				 (s64)s->timestamp, s->lp_root_valid,
				 s->lp_root_reason ?: "snapshot", s->lp_root.root,
				 s->lp_root.probe, s->lp_root.power);
		if (rc->p->b->timg0) {
			const struct s31_rx_timg_snapshot *t = &s->timg;
			const u32 *r = t->raw, *to = t->timeout;

			dev_info(rc->p->dev,
				 "S31_RX_TIMG0 v=1 generation=%llu attempt=1 phase=%s ns=%lld begin=%lld end=%lld valid=%u reason=%s live=%s samples=%u raw=%08x/%08x/%08x/%08x/%08x timeout=%08x/%08x/%08x/%08x/%08x access_le=%*phN/%*phN/%*phN/%*phN config_le=%*phN/%*phN\n",
				 rc->p->runtime->session.lease.live.generation, phases[i],
				 (s64)s->timestamp, (s64)t->begin, (s64)t->end, t->valid,
				 t->reason ?: "not-reached", t->changed ? "changed" : "unknown",
				 t->samples, r[0], r[1], r[2], r[3], r[4],
				 to[0], to[1], to[2], to[3], to[4],
				 (int)sizeof(t->access[0]), t->access[0],
				 (int)sizeof(t->access[1]), t->access[1],
				 (int)sizeof(t->access[2]), t->access[2],
				 (int)sizeof(t->access[3]), t->access[3],
				 (int)sizeof(t->config[0]), t->config[0],
				 (int)sizeof(t->config[1]), t->config[1]);
		}
		if (rc->p->worker_mac_on_rx_d71)
			s31_d71_report_pair(rc, phases[i], "sample", &s->d71, 71);
	}
}

static bool s31_d71_sample(const struct s31_rx_phy_snapshot *s, u32 route, u32 force, u32 gate)
{
	return s->timg.valid && s->d71.valid && s->d71.words[0].route == route &&
	       s->d71.words[0].force == force && s->d71.words[0].gate == gate &&
	       s->lp_route_valid && s->lp_route == route;
}

static bool s31_d71_pre_live(const struct s31_rx_phy_snapshot *pre)
{
	return s31_d71_sample(pre, 0, pre->d71.words[0].force, S31_LPCON_CLK_BASE) &&
	       pre->timg.changed;
}

static bool s31_d74_live(struct s31_rc_trial *rc, u64 generation)
{
	struct s31_prepared_bench *p = rc->p;
	const u32 gate = S31_LPCON_CLK_BASE | S31_LPCON_CLK_WIFIPWR | S31_LPCON_CLK_COEX;
	struct s31_d71_pair pair = {};

	lockdep_assert_held(&s31_icg_bench_lock);
	return p->runtime->session.lease.live.generation == generation &&
	       p->worker_mac_on_rx_d73 && p->mac_rx_d73_coex_on &&
	       p->mac_rx_wifipwr_on && !p->d73_uncertain &&
	       rc->joint->expected[S31_MAC_RELOAD_CTRL] == s31_mac_rx_window_active_ctrl(p) &&
	       s31_d71_read(rc, &pair, S31_MAC_RX_FE_RELEASED, gate, S31_GATE_TRACKED) &&
	       pair.words[0].route == S31_LPCON_WIFI_RC_SLOW && pair.words[0].force == 4;
}

static unsigned int s31_d75_inverse_ms(const struct s31_rc_trial *rc)
{
	return rc->p->worker_mac_on_rx_d75 ? S31_D75_INVERSE_MS : 0;
}

static noinline void s31_d74_observe(struct s31_rc_trial *rc,
				     struct s31_d74_observer *observer,
				     const struct s31_rx_phy_snapshot *pre,
				     const struct s31_rx_phy_snapshot *active, bool late)
{
	struct s31_d74_sample *sample = &observer->samples[late];
	struct s31_d78_sample *brx = &observer->brx;
	struct s31_prepared_bench *p = rc->p;
	bool paired = p->worker_mac_on_rx_d78;
	const u32 gate = S31_LPCON_CLK_BASE | S31_LPCON_CLK_WIFIPWR | S31_LPCON_CLK_COEX;
	unsigned int remaining_ms = S31_D74_INVERSE_MS + s31_d75_inverse_ms(rc);
	struct s31_rc_trial scoped = *rc;

	if (!p->worker_mac_on_rx_d74 || sample->attempted || (rc->d75 && !late))
		return;
	if (late && !rc->d75 && !observer->samples[0].valid)
		return;

	if (paired && (!late || !rc->d75))
		return;

	sample->attempted = true;
	if (paired && (!s31_d75_scope(rc) || !rc->d75->active ||
		       rc->d75->generation != observer->generation)) {
		sample->reason = "scope";
		return;
	}
	sample->reason = observer->map_reason;
	if (!observer->reg)
		return;
	if (paired && !brx->reg) {
		sample->reason = brx->map_reason;
		return;
	}
	sample->reason = "snapshot";
	if (!s31_d71_pre_live(pre) ||
	    (!rc->d75 && (active->valid != GENMASK(S31_RX_PHY_WORDS - 1, 0) ||
			 !active->reason || strcmp(active->reason, "ok") ||
			 !active->lp_root_valid || active->words[S31_RX_PHY_LPCON_CLK] != gate ||
			 !s31_d71_sample(active, S31_LPCON_WIFI_RC_SLOW, 4, gate))))
		return;

	/* Only the early slot precedes D73's hold and POST_WINDOW snapshot. */
	if (!late)
		remaining_ms += S31_D72_POST_RX_RESERVE_MS +
				S31_MAC_RX_WINDOW_US / 1000 + 1 + S31_D74_SAMPLE_MS;

	sample->begin = ktime_get();
	sample->cutoff = ktime_add_ms(sample->begin, S31_D74_SAMPLE_MS);
	sample->local_ns = ktime_sub(rc->deadline, sample->begin);
	sample->session_ms = (s64)p->runtime->deadline_ms - (s64)s31_runtime_now_ms(p) -
			     (s64)rc->reserve;
	scoped.deadline = sample->cutoff;
	scoped.reserve += remaining_ms;
	sample->reason = "reserve";
	if (!ktime_before(ktime_add_ms(sample->cutoff, remaining_ms), rc->deadline) ||
	    !s31_worker_bias_time_check(p, scoped.reserve + S31_D74_SAMPLE_MS, false))
		return;

	sample->reason = "pre-guard";
	sample->pre_guard = s31_d74_live(&scoped, observer->generation);
	if (sample->pre_guard && rc->d75)
		sample->pre_guard = s31_d75_bb_read(&scoped, &rc->d75->mpdu_before);
	if (!sample->pre_guard || !s31_worker_bias_time_check(p, scoped.reserve, false))
		return;

	/* The cutoff gates admission and acceptance; readl() is synchronous. */
	if (paired) {
		brx->mpdu_begin = ktime_get();
		if (!ktime_before(brx->mpdu_begin, scoped.deadline)) {
			brx->mpdu_begin = 0;
			return;
		}
	} else if (!ktime_before(ktime_get(), scoped.deadline)) {
		return;
	}
	sample->word = readl(observer->reg);
	sample->read = true;
	if (paired) {
		bool lease_ok;

		brx->mpdu_end = ktime_get();
		lease_ok = s31_worker_bias_time_check(p, scoped.reserve, false);
		brx->brx_begin = ktime_get();
		if (!lease_ok || !ktime_before(brx->brx_begin, scoped.deadline)) {
			brx->brx_begin = 0;
			sample->end = ktime_get();
			sample->reason = "between-loads";
			return;
		}
		brx->word = readl(brx->reg);
		brx->brx_end = ktime_get();
		brx->read = true;
	}
	sample->post_guard = s31_d74_live(&scoped, observer->generation) &&
			     s31_worker_bias_time_check(p, scoped.reserve, false);
	if (sample->post_guard && rc->d75)
		sample->post_guard = s31_d75_bb_read(&scoped, &rc->d75->mpdu_after);
	if (paired && sample->post_guard)
		sample->post_guard = s31_worker_bias_time_check(p, scoped.reserve, false);
	sample->end = ktime_get();
	sample->reason = "post-guard";
	if (!sample->post_guard || !ktime_before(sample->end, scoped.deadline))
		return;

	sample->reason = "all-ones";
	if (sample->word == U32_MAX || (paired && brx->word == U32_MAX))
		return;
	sample->reason = "ok";
	sample->valid = true;
}

static void s31_d74_report(const struct s31_rc_trial *rc, const struct s31_d74_observer *observer)
{
	unsigned int i;

	for (i = rc->d75 ? 1 : 0; i < ARRAY_SIZE(observer->samples); i++) {
		const struct s31_d74_sample *s = &observer->samples[i];

		dev_info(rc->p->dev,
			 "S31_D%u_MPDU v=1 generation=%llu attempt=1 phase=%s addr=%08x begin=%lld end=%lld cutoff=%lld attempted=%u read=%u valid=%u word=%08x low16=%04x local_ns=%lld session_ms=%lld pre_guard=%u post_guard=%u reason=%s\n",
			 rc->d75 ? 75 : 74, observer->generation,
			 i ? "POST_WINDOW" : "POST_RX", S31_D74_MPDU_ADDR,
			 (s64)s->begin, (s64)s->end, (s64)s->cutoff,
			 s->attempted, s->read, s->valid, s->word, s->word & 0xffff,
			 s->local_ns, s->session_ms, s->pre_guard, s->post_guard,
			 s->reason ?: "not-reached");
	}
}

static void s31_d78_report(const struct s31_rc_trial *rc, const struct s31_d74_observer *observer)
{
	const struct s31_d74_sample *s = &observer->samples[1];
	const struct s31_d78_sample *brx = &observer->brx;

	dev_info(rc->p->dev,
		 "S31_D78_BRX v=1 generation=%llu attempt=1 phase=POST_WINDOW addr=%08x mask=%08x mpdu_begin=%lld mpdu_end=%lld brx_begin=%lld brx_end=%lld cutoff=%lld mpdu_read=%u brx_read=%u valid=%u word=%08x low10=%03x pre_guard=%u post_guard=%u mpdu_map=%s brx_map=%s reason=%s\n",
		 observer->generation, S31_D78_BRX_ADDR, (u32)S31_D78_BRX_MASK,
		 (s64)brx->mpdu_begin, (s64)brx->mpdu_end, (s64)brx->brx_begin,
		 (s64)brx->brx_end, (s64)s->cutoff, s->read, brx->read, s->valid,
		 brx->word, (u32)(brx->word & S31_D78_BRX_MASK), s->pre_guard, s->post_guard,
		 observer->reg ? "ok" : (observer->map_reason ?: "not-reached"),
		 brx->reg ? "ok" : (brx->map_reason ?: "not-reached"),
		 s->reason ?: "not-reached");
}

static bool s31_d71_can_inverse(const struct s31_d71_edge *set,
				const struct s31_d71_edge *restore,
				bool rx_started, bool disabled)
{
	return set->store && !restore->begin && (!rx_started || disabled);
}

static bool s31_d71_window_time(struct s31_rc_trial *rc, unsigned int extra_ms)
{
	const unsigned int margin_ms = (S31_MAC_RX_WINDOW_US / 1000) + 1 +
				       S31_D71_INVERSE_RESERVE_MS + extra_ms +
				       s31_d75_inverse_ms(rc);

	return s31_worker_bias_time_check(rc->p, rc->reserve + margin_ms, false) &&
	       ktime_before(ktime_add_ms(ktime_get(), margin_ms), rc->deadline);
}

static unsigned int s31_d73_post_rx_ms(const struct s31_rc_trial *rc)
{
	/* D75 retains the hold and one guarded statistic, with no live snapshots. */
	return rc->p->worker_mac_on_rx_d75 ? S31_D74_SAMPLE_MS : S31_D72_POST_RX_RESERVE_MS;
}

static unsigned int s31_d73_reserve(const struct s31_rc_trial *rc)
{
	return (rc->p->worker_mac_on_rx_d73 ? 2 * S31_D73_COEX_EDGE_RESERVE_MS : 0) +
	       (rc->p->worker_mac_on_rx_d75 ? S31_D75_SET_MS : 0);
}

static noinline int s31_d71_transition(struct s31_rc_trial *rc,
				       const struct s31_rx_phy_snapshot *pre,
				       struct s31_d71_edge *edge, bool set, bool recovery)
{
	const u32 bit = S31_LPCON_WIFI_RC_SLOW;
	u32 old, next = set ? bit : 0;
	int ret = -EIO;

	edge->begin = ktime_get();
	if ((set && !s31_d71_pre_live(pre)) ||
	    rc->joint->expected[S31_MAC_RELOAD_CTRL] != 0x0005b000 ||
	    !s31_d71_read(rc, &edge->before, S31_MAC_RX_FE_RELEASED,
			  S31_LPCON_CLK_BASE, S31_GATE_TRACKED) ||
	    edge->before.words[0].force != pre->d71.words[0].force)
		goto out;

	old = edge->before.words[0].route;
	if (old == next) {
		/* Only failed-set recovery may prove the saved endpoint without a store. */
		edge->verified = recovery && !set;
		goto out;
	}
	if (set && !s31_d71_window_time(rc, rc->p->worker_mac_on_rx_d72 ?
					2 * S31_D72_GATE_EDGE_RESERVE_MS +
					s31_d73_post_rx_ms(rc) + s31_d73_reserve(rc) : 0))
		goto out;

	edge->store = ktime_get();
	writel((old & ~bit) | next, rc->p->lp + S31_LPCON_WIFI_LP_CLK_CONF);
	/* The paired reader's access guard is independent of the selector. */
	if (!s31_d71_read(rc, &edge->after, S31_MAC_RX_FE_RELEASED,
			  S31_LPCON_CLK_BASE, S31_GATE_TRACKED) ||
	    edge->after.words[0].route != next ||
	    edge->after.words[0].force != edge->before.words[0].force)
		goto out;

	edge->verified = true;
	ret = 0;
out:
	edge->end = ktime_get();
	return ret;
}

static bool s31_d72_pair_matches(const struct s31_d71_pair *pair,
				 const struct s31_d71_words *baseline)
{
	struct s31_d71_words expected = *baseline;

	expected.gate = pair->words[0].gate;
	return !memcmp(&expected, &pair->words[0], sizeof(expected));
}

static noinline int s31_d72_transition(struct s31_rc_trial *rc,
				       const struct s31_d71_words *baseline,
				       struct s31_d71_edge *edge, bool set)
{
	struct s31_prepared_bench *p = rc->p;
	const u32 on = S31_LPCON_CLK_BASE | S31_LPCON_CLK_WIFIPWR;
	u32 gate, next = set ? on : S31_LPCON_CLK_BASE;
	int ret = -EIO;

	edge->begin = ktime_get();
	/* Qualify access before discovering the endpoint, without the tracked gate. */
	if (!p->worker_mac_on_rx_d72 || !p->lp ||
	    p->mac_rx_d73_coex_on || p->d73_uncertain ||
	    baseline->route != S31_LPCON_WIFI_RC_SLOW || baseline->gate != S31_LPCON_CLK_BASE ||
	    rc->joint->expected[S31_MAC_RELOAD_CTRL] != 0x0005b000 ||
	    !s31_worker_mac_on_rx_live(rc) || !s31_prepared_check_policy(&p->journal, U32_MAX) ||
	    !s31_worker_mac_on_rx_live(rc))
		goto out;

	gate = readl(p->lp + S31_LPCON_CLK_CONF);
	if ((set && gate != S31_LPCON_CLK_BASE) ||
	    !s31_d71_read(rc, &edge->before, S31_MAC_RX_FE_RELEASED, gate, S31_GATE_D72) ||
	    !s31_d72_pair_matches(&edge->before, baseline))
		goto out;

	if (set && !s31_d71_window_time(rc, 2 * S31_D72_GATE_EDGE_RESERVE_MS +
					s31_d73_post_rx_ms(rc) + s31_d73_reserve(rc)))
		goto out;
	if (gate != next) {
		edge->store = ktime_get();
		writel((gate & ~S31_LPCON_CLK_WIFIPWR) | (next & S31_LPCON_CLK_WIFIPWR),
		       p->lp + S31_LPCON_CLK_CONF);
		if (!s31_d71_read(rc, &edge->after, S31_MAC_RX_FE_RELEASED, next, S31_GATE_D72) ||
		    !s31_d72_pair_matches(&edge->after, baseline))
			goto out;
	}

	p->mac_rx_wifipwr_on = set;
	edge->verified = true;
	ret = 0;
out:
	edge->end = ktime_get();
	return ret;
}

static int s31_d72_inverse(struct s31_rc_trial *rc, const struct s31_d71_edge *route,
			   const struct s31_d71_edge *set, struct s31_d71_edge *inverse,
			   bool rx_started, bool disabled)
{
	if (!s31_d71_can_inverse(set, inverse, rx_started, disabled))
		return -EIO;
	return s31_d72_transition(rc, &route->after.words[0], inverse, false);
}

static noinline int s31_d73_transition(struct s31_rc_trial *rc,
				       const struct s31_d71_words *baseline,
				       struct s31_d71_edge *edge, bool set,
				       bool recover, bool attempted)
{
	struct s31_prepared_bench *p = rc->p;
	const u32 saved = S31_LPCON_CLK_BASE | S31_LPCON_CLK_WIFIPWR;
	const u32 on = saved | S31_LPCON_CLK_COEX;
	u32 gate, next = set ? on : saved;
	int ret = -EIO;

	edge->begin = ktime_get();
	p->d73_uncertain = true;
	/* Check the independent lease and non-gate policy before discovery. */
	if (!p->worker_mac_on_rx_d73 || !p->worker_mac_on_rx_d72 ||
	    !p->worker_mac_on_rx_d71 || !p->mac_rx_wifipwr_on ||
	    p->worker_mac_on_rx_coex || p->mac_rx_coex_on || !p->lp ||
	    (set && p->mac_rx_d73_coex_on) ||
	    baseline->route != S31_LPCON_WIFI_RC_SLOW || baseline->gate != saved ||
	    baseline->force != 4 ||
	    rc->joint->expected[S31_MAC_RELOAD_CTRL] != 0x0005b000 ||
	    !s31_worker_mac_on_rx_live(rc) || !s31_prepared_check_policy(&p->journal, U32_MAX) ||
	    !s31_worker_mac_on_rx_live(rc))
		goto out;

	gate = readl(p->lp + S31_LPCON_CLK_CONF);
	if ((set && gate != saved) ||
	    (!set && gate == saved && !recover) ||
	    (!set && gate == on && !attempted) ||
	    !s31_d71_read(rc, &edge->before, S31_MAC_RX_FE_RELEASED, gate, S31_GATE_D73) ||
	    !s31_d72_pair_matches(&edge->before, baseline))
		goto out;

	if (gate != next) {
		if (set && !s31_d71_window_time(rc, S31_D72_GATE_EDGE_RESERVE_MS +
					       s31_d73_post_rx_ms(rc) + s31_d73_reserve(rc)))
			goto out;
		if (!s31_d72_live(rc, S31_MAC_RX_FE_RELEASED, gate, S31_GATE_D73) ||
		    !s31_worker_bias_time_check(p, rc->reserve, false))
			goto out;
		edge->store = ktime_get();
		if (!ktime_before(edge->store, rc->deadline)) {
			edge->store = 0;
			goto out;
		}
		writel((gate & ~S31_LPCON_CLK_COEX) | (next & S31_LPCON_CLK_COEX),
		       p->lp + S31_LPCON_CLK_CONF);
		if (!s31_d71_read(rc, &edge->after, S31_MAC_RX_FE_RELEASED, next, S31_GATE_D73) ||
		    !s31_d72_pair_matches(&edge->after, baseline))
			goto out;
	}

	p->mac_rx_d73_coex_on = set;
	p->d73_uncertain = false;
	edge->verified = true;
	ret = 0;
out:
	edge->end = ktime_get();
	return ret;
}

static int s31_d73_inverse(struct s31_rc_trial *rc, const struct s31_d71_edge *wifipwr,
			   const struct s31_d71_edge *set, struct s31_d71_edge *inverse,
			   bool rx_started, bool disabled)
{
	if (!set->begin || inverse->begin || (rx_started && !disabled))
		return -EIO;
	return s31_d73_transition(rc, &wifipwr->after.words[0], inverse, false,
				  !set->verified && !rx_started, !!set->store);
}

static bool s31_d75_time(const struct s31_rc_trial *rc, unsigned int ms)
{
	return ktime_before(ktime_add_ms(ktime_get(), ms), rc->deadline) &&
	       s31_worker_bias_time_check(rc->p, rc->reserve + ms, false);
}

/* Qualify access independently of the two words being discovered. */
static bool s31_d75_access(const struct s31_rc_trial *rc)
{
	struct s31_prepared_bench *p = rc->p;

	return s31_d75_scope(rc) && !rc->d75->bad_bb.at &&
	       p->mac_rx_wifipwr_on && p->mac_rx_d73_coex_on && !p->d73_uncertain &&
	       s31_worker_mac_on_rx_access(rc) &&
	       s31_worker_rx_word_matches(p->sys + S31_MODEM_CLK_CONF1,
					  s31_mac_clock_words[2]) &&
	       s31_runtime_clock_check(&p->journal) &&
	       s31_worker_rf_pwr_match(p, rc->clocks, S31_RF_PWC_ON) &&
	       s31_d75_time(rc, 0);
}

static bool s31_d75_guard(struct s31_rc_trial *rc)
{
	const u32 gate = S31_LPCON_CLK_BASE | S31_LPCON_CLK_WIFIPWR | S31_LPCON_CLK_COEX;
	struct s31_d71_pair pair = {};

	return s31_d71_read(rc, &pair, S31_MAC_RX_FE_RELEASED, gate, S31_GATE_TRACKED) &&
	       pair.words[0].route == S31_LPCON_WIFI_RC_SLOW && pair.words[0].force == 4;
}

/*
 * Only this edge may propose an alternate BB endpoint to the joint guard.
 * Ordinary callers see bit 1 only after the SET edge publishes it.
 */
static noinline bool s31_d75_transition(struct s31_rc_trial *rc, bool set)
{
	struct s31_d75_window *d75 = rc->d75;
	struct s31_d75_edge *edge = set ? &d75->set : &d75->restore;
	void __iomem *reg = rc->p->sys + S31_D75_BB_OFFSET;
	struct s31_rc_trial scoped = *rc;
	const u32 next = set ? S31_D75_BB_RX : 0;
	const unsigned int inverse_ms = S31_D74_INVERSE_MS + S31_D75_INVERSE_MS;
	const unsigned int reserve = set ? inverse_ms : S31_D74_INVERSE_MS;
	u32 old;

	if (edge->begin)
		return false;
	edge->begin = ktime_get();
	if ((set && d75->enable_store) ||
	    (!set && (!d75->set.begin || (d75->enable_store && !d75->disable.verified))) ||
	    rc->joint->expected[S31_MAC_RELOAD_CTRL] != 0x0005b000 ||
	    !s31_d75_time(rc, reserve + (set ? S31_D75_SET_MS : 0)))
		goto out;

	if (!set && !d75->inverse_cutoff)
		d75->inverse_cutoff = ktime_add_ms(edge->begin, S31_D75_INVERSE_MS);
	scoped.deadline = min(rc->deadline, set ? ktime_add_ms(edge->begin, S31_D75_SET_MS) :
			      d75->inverse_cutoff);
	scoped.reserve += reserve;
	if (!s31_d75_access(&scoped))
		goto out;

	s31_d75_read_pair(reg, &edge->before);
	old = edge->before.words[0];
	if ((!s31_d75_pair_is(&edge->before, 0) &&
	     !s31_d75_pair_is(&edge->before, S31_D75_BB_RX)) ||
	    (set && old != 0) ||
	    (!set && ((old == S31_D75_BB_RX && !d75->set.store) ||
		      (old == 0 && (d75->active || d75->enable_store))))) {
		d75->bad_bb = edge->before;
		goto out;
	}

	scoped.d75_candidate = &edge->before;
	if (!s31_d75_guard(&scoped) || !s31_d75_time(&scoped, 0))
		goto out;

	if (old != next) {
		edge->store = ktime_get();
		writel(next, reg);
		if (!s31_d75_access(&scoped))
			goto out;
		s31_d75_read_pair(reg, &edge->after);
		if (!s31_d75_pair_is(&edge->after, next)) {
			/* A dropped SET may rediscover exact zero before MAC enable. */
			if (!set || !s31_d75_pair_is(&edge->after, 0))
				d75->bad_bb = edge->after;
			goto out;
		}
		scoped.d75_candidate = &edge->after;
		if (!s31_d75_guard(&scoped))
			goto out;
	}

	if (!s31_d75_time(&scoped, 0))
		goto out;
	d75->active = set;
	edge->verified = true;
out:
	edge->end = ktime_get();
	return edge->verified;
}

/* One disable attempt, with exact discovery for a possibly dropped enable. */
static noinline bool s31_d75_disable(struct s31_rc_trial *rc, u32 *ctrl)
{
	struct s31_d75_window *d75 = rc->d75;
	struct s31_d75_edge *edge = &d75->disable;
	void __iomem *reg = rc->joint->regs[S31_MAC_RELOAD_CTRL];
	struct s31_rc_trial scoped = *rc;
	u32 old;

	if (edge->begin || !d75->enable_store || !d75->active)
		return false;
	edge->begin = ktime_get();
	d75->inverse_cutoff = ktime_add_ms(edge->begin, S31_D75_INVERSE_MS);
	scoped.deadline = min(rc->deadline, d75->inverse_cutoff);
	scoped.reserve += S31_D74_INVERSE_MS;
	if (!s31_d75_access(&scoped) || !s31_d75_bb_live(&scoped))
		goto out;
	s31_d75_read_pair(reg, &edge->before);
	old = edge->before.words[0];
	if ((!s31_d75_pair_is(&edge->before, s31_mac_rx_window_active_ctrl(rc->p)) &&
	     !s31_d75_pair_is(&edge->before, 0x0005b000)) ||
	    (d75->enabled.at && !s31_d75_pair_is(&d75->enabled, old)))
		goto out;

	*ctrl = old;
	if (!s31_d75_guard(&scoped) || !s31_d75_time(&scoped, 0))
		goto out;
	if (old != 0x0005b000) {
		edge->store = ktime_get();
		writel(0x0005b000, reg);
		*ctrl = 0x0005b000;
		if (!s31_d75_access(&scoped) || !s31_d75_bb_live(&scoped))
			goto out;
		s31_d75_read_pair(reg, &edge->after);
		if (!s31_d75_pair_is(&edge->after, *ctrl) || !s31_d75_guard(&scoped))
			goto out;
	}
	edge->verified = s31_d75_time(&scoped, 0);
out:
	edge->end = ktime_get();
	return edge->verified;
}

static void s31_d75_report_edge(struct device *dev, u64 generation, const char *phase,
				u32 addr, const struct s31_d75_edge *edge)
{
	dev_info(dev,
		 "S31_D75_EDGE v=1 generation=%llu attempt=1 phase=%s addr=%08x begin=%lld store=%lld end=%lld before=%08x/%08x before_at=%lld after=%08x/%08x after_at=%lld verified=%u\n",
		 generation, phase, addr, (s64)edge->begin, (s64)edge->store, (s64)edge->end,
		 edge->before.words[0], edge->before.words[1], (s64)edge->before.at,
		 edge->after.words[0], edge->after.words[1], (s64)edge->after.at, edge->verified);
}

static void s31_d75_report(const struct s31_rc_trial *rc, const struct s31_mac_rx_window *window,
			   const char *stage, const char *failure, int ret, ktime_t fe_inverse)
{
	const struct s31_d75_window *d75 = &window->d75;
	struct device *dev = rc->p->dev;
	bool sample = window->mpdu.samples[1].valid;

	s31_d75_report_edge(dev, d75->generation, "SET", 0x20109c18, &d75->set);
	dev_info(dev,
		 "S31_D75_ENABLE v=1 generation=%llu attempt=1 addr=20104080 store=%lld pair=%08x/%08x pair_at=%lld\n",
		 d75->generation, (s64)d75->enable_store, d75->enabled.words[0],
		 d75->enabled.words[1], (s64)d75->enabled.at);
	s31_d75_report_edge(dev, d75->generation, "DISABLE", 0x20104080, &d75->disable);
	s31_d75_report_edge(dev, d75->generation, "RESTORE", 0x20109c18, &d75->restore);
	dev_info(dev,
		 "S31_D75_MPDU_BB v=1 generation=%llu attempt=1 addr=20109c18 before=%08x/%08x before_at=%lld after=%08x/%08x after_at=%lld\n",
		 d75->generation, d75->mpdu_before.words[0], d75->mpdu_before.words[1],
		 (s64)d75->mpdu_before.at, d75->mpdu_after.words[0], d75->mpdu_after.words[1],
		 (s64)d75->mpdu_after.at);
	dev_info(dev,
		 "S31_D75_RESULT v=1 generation=%llu attempt=1 outcome=%s stage=%s first_failure=%s mpdu_valid=%u rx=unvalidated bad_pair=%08x/%08x bad_at=%lld window_begin=%lld deadline=%lld inverse_cutoff=%lld lease_deadline_ms=%llu d73_inverse=%lld d72_inverse=%lld d71_inverse=%lld fe_inverse=%lld reset_required=1\n",
		 d75->generation, ret ? "failed" : "diagnostic-pass", stage, failure ?: "none",
		 sample, d75->bad_bb.words[0], d75->bad_bb.words[1], (s64)d75->bad_bb.at,
		 (s64)d75->begin, (s64)rc->deadline, (s64)d75->inverse_cutoff,
		 rc->p->runtime->deadline_ms,
		 (s64)window->d73_restore.store,
		 (s64)window->d72_restore.store, (s64)window->d71_restore.store, (s64)fe_inverse);
}

static void s31_d71_report_edge(const struct s31_rc_trial *rc, const char *phase,
				const struct s31_d71_edge *edge, unsigned int trial)
{
	if (!edge->begin)
		return;
	dev_info(rc->p->dev,
		 "S31_D%u_EDGE v=1 generation=%llu attempt=1 phase=%s addr=%s begin=%lld store=%lld end=%lld attempted=%u verified=%u\n",
		 trial, rc->p->runtime->session.lease.live.generation, phase,
		 trial == 71 ? "2010f00c" : "2010f018", (s64)edge->begin, (s64)edge->store,
		 (s64)edge->end, !!edge->store, edge->verified);
	s31_d71_report_pair(rc, phase, "before", &edge->before, trial);
	s31_d71_report_pair(rc, phase, "after", &edge->after, trial);
}

static bool s31_rx_phy_coex_sample(const struct s31_rx_phy_snapshot *s, u32 clock)
{
	return s->valid == GENMASK(S31_RX_PHY_WORDS - 1, 0) &&
	       s->words[S31_RX_PHY_LPCON_CLK] == clock;
}

/* The full PREPARED guard expects the last verified LPCON endpoint. */
static bool s31_worker_mac_rx_coex_live(const struct s31_rc_trial *rc)
{
	return s31_worker_mac_on_rx_live(rc) &&
	       s31_worker_rf_pwr_match(rc->p, rc->clocks, S31_RF_PWC_ON) &&
	       s31_worker_mac_on_rx_live(rc);
}

static bool s31_worker_mac_rx_coex_read(const struct s31_rc_trial *rc, u32 *word)
{
	void __iomem *reg = rc->p->lp + S31_LPCON_CLK_CONF;

	if (!s31_worker_mac_rx_coex_live(rc))
		return false;
	*word = readl(reg);
	return s31_worker_mac_rx_coex_live(rc) && readl(reg) == *word &&
	       s31_worker_mac_rx_coex_live(rc);
}

/*
 * Use the independent live guard during the change and recovery from an
 * uncertain readback. The existing MAC profile pins ownership and DMA.
 */
static noinline int s31_worker_mac_rx_coex(struct s31_rc_trial *rc, bool enable,
					   bool *attempted, bool *restored)
{
	struct s31_prepared_bench *p = rc->p;
	u32 ctrl, old, next, readback;
	const char *edge = enable ? "set" : "restore";

	if (!p->lp || rc->joint->expected[S31_MAC_RELOAD_CTRL] != 0x0005b000 ||
	    !s31_worker_mac_rx_coex_live(rc) ||
	    !s31_worker_mac_reload_pair(rc, rc->joint->regs[S31_MAC_RELOAD_CTRL],
					0, &ctrl, false, NULL) || ctrl != 0x0005b000 ||
	    !s31_worker_mac_rx_coex_read(rc, &old) ||
	    (old & ~S31_LPCON_CLK_COEX) != S31_LPCON_CLK_BASE ||
	    (enable && old != S31_LPCON_CLK_BASE))
		return -EIO;

	next = enable ? old | S31_LPCON_CLK_COEX : old & ~S31_LPCON_CLK_COEX;
	if (next == old) {
		p->mac_rx_coex_on = false;
		*restored = true;
		/* A dropped set is clean; a gate lost during RX is a failure. */
		return -EIO;
	}

	*attempted = true;
	writel(next, p->lp + S31_LPCON_CLK_CONF);
	if (!s31_worker_mac_rx_coex_read(rc, &readback) || readback != next)
		return -EIO;

	p->mac_rx_coex_on = enable;
	*restored = !enable;
	dev_info(p->dev,
		 "S31_MAC_RX_COEX_VERIFIED edge=%s addr=2010f018 from=%08x to=%08x ns=%lld ctrl=%08x\n",
		 edge, old, readback, (s64)ktime_get(), ctrl);
	return 0;
}

/*
 * D66 changes only FE[9:8], with MAC RX disabled at both edges.
 * Publish the exact new journal expectation only after paired readback.
 * Any failure is terminal in the caller, including a failed readback.
 */
static noinline int s31_worker_mac_rx_release(struct s31_rc_trial *rc, bool release)
{
	struct s31_prepared_bench *p = rc->p;
	void __iomem *addr = p->b->fe + 0x890;
	u32 old = release ? S31_MAC_RX_FE_FORCED_OFF : S31_MAC_RX_FE_RELEASED;
	u32 next = release ? S31_MAC_RX_FE_RELEASED : S31_MAC_RX_FE_FORCED_OFF;
	const char *edge = release ? "release" : "restore";

	if (!p->worker_mac_on_rx_release || !p->worker_mac_on_rx_window ||
	    !rc->rx_window || rc->joint->expected[S31_MAC_RELOAD_CTRL] != 0x0005b000 ||
	    p->rx_pbus.status != old ||
	    !s31_worker_mac_rx_window_active(rc, old))
		return -EIO;

	dev_info(p->dev, "S31_MAC_RX_RELEASE_STORE edge=%s from=%08x to=%08x\n",
		 edge, old, next);
	if (!s31_worker_mac_rx_window_active(rc, old) ||
	    !s31_worker_rx_word_matches(addr, old) || !s31_worker_mac_on_rx_live(rc))
		return -EIO;
	writel(next, addr);
	if (!s31_worker_rx_word_matches(addr, next))
		return -EIO;
	p->rx_pbus.status = next;
	if (!s31_worker_mac_rx_window_active(rc, next))
		return -EIO;
	dev_info(p->dev, "S31_MAC_RX_RELEASE_VERIFIED edge=%s fe=%08x\n", edge, next);
	return 0;
}

/*
 * D67 follows the changed words in hal_sniffer_enable, then reverses them.
 * Bits 0..3 already read zero. The SDK disable routine would set them.
 */
static noinline int s31_worker_mac_rx_sniffer(struct s31_rc_trial *rc, u32 *expected,
					      const u8 *cpu, dma_addr_t dma, u32 baseline,
					      bool install)
{
	const u32 words[] = { baseline, 0x0003e7c0, 0x0003e6c0, 0x0003e440 };
	struct s31_mac_on_rx *joint = rc->joint;
	struct s31_mac_on_rx proposed = *joint;
	void __iomem *reg = joint->regs[S31_MAC_RX_POLICY];
	u32 proposed_words[S31_MAC_ON_WORDS];
	unsigned int i;
	u32 readback;
	bool guarded;

	if (baseline != S31_MAC_RX_POLICY_BASELINE ||
	    expected[S31_MAC_RELOAD_CTRL] != 0x0005b000)
		return -EIO;

	proposed.expected = proposed_words;
	for (i = 0; i < ARRAY_SIZE(words) - 1; i++) {
		unsigned int index = install ? i : ARRAY_SIZE(words) - 1 - i;
		unsigned int attempt = i + (install ? 1 : ARRAY_SIZE(words));
		u32 old = words[index];
		u32 next = words[install ? index + 1 : index - 1];

		if (expected[S31_MAC_RX_POLICY] != old ||
		    !s31_worker_mac_rx_window_active(rc, S31_MAC_RX_FE_FORCED_OFF))
			return -EIO;
		dev_info(rc->p->dev,
			 "S31_MAC_RX_SNIFFER_STORE attempt=%u addr=201040e4 from=%08x to=%08x\n",
			 attempt, old, next);
		if (!s31_worker_mac_rx_window_active(rc, S31_MAC_RX_FE_FORCED_OFF) ||
		    (install && (!s31_worker_mac_reload_desc(cpu, dma, rc, true) ||
				 !ktime_before(ktime_add_us(ktime_get(),
							    S31_MAC_RX_WINDOW_US + 1000),
					       rc->deadline))) ||
		    !s31_worker_mac_on_rx_live(rc))
			return -EIO;
		writel(next, reg);
		if (!s31_worker_mac_reload_pair(rc, reg, S31_MAC_RX_POLICY_ADDR,
						&readback, false, NULL) || readback != next)
			return -EIO;

		/* Check the full guard against the proposed word before publishing it. */
		memcpy(proposed_words, expected, sizeof(proposed_words));
		proposed_words[S31_MAC_RX_POLICY] = next;
		proposed.guard_checks = joint->guard_checks;
		rc->joint = &proposed;
		guarded = s31_worker_mac_rx_window_active(rc, S31_MAC_RX_FE_FORCED_OFF);
		rc->joint = joint;
		if (!guarded)
			return -EIO;
		joint->guard_checks = proposed.guard_checks;
		expected[S31_MAC_RX_POLICY] = next;
		dev_info(rc->p->dev,
			 "S31_MAC_RX_SNIFFER_VERIFIED attempt=%u addr=201040e4 pair=%08x/%08x\n",
			 attempt, readback, readback);
	}
	return 0;
}

/*
 * D92: isolate hal_init's low-byte 0 -> 1 update. The receiving
 * reference also sets bit 27; that separate change is not admitted.
 * The legacy CSI, TX inventory, descriptor geometry and CTRL are fixed.
 */
static noinline bool s31_d92_format_edge(struct s31_rc_trial *rc,
					 struct s31_mac_reload *reload,
					 const u8 *cpu, dma_addr_t dma, bool set)
{
	u32 old = set ? 0x00280100 : 0x00280101;
	u32 next = old ^ BIT(0);
	bool *attempted = set ? &reload->d92_set_attempted :
			       &reload->d92_restore_attempted;
	bool *verified = set ? &reload->d92_set_verified :
			      &reload->d92_restore_verified;
	u32 word;

	if (!rc->p->worker_mac_rx_format_d92 ||
	    rc->p->rx_dma_capacity != S31_RX_DMA_CAPACITY_1700 ||
	    rc->rx_window != reload || *attempted ||
	    (!set && !reload->d92_set_verified) ||
	    rc->joint->expected[S31_MAC_RELOAD_CTRL] != 0x0005b000 ||
	    reload->format[1] != old ||
	    !ktime_before(ktime_get(), rc->deadline) ||
	    !s31_worker_mac_rx_window_active(rc, S31_MAC_RX_FE_FORCED_OFF) ||
	    (set && !s31_worker_mac_reload_desc(cpu, dma, rc, true)) ||
	    !s31_worker_mac_reload_pair(rc, reload->regs[1], 0x20104098,
					&word, false, NULL) || word != old)
		return false;

	dev_info(rc->p->dev, "S31_D92_FORMAT_STORE phase=%s addr=20104098 from=%08x to=%08x\n",
		 set ? "set" : "restore", old, next);
	if (!s31_worker_mac_rx_window_active(rc, S31_MAC_RX_FE_FORCED_OFF) ||
	    !ktime_before(ktime_get(), rc->deadline) ||
	    !s31_worker_mac_on_rx_live(rc))
		return false;

	*attempted = true;
	writel(next, reload->regs[1]);
	if (!s31_worker_mac_reload_pair(rc, reload->regs[1], 0x20104098,
					&word, false, NULL) || word != next)
		return false;

	/* Only the verified exact word becomes the inventory expectation. */
	reload->format[1] = next;
	if (!s31_worker_mac_rx_window_active(rc, S31_MAC_RX_FE_FORCED_OFF) ||
	    (set && !s31_worker_mac_reload_desc(cpu, dma, rc, true)) ||
	    !ktime_before(ktime_get(), rc->deadline))
		return false;

	*verified = true;
	dev_info(rc->p->dev, "S31_D92_FORMAT_VERIFIED phase=%s addr=20104098 pair=%08x/%08x\n",
		 set ? "set" : "restore", word, word);
	return true;
}

static bool s31_worker_mac_rx_window_observe(struct s31_rc_trial *rc, const char *phase)
{
	static const unsigned int indices[] = {
		S31_MAC_RELOAD_NEXT, S31_MAC_RELOAD_LAST, S31_MAC_RELOAD_EVENT,
	};
	u32 words[ARRAY_SIZE(indices)];
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(indices); i++)
		if (!s31_worker_mac_reload_pair(rc, rc->joint->regs[indices[i]],
						0, &words[i], false, NULL))
			return false;
	dev_info(rc->p->dev, "S31_MAC_RX_WINDOW_RAW phase=%s next=%08x last=%08x event=%08x\n",
		 phase, words[0], words[1], words[2]);
	return true;
}

static void s31_worker_mac_rx_window_sample(struct s31_mac_rx_window_sample *sample,
					    const u8 *cpu)
{
	unsigned int i, j;

	dma_rmb();
	for (i = 0; i < sizeof(sample->desc); i++)
		sample->desc[i] = READ_ONCE(cpu[i]);
	for (i = 0; i < S31_RX_DMA_COUNT; i++)
		for (j = 0; j < S31_MAC_RX_WINDOW_BYTES; j++)
			sample->data[i][j] = READ_ONCE(cpu[S31_RX_DMA_DESC_BYTES +
							 i * S31_RX_DMA_BUF_SIZE + j]);
	for (i = 0; i < S31_RX_DMA_COUNT; i++) {
		const u8 *buf = cpu + S31_RX_DMA_DESC_BYTES + i * S31_RX_DMA_BUF_SIZE;
		u16 nonzero = 0;

		for (j = S31_MAC_RX_WINDOW_BYTES; j < S31_RX_DMA_BUF_SIZE; j++)
			nonzero += !!READ_ONCE(buf[j]);
		sample->tail_nonzero[i] = nonzero;
	}
}

static bool s31_worker_mac_rx_window_geometry(const struct s31_mac_rx_window *window,
					      u32 capacity)
{
	unsigned int i;

	/* Tail counts are observational and must not gate rollback. */
	if (memcmp(window->after[0].desc, window->after[1].desc,
		   sizeof(window->after[0].desc)) ||
	    memcmp(window->after[0].data, window->after[1].data,
		   sizeof(window->after[0].data)))
		return false;
	for (i = 0; i < S31_RX_DMA_DESC_BYTES; i += S31_RX_DMA_DESC_SIZE) {
		const u8 *before = window->before.desc + i;
		const u8 *after = window->after[0].desc + i;
		u32 size = before[0] | ((before[1] & 0x3f) << 8);
		u32 length = (after[1] >> 6) | (after[2] << 2) |
			     ((after[3] & 0x0f) << 10);

		/* Size occupies control bits 13:0. Buffer and next must be exact. */
		if (size != capacity || after[0] != before[0] ||
		    ((after[1] ^ before[1]) & 0x3f) || length > capacity ||
		    memcmp(before + 4, after + 4, 8))
			return false;
	}
	return true;
}

static unsigned int s31_worker_mac_rx_window_report(struct s31_rc_trial *rc,
						    const struct s31_mac_rx_window *window,
						    unsigned int *changed)
{
	unsigned int i, j, buffers = 0;

	for (i = 0; i < S31_RX_DMA_COUNT; i++) {
		const u8 *before = window->before.data[i];
		const u8 *after = window->after[0].data[i];
		unsigned int offset = i * S31_RX_DMA_DESC_SIZE;
		unsigned int old_nonzero = 0, new_nonzero = 0;

		*changed += !!memcmp(window->before.desc + offset,
				     window->after[0].desc + offset, 4);
		buffers += !!memcmp(before, after, S31_MAC_RX_WINDOW_BYTES);
		for (j = 0; j < S31_MAC_RX_WINDOW_BYTES; j++) {
			old_nonzero += !!before[j];
			new_nonzero += !!after[j];
		}
		dev_info(rc->p->dev,
			 "S31_MAC_RX_WINDOW_DESC index=%u before=%12phN after=%12phN/%12phN nonzero=%u/%u\n",
			 i, window->before.desc + offset, window->after[0].desc + offset,
			 window->after[1].desc + offset, old_nonzero, new_nonzero);
		for (j = 0; j < S31_MAC_RX_WINDOW_BYTES; j += 32)
			dev_info(rc->p->dev,
				 "S31_MAC_RX_WINDOW_BYTES index=%u offset=%u before=%32phN after=%32phN\n",
				 i, j, before + j, after + j);
	}
	return buffers;
}

static void s31_worker_mac_rx_window_report_tail(struct s31_rc_trial *rc,
						 const struct s31_mac_rx_window *window)
{
	unsigned int i;

	for (i = 0; i < S31_RX_DMA_COUNT; i++) {
		unsigned int before = window->before.tail_nonzero[i];
		unsigned int a = window->after[0].tail_nonzero[i];
		unsigned int b = window->after[1].tail_nonzero[i];
		const char *classification = "inconclusive";

		/* Matching nonzero counts do not imply matching bytes. */
		if (!before && a == b)
			classification = a ? "observed-nonzero" : "zero-baseline";
		dev_info(rc->p->dev,
			 "S31_D88_TAIL index=%u before=%u a=%u b=%u classification=%s\n",
			 i, before, a, b, classification);
	}
}

static noinline int s31_worker_mac_rx_window_trial(struct s31_rc_trial *rc,
						   struct s31_mac_reload *reload,
						   struct s31_mac_rx_window *window,
						   u32 *expected, const u8 *cpu,
						   dma_addr_t dma, u32 encoding)
{
	struct s31_prepared_bench *p = rc->p;
	struct s31_mac_on_rx *joint = rc->joint;
	void __iomem *gate = p->b->rx_agc + S31_RX_AGC_GATE;
	u32 *ctrl = &expected[S31_MAC_RELOAD_CTRL];
	u32 active_ctrl = s31_mac_rx_window_active_ctrl(p);
	ktime_t combined = rc->deadline, start, disable_verified = 0, fe_released = 0;
	ktime_t fe_inverse = 0;
	const char *stage = "entry";
	const char *evidence = "unverified";
	const char *d75_failure = NULL;
	struct s31_d75_window *d75 = &window->d75;
	bool d75_unwinding = false;
	unsigned int pulses = 0, changed = 0, buffers = 0;
	bool disabled = false, restored = false, rx_started = false;
	bool coex_attempted = false, coex_restored = false, coex_inverse = false;
	bool coex_samples_ok = true, d71_samples_ok = true;
	const struct s31_rx_phy_snapshot *pre = &window->phy[S31_RX_PHY_PRE];
	struct s31_d71_edge *set = &window->d71_set, *inverse = &window->d71_restore;
	struct s31_d71_edge *gate_set = &window->d72_set, *gate_inverse = &window->d72_restore;
	struct s31_d71_edge *d73_set = &window->d73_set, *d73_inverse = &window->d73_restore;
	u32 lp_gate = S31_LPCON_CLK_BASE |
		      (p->worker_mac_on_rx_d72 ? S31_LPCON_CLK_WIFIPWR : 0) |
		      (p->worker_mac_on_rx_d73 ? S31_LPCON_CLK_COEX : 0);
	u32 saved_gate, enabled_gate, saved_ctrl, saved_policy;
	u32 fe = S31_MAC_RX_FE_FORCED_OFF;
	s64 elapsed = 0;
	int ret = -EIO;

	d75->begin = ktime_get();
	rc->deadline = min(combined, ktime_add_ms(d75->begin, S31_MAC_ON_RX_WINDOW_MS));
	rc->rx_window = reload;
	if (p->worker_mac_on_rx_d75) {
		d75->reload = reload;
		d75->generation = p->runtime->session.lease.live.generation;
	}
	if (reload->enable_attempted != 2 || reload->enable_verified != 2 ||
	    reload->enable_checkpoints != 3 || reload->tx_checkpoints != 3 ||
	    reload->tx_pairs != 3 * ARRAY_SIZE(reload->tx_before) ||
	    joint->reload_state != S31_MAC_RELOAD_CLEARED || encoding == U32_MAX ||
	    expected[S31_MAC_RELOAD_BASE] != encoding || *ctrl != 0x0005b000 ||
	    !joint->agc_tracked || (joint->gate & ~S31_RX_AGC_DISABLE) != 0xc3c4bef5 ||
	    joint->agc != 0x32404ffe || !s31_worker_rc_check(rc) ||
	    !s31_worker_mac_rx_window_inventory(rc) ||
	    !s31_worker_mac_reload_desc(cpu, dma, rc, true))
		goto report;

	if (p->worker_mac_on_rx_coex &&
	    (!p->worker_mac_on_rx_phy_snapshot || !p->worker_mac_on_rx_sniffer ||
	     !p->worker_mac_on_rx_release || !p->lp))
		goto report;

	saved_policy = expected[S31_MAC_RX_POLICY];
	saved_gate = joint->gate;
	enabled_gate = saved_gate & ~S31_RX_AGC_DISABLE;
	saved_ctrl = joint->agc;
	stage = "analog-enter";
	if (s31_worker_rx_pbus_enter(rc) || s31_worker_rx_clock(rc, true) ||
	    s31_worker_rx_pbus_sequence(rc, s31_rx_pbus_on, ARRAY_SIZE(s31_rx_pbus_on)) ||
	    s31_worker_rx_agc_store(rc, gate, saved_gate, enabled_gate) ||
	    s31_worker_rx_agc_pulse(rc, saved_ctrl, &pulses))
		goto report;

	stage = "before-enable";
	if (!s31_worker_mac_rx_window_active(rc, fe))
		goto report;
	if (p->worker_mac_on_rx_phy_snapshot)
		s31_rx_phy_capture(rc, &window->phy[S31_RX_PHY_PRE], S31_RX_PHY_PRE, fe);
	if (p->worker_mac_on_rx_coex &&
	    !s31_rx_phy_coex_sample(&window->phy[S31_RX_PHY_PRE], S31_LPCON_CLK_BASE)) {
		stage = "coex-pre";
		goto report;
	}
	if (p->worker_mac_on_rx_d71 && !s31_d71_pre_live(pre)) {
		stage = "d71-pre";
		goto report;
	}
	if (!s31_worker_mac_rx_window_observe(rc, "before") ||
	    !s31_worker_mac_reload_desc(cpu, dma, rc, true))
		goto report;
	s31_worker_mac_rx_window_sample(&window->before, cpu);
	if (!s31_worker_mac_reload_desc(window->before.desc, dma, rc, true))
		goto report;
	dev_info(p->dev, "S31_MAC_RX_WINDOW_ACTIVE fe=4080ca50 pa=01017e00/00040000 clk1=001be7ff\n");

	dma_wmb();
	if (p->worker_mac_rx_format_d92) {
		stage = "d92-format-set";
		if (!s31_d92_format_edge(rc, reload, cpu, dma, true))
			goto report;
	}
	if (p->worker_mac_on_rx_sniffer) {
		stage = "sniffer-install";
		if (s31_worker_mac_rx_sniffer(rc, expected, cpu, dma, saved_policy, true))
			goto report;
	}
	if (p->worker_mac_on_rx_release) {
		stage = "fe-release";
		if (!s31_worker_mac_reload_desc(cpu, dma, rc, true) ||
		    !ktime_before(ktime_add_us(ktime_get(), S31_MAC_RX_WINDOW_US + 1000),
				  rc->deadline) ||
		    s31_worker_mac_rx_release(rc, true))
			goto report;
		fe = S31_MAC_RX_FE_RELEASED;
		if (p->worker_mac_on_rx_d71)
			fe_released = ktime_get();
		stage = "before-enable";
	}
	if (!s31_worker_mac_rx_window_active(rc, fe))
		goto report;
	if (p->worker_mac_on_rx_coex) {
		stage = "coex-set";
		if (!ktime_before(ktime_add_us(ktime_get(), S31_MAC_RX_WINDOW_US + 1000),
				  rc->deadline) ||
		    s31_worker_mac_rx_coex(rc, true, &coex_attempted, &coex_restored) ||
		    !s31_worker_mac_rx_window_active(rc, fe))
			goto report;
		stage = "before-enable";
	}
	dev_info(p->dev, "S31_MAC_RX_WINDOW_STORE attempt=1 addr=20104080 value=%08x\n",
		 active_ctrl);
	if ((p->worker_mac_on_rx_release &&
	     (!s31_worker_mac_reload_desc(cpu, dma, rc, true) ||
	      !s31_worker_mac_rx_window_active(rc, fe) ||
	      !ktime_before(ktime_add_us(ktime_get(), S31_MAC_RX_WINDOW_US + 1000),
			    rc->deadline))) ||
	    !s31_worker_mac_on_rx_live(rc))
		goto report;
	if (p->worker_mac_on_rx_d73)
		dev_info(p->dev, "S31_D73_ADMISSION local_us=%lld session_ms=%lld\n",
			 ktime_us_delta(rc->deadline, ktime_get()),
			 (s64)p->runtime->deadline_ms - (s64)s31_runtime_now_ms(p) -
			 (s64)rc->reserve);
	if (p->worker_mac_on_rx_d71) {
		stage = "d71-set";
		if (s31_d71_transition(rc, pre, set, true, false) ||
		    !s31_d71_window_time(rc, p->worker_mac_on_rx_d72 ?
					 2 * S31_D72_GATE_EDGE_RESERVE_MS +
					 s31_d73_post_rx_ms(rc) + s31_d73_reserve(rc) : 0))
			goto report;
	}
	if (p->worker_mac_on_rx_d72) {
		stage = "d72-set";
		if (s31_d72_transition(rc, &set->after.words[0], gate_set, true) ||
		    !s31_d71_window_time(rc, S31_D72_GATE_EDGE_RESERVE_MS +
					 s31_d73_post_rx_ms(rc) + s31_d73_reserve(rc)))
			goto report;
	}
	if (p->worker_mac_on_rx_d73) {
		stage = "d73-set";
		if (s31_d73_transition(rc, &gate_set->after.words[0], d73_set, true,
				       false, false) ||
		    !s31_d71_window_time(rc, S31_D72_GATE_EDGE_RESERVE_MS +
					 S31_D73_COEX_EDGE_RESERVE_MS +
					 s31_d73_post_rx_ms(rc) +
					 (p->worker_mac_on_rx_d75 ? S31_D75_SET_MS : 0)))
			goto report;
	}
	if (p->worker_mac_on_rx_d75) {
		stage = "d75-set";
		rc->d75 = d75;
		if (!s31_d75_transition(rc, true))
			goto report;
		stage = "d75-before-enable";
		if (!s31_worker_mac_reload_desc(cpu, dma, rc, true) ||
		    !s31_d75_guard(rc) ||
		    !s31_d71_window_time(rc, s31_d73_post_rx_ms(rc) +
					 S31_D72_GATE_EDGE_RESERVE_MS +
					 S31_D73_COEX_EDGE_RESERVE_MS))
			goto report;
		d75->enable_store = ktime_get();
	}
	writel(active_ctrl, joint->regs[S31_MAC_RELOAD_CTRL]);
	*ctrl = active_ctrl;
	start = ktime_get();
	rx_started = true;
	stage = "after-enable";
	if (rc->d75) {
		if (!s31_d75_access(rc) || !s31_d75_bb_live(rc))
			goto report;
		s31_d75_read_pair(joint->regs[S31_MAC_RELOAD_CTRL], &d75->enabled);
		if (!s31_d75_pair_is(&d75->enabled, *ctrl))
			goto report;
	}
	if (!s31_worker_mac_rx_window_active(rc, fe))
		goto report;

	if (rc->d75) {
		stage = "d75-hold-reserve";
		if (!s31_d75_time(rc, S31_D74_INVERSE_MS + S31_D75_INVERSE_MS +
				 S31_MAC_RX_WINDOW_US / 1000 + 1))
			goto report;
		usleep_range(S31_MAC_RX_WINDOW_US, S31_MAC_RX_WINDOW_US + 1000);
		s31_d74_observe(rc, &window->mpdu, pre, NULL, true);
		goto d75_inverse;
	}

	if (p->worker_mac_on_rx_phy_snapshot)
		s31_rx_phy_capture(rc, &window->phy[S31_RX_PHY_POST_RX], S31_RX_PHY_POST_RX, fe);

	if (p->worker_mac_on_rx_coex &&
	    !s31_rx_phy_coex_sample(&window->phy[S31_RX_PHY_POST_RX],
				    S31_LPCON_CLK_BASE | S31_LPCON_CLK_COEX)) {
		coex_samples_ok = false;
		goto disable;
	}

	if (p->worker_mac_on_rx_d71 &&
	    !s31_d71_sample(&window->phy[S31_RX_PHY_POST_RX],
			    S31_LPCON_WIFI_RC_SLOW, pre->d71.words[0].force, lp_gate)) {
		d71_samples_ok = false;
		if (!p->worker_mac_on_rx_d73)
			goto disable;
	}

	if (p->worker_mac_on_rx_d74)
		s31_d74_observe(rc, &window->mpdu, pre, &window->phy[S31_RX_PHY_POST_RX], false);
	stage = "before-disable";
	usleep_range(S31_MAC_RX_WINDOW_US, S31_MAC_RX_WINDOW_US + 1000);
	if (!s31_worker_mac_rx_window_active(rc, fe))
		goto report;
	if (p->worker_mac_on_rx_phy_snapshot)
		s31_rx_phy_capture(rc, &window->phy[S31_RX_PHY_POST_WINDOW],
				   S31_RX_PHY_POST_WINDOW, fe);
	if (p->worker_mac_on_rx_coex)
		coex_samples_ok = s31_rx_phy_coex_sample(&window->phy[S31_RX_PHY_POST_WINDOW],
							 S31_LPCON_CLK_BASE | S31_LPCON_CLK_COEX);
	if (p->worker_mac_on_rx_d71)
		d71_samples_ok &= s31_d71_sample(&window->phy[S31_RX_PHY_POST_WINDOW],
						 S31_LPCON_WIFI_RC_SLOW,
						 pre->d71.words[0].force, lp_gate);
	if (p->worker_mac_on_rx_d74)
		s31_d74_observe(rc, &window->mpdu, pre, &window->phy[S31_RX_PHY_POST_WINDOW], true);
disable:
	dev_info(p->dev, "S31_MAC_RX_WINDOW_STORE attempt=2 addr=20104080 value=0005b000\n");
	if ((p->worker_mac_on_rx_release && !s31_worker_mac_rx_window_active(rc, fe)) ||
	    !s31_worker_mac_on_rx_live(rc))
		goto report;
	writel(0x0005b000, joint->regs[S31_MAC_RELOAD_CTRL]);
	*ctrl = 0x0005b000;
	elapsed = ktime_us_delta(ktime_get(), start);
	stage = "after-disable";
	if (!s31_worker_mac_rx_window_active(rc, fe))
		goto report;
	disabled = true;
	goto downstream_inverse;

d75_inverse:
	d75_unwinding = true;
	if (d75->enable_store) {
		stage = "d75-mac-disable";
		dev_info(p->dev, "S31_MAC_RX_WINDOW_STORE attempt=2 addr=20104080 value=0005b000\n");
		if (!s31_d75_disable(rc, ctrl))
			goto report;
		elapsed = ktime_us_delta(d75->disable.end, start);
		disabled = true;
		disable_verified = d75->disable.end;
	}
	stage = "d75-restore";
	if (!s31_d75_transition(rc, false))
		goto report;

downstream_inverse:
	if (p->worker_mac_on_rx_d71) {
		if (!rc->d75)
			disable_verified = ktime_get();
		if (p->worker_mac_on_rx_d73) {
			stage = "d73-restore";
			if (s31_d73_inverse(rc, gate_set, d73_set, d73_inverse,
					    rx_started, disabled))
				goto report;
		}
		if (p->worker_mac_on_rx_d72) {
			stage = "d72-restore";
			if (s31_d72_inverse(rc, set, gate_set, gate_inverse, rx_started, disabled))
				goto report;
			if (!gate_inverse->store)
				d71_samples_ok = false;
		}
		stage = "d71-restore";
		if (!s31_d71_can_inverse(set, inverse, rx_started, disabled) ||
		    s31_d71_transition(rc, pre, inverse, false, false))
			goto report;
	}

	if (p->worker_mac_on_rx_coex) {
		stage = "coex-restore";
		coex_inverse = true;
		if (s31_worker_mac_rx_coex(rc, false, &coex_attempted, &coex_restored) ||
		    !s31_worker_mac_rx_window_active(rc, fe))
			goto report;
	}

	if (p->worker_mac_on_rx_release) {
		stage = "fe-restore";
		if (p->worker_mac_on_rx_d71)
			fe_inverse = ktime_get();
		if (s31_worker_mac_rx_release(rc, false))
			goto report;
		fe = S31_MAC_RX_FE_FORCED_OFF;
	}

	if (p->worker_mac_on_rx_sniffer) {
		stage = "sniffer-restore";
		if (s31_worker_mac_rx_sniffer(rc, expected, cpu, dma, saved_policy, false))
			goto report;
	}

	if (p->worker_mac_rx_format_d92 && reload->d92_set_verified) {
		stage = "d92-format-restore";
		if ((rx_started && !disabled) ||
		    !s31_d92_format_edge(rc, reload, cpu, dma, false))
			goto report;
	}

	if (rc->d75 && !rx_started)
		goto analog_inverse;

	stage = "snapshot";
	if (!s31_worker_mac_rx_window_observe(rc, "after") ||
	    !s31_worker_mac_rx_window_active(rc, fe))
		goto report;
	s31_worker_mac_rx_window_sample(&window->after[0], cpu);
	s31_worker_mac_rx_window_sample(&window->after[1], cpu);
	if (!s31_worker_mac_rx_window_geometry(window, p->rx_dma_capacity) ||
	    !s31_worker_mac_rx_window_active(rc, fe))
		goto report;

analog_inverse:
	stage = "analog-inverse";
	if (s31_worker_rx_agc_store(rc, gate, enabled_gate, saved_gate) ||
	    s31_worker_rx_pbus_sequence(rc, s31_rx_pbus_off, ARRAY_SIZE(s31_rx_pbus_off)) ||
	    s31_worker_rx_clock(rc, false) || s31_worker_rx_pbus_exit(rc) ||
	    p->rx_pbus.commands != ARRAY_SIZE(s31_rx_pbus_on) + ARRAY_SIZE(s31_rx_pbus_off) ||
	    !s31_worker_rc_check(rc) || !s31_worker_mac_rx_window_inventory(rc))
		goto report;
	restored = true;
	if (rx_started && coex_samples_ok && (p->worker_mac_on_rx_d73 || d71_samples_ok)) {
		buffers = s31_worker_mac_rx_window_report(rc, window, &changed);
		evidence = changed || buffers ? "raw-candidate" : "no-frame-evidence";
	}
	if (!d71_samples_ok) {
		stage = "d71-snapshot";
		goto report;
	}
	if (!coex_samples_ok) {
		stage = "coex-snapshot";
		goto report;
	}
	stage = "complete";
	if (!d75_failure) {
		ret = 0;
		if (rx_started)
			s31_worker_mac_rx_window_report_tail(rc, window);
	}
report:
	if (rc->d75 && !d75_unwinding) {
		d75_failure = stage;
		goto d75_inverse;
	}
	if (p->worker_mac_on_rx_d73) {
		if (!rc->d75 && !rx_started && d73_set->begin)
			s31_d73_inverse(rc, gate_set, d73_set, d73_inverse, rx_started, disabled);
		s31_d71_report_edge(rc, "SET", d73_set, 73);
		s31_d71_report_edge(rc, "RESTORE", d73_inverse, 73);
	}
	if (p->worker_mac_on_rx_d72) {
		if (!rc->d75 && !rx_started && gate_set->store &&
		    (!d73_set->begin || d73_inverse->verified))
			s31_d72_inverse(rc, set, gate_set, gate_inverse, rx_started, disabled);
		s31_d71_report_edge(rc, "SET", gate_set, 72);
		s31_d71_report_edge(rc, "RESTORE", gate_inverse, 72);
	}
	if (p->worker_mac_on_rx_d71) {
		if (!rc->d75 && !rx_started && (!d73_set->begin || d73_inverse->verified) &&
		    (!gate_set->store || gate_inverse->verified) &&
		    s31_d71_can_inverse(set, inverse, rx_started, disabled))
			s31_d71_transition(rc, pre, inverse, false, !set->verified);
		s31_d71_report_edge(rc, "SET", set, 71);
		s31_d71_report_edge(rc, "RESTORE", inverse, 71);
		dev_info(p->dev,
			 "S31_D71_RESULT v=1 generation=%llu attempt=1 outcome=%s fe_released=%lld rx_start=%lld disabled=%lld fe_inverse=%lld\n",
			 p->runtime->session.lease.live.generation, ret ? "fail-stop" : "verified",
			 (s64)fe_released, rx_started ? (s64)start : 0,
			 (s64)disable_verified, (s64)fe_inverse);
	}
	if (p->worker_mac_on_rx_coex) {
		/* Never attempt a new MAC disable or unpin the existing owner. */
		if (coex_attempted && !coex_inverse && (!rx_started || disabled))
			s31_worker_mac_rx_coex(rc, false, &coex_attempted, &coex_restored);
		dev_info(p->dev,
			 "S31_MAC_RX_COEX outcome=%s attempted=%u restored=%u\n",
			 !ret ? "verified" : (rx_started && !disabled) ||
			 (coex_attempted && !coex_restored) ? "fail-stop" : "failed",
			 coex_attempted, coex_restored);
	}
	if (p->worker_mac_rx_format_d92)
		dev_info(p->dev,
			 "S31_D92_FORMAT_RESULT set=%u/%u restore=%u/%u expected=%08x\n",
			 reload->d92_set_attempted, reload->d92_set_verified,
			 reload->d92_restore_attempted, reload->d92_restore_verified,
			 reload->format[1]);
	dev_info(p->dev,
		 "S31_MAC_RX_WINDOW outcome=%s stage=%s evidence=%s changed_ctrl=%u changed_buffers=%u hold_us=%u elapsed_us=%lld disabled_verified=%u analog_restored=%u pinned=%u\n",
		 ret ? "failed" : "observed", stage, evidence, changed, buffers,
		 S31_MAC_RX_WINDOW_US, elapsed, disabled, restored, !!p->mac_clock_attempted);
	if (p->worker_mac_on_rx_d75)
		s31_d75_report(rc, window, stage, d75_failure, ret, fe_inverse);
	/* On an uncertain disable, leave diagnostics to the existing failure path. */
	if (p->worker_mac_on_rx_phy_snapshot && (disabled || !rx_started)) {
		s31_rx_phy_report(rc, window);
		if (p->worker_mac_on_rx_d74 && !rc->d75)
			s31_d74_report(rc, &window->mpdu);
	}
	if (rc->d75)
		s31_d74_report(rc, &window->mpdu);
	if (p->worker_mac_on_rx_d78)
		s31_d78_report(rc, &window->mpdu);
	rc->d75 = NULL;
	rc->rx_window = NULL;
	rc->deadline = combined;
	return ret;
}

static int s31_worker_mac_clock_trial(struct s31_rc_trial *rc, u64 reserve,
				     void __iomem *rx, void __iomem *rx_window,
				     void __iomem *event, bool pin, const u8 *cpu, dma_addr_t dma)
{
	struct s31_prepared_bench *p = rc->p;
	struct s31_mac_clock_sample samples[ARRAY_SIZE(s31_mac_clock_words)];
	struct s31_mac_on_sample *base_samples = NULL;
	struct s31_mac_reload *reload = NULL;
	struct s31_mac_rx_window *window = NULL;
	void __iomem *regs[S31_MAC_ON_WORDS] = {};
	void __iomem *state_regs[ARRAY_SIZE(s31_mac_rx_state_addresses)] = {};
	unsigned int state_claimed = 0;
	unsigned int count = S31_MAC_CLOCK_WORDS;
	unsigned int clock_ms = s31_worker_mac_clock_ms(p);
	u32 survey[S31_MAC_RX_SURVEY_WORDS][2];
	u32 addresses[ARRAY_SIZE(regs)], expected[ARRAY_SIZE(regs)];
	struct s31_mac_on_rx joint = {
		.regs = regs, .expected = expected, .state_regs = state_regs,
	};
	u32 encoding = U32_MAX;
	unsigned int i, phase = 0, sampled = 0, claimed = 0;
	bool cac_changed = false, cac_observed = false, survey_ok = false;
	bool survey_started = false, base_restored = false, state_observed = false;
	const char *reload_stage = "entry";
	const char *tx_stage = "d63";
	int window_ret = 0, ret = -EIO;

	/* Keep D58 checkpoints out of the constrained kernel stack. */
	if (p->worker_mac_on_base) {
		base_samples = kcalloc(S31_MAC_ON_STAGES, sizeof(*base_samples),
				       GFP_KERNEL);
		if (!base_samples)
			return -ENOMEM;
	}
	memset(samples, 0xff, sizeof(samples));
	memset(survey, 0xff, sizeof(survey));
	if (p->worker_mac_rx_survey) {
		memcpy(addresses + count, s31_mac_rx_survey_addresses,
		       sizeof(s31_mac_rx_survey_addresses));
		/* c70 is already exclusively claimed by the D52 address window. */
		count += S31_MAC_RX_SURVEY_WORDS - 1;
		regs[count] = rx_window + 2 * sizeof(u32);
	}
	if (p->worker_mac_on_base) {
		unsigned int extra = S31_MAC_CLOCK_WORDS + S31_MAC_RX_SURVEY_WORDS;

		if (!p->worker_mac_rx_survey)
			goto report;
		regs[extra] = rx_window;
		regs[extra + 1] = rx_window + sizeof(u32);
		regs[extra + 2] = event;
		memcpy(addresses + extra, s31_mac_on_extra_addresses,
		       sizeof(s31_mac_on_extra_addresses));
		memcpy(expected + extra, s31_mac_on_extra_expected,
		       sizeof(s31_mac_on_extra_expected));
		memcpy(expected + S31_MAC_CLOCK_WORDS, s31_mac_on_survey_expected,
		       sizeof(s31_mac_on_survey_expected));
	}
	memcpy(addresses + S31_MAC_CLOCK_RX_WORDS, s31_mac_tx_addresses,
	       sizeof(s31_mac_tx_addresses));
	memcpy(addresses + S31_MAC_CLOCK_RX_WORDS + ARRAY_SIZE(s31_mac_tx_addresses),
	       s31_mac_response_addresses, sizeof(s31_mac_response_addresses));
	memcpy(expected, s31_mac_clock_rx_expected, sizeof(s31_mac_clock_rx_expected));
	memcpy(expected + S31_MAC_CLOCK_RX_WORDS, s31_mac_clock_tx_expected,
	       sizeof(s31_mac_clock_tx_expected));
	memcpy(expected + S31_MAC_CLOCK_RX_WORDS + ARRAY_SIZE(s31_mac_tx_addresses),
	       s31_mac_clock_response_expected, sizeof(s31_mac_clock_response_expected));

	rc->reserve = reserve;
	rc->deadline = ktime_add_us(ktime_get(), clock_ms * 1000);
	if (pin || p->mac_clock_attempted || p->mac_clock_verified ||
	    !s31_worker_bias_time_check(p, reserve + clock_ms, false) ||
	    !s31_worker_mac_clock_guard(rc))
		goto report;

	for (i = 0; i < S31_MAC_CLOCK_RX_WORDS; i++) {
		addresses[i] = 0x20104080 + i * sizeof(u32);
		regs[i] = rx + i * sizeof(u32);
	}
	for (i = S31_MAC_CLOCK_RX_WORDS; i < count; i++) {
		if (!request_mem_region(addresses[i], sizeof(u32), dev_name(p->dev)))
			goto report;
		claimed++;
		regs[i] = ioremap(addresses[i], sizeof(u32));
		if (!regs[i])
			goto report;
	}

	if (p->worker_mac_on_rx_state) {
		if (!p->worker_rfpll_ch7 || !p->worker_mac_on_rx_analog)
			goto report;
		for (i = 0; i < ARRAY_SIZE(state_regs); i++) {
			u32 addr = s31_mac_rx_state_addresses[i];

			if (!request_mem_region(addr, sizeof(u32), dev_name(p->dev)))
				goto report;
			state_claimed++;
			state_regs[i] = ioremap(addr, sizeof(u32));
			if (!state_regs[i])
				goto report;
		}
	}

	if ((p->worker_mac_on_rx_sniffer && !p->worker_mac_on_rx_release) ||
	    (p->worker_mac_on_rx_release && !p->worker_mac_on_rx_window) ||
	    (p->worker_mac_on_rx_window && !p->worker_mac_on_tx_isolation) ||
	    (p->worker_mac_on_tx_isolation && !p->worker_mac_on_rx_enable) ||
	    (p->worker_mac_on_rx_enable && !p->worker_mac_on_rx_format) ||
	    (p->worker_mac_on_rx_format && !p->worker_mac_on_rx_reload))
		goto report;

	if (p->worker_mac_on_rx_reload) {
		if (!p->worker_mac_on_rx_state)
			goto report;
		reload_stage = "alloc";
		reload = kcalloc(1, sizeof(*reload), GFP_KERNEL);
		if (!reload) {
			tx_stage = "alloc";
			goto report;
		}
		for (i = 0; i < ARRAY_SIZE(s31_mac_reload_format_addresses); i++) {
			u32 addr = s31_mac_reload_format_addresses[i];

			reload_stage = "claim";
			if (!request_mem_region(addr, sizeof(u32), dev_name(p->dev)))
				goto report;
			reload->claimed++;
			reload_stage = "map";
			reload->regs[i] = ioremap(addr, sizeof(u32));
			if (!reload->regs[i])
				goto report;
		}
		reload_stage = "d61";
	}

	if (p->worker_mac_on_tx_isolation) {
		for (i = 0; i < ARRAY_SIZE(s31_mac_tx_isolation_addresses); i++) {
			u32 addr = s31_mac_tx_isolation_addresses[i];

			reload->tx_stage = "claim";
			if (!request_mem_region(addr, sizeof(u32), dev_name(p->dev)))
				goto report;
			reload->tx_claimed++;
			reload->tx_stage = "map";
			reload->tx_regs[i] = ioremap(addr, sizeof(u32));
			if (!reload->tx_regs[i])
				goto report;
		}
		reload->tx_stage = "d63";
	}

	if (p->worker_mac_on_rx_window) {
		window = kcalloc(1, sizeof(*window), GFP_KERNEL);
		if (!window)
			goto report;
	}

	if (p->worker_mac_on_rx_d74 && window) {
		struct s31_d74_observer *observer = &window->mpdu;

		observer->generation = p->runtime->session.lease.live.generation;
		observer->map_reason = "claim";
		if (request_mem_region(S31_D74_MPDU_ADDR, sizeof(u32), dev_name(p->dev))) {
			observer->map_reason = "map";
			observer->reg = ioremap(S31_D74_MPDU_ADDR, sizeof(u32));
			if (!observer->reg)
				release_mem_region(S31_D74_MPDU_ADDR, sizeof(u32));
		}
	}

	if (p->worker_mac_on_rx_d78 && window) {
		struct s31_d78_sample *brx = &window->mpdu.brx;

		brx->map_reason = "claim";
		if (request_mem_region(S31_D78_BRX_ADDR, sizeof(u32), dev_name(p->dev))) {
			brx->map_reason = "map";
			brx->reg = ioremap(S31_D78_BRX_ADDR, sizeof(u32));
			if (!brx->reg)
				release_mem_region(S31_D78_BRX_ADDR, sizeof(u32));
		}
	}

	for (phase = 0; phase < ARRAY_SIZE(s31_mac_clock_words); phase++) {
		int check;

		if (phase) {
			if (p->mac_clock_attempted != phase - 1 ||
			    p->mac_clock_verified != phase - 1 ||
			    !s31_worker_mac_clock_guard(rc))
				goto report;

			p->mac_clock_attempted = phase;
			writel(s31_mac_clock_words[phase], p->sys + S31_MODEM_CLK_CONF1);
		}
		sampled = phase + 1;
		check = s31_worker_mac_clock_sample(rc, regs, &samples[phase], expected);
		if (check == -EAGAIN) {
			cac_changed = true;
			/* Only the measured transition qualifies the terminal trial. */
			cac_observed = samples[phase].words[S31_MAC_CLOCK_CAC][0] == 0;
			if (cac_observed)
				expected[S31_MAC_CLOCK_CAC] = 0;
		} else if (check) {
			goto report;
		}
		p->mac_clock_verified = phase;
		if (phase == 2 && cac_observed && p->worker_mac_rx_survey) {
			survey_started = true;
			survey_ok = s31_worker_mac_rx_survey(rc, regs, survey);
		}
		if (phase == 2 && p->worker_mac_on_base) {
			if (!cac_observed || !survey_ok)
				goto report;
			for (i = 0; i < S31_MAC_RX_SURVEY_WORDS; i++)
				if (survey[i][0] != s31_mac_on_survey_expected[i])
					goto report;
			base_restored = s31_worker_mac_on_base(rc, regs, base_samples,
							       expected, cpu, dma, &encoding);
			if (!base_restored)
				goto report;
			if (p->worker_mac_on_rx_analog &&
			    s31_worker_mac_on_rx_trial(rc, &joint))
				goto report;
			state_observed = !!reload;
			if (reload) {
				ktime_t combined = rc->deadline;

				rc->joint = &joint;
				rc->deadline = min(combined,
						   ktime_add_us(ktime_get(),
								S31_MAC_ON_RX_RELOAD_MS * 1000));
				ret = s31_worker_mac_reload_trial(rc, reload, expected, cpu,
								  dma, encoding, &reload_stage);
				rc->deadline = combined;
				if (!ret && p->worker_mac_on_rx_enable) {
					unsigned int enable_ms = S31_MAC_ON_RX_ENABLE_MS;
					ktime_t end;

					if (p->worker_mac_on_tx_isolation)
						enable_ms += S31_MAC_ON_TX_ISOLATION_MS;
					end = ktime_add_us(ktime_get(), enable_ms * 1000);

					rc->deadline = min(combined, end);
					ret = s31_worker_mac_rx_enable_trial(rc, reload, expected,
									     cpu, dma, encoding);
					rc->deadline = combined;
				}
				rc->joint = NULL;
				goto report;
			}
		}
	}
	/* MAC and DAC clocks remain off; claims and DMA stay pinned until reset. */
	ret = cac_observed && (!p->worker_mac_rx_survey || survey_ok) ? 0 : -EIO;

report:
	if (p->worker_mac_on_rx_format)
		dev_info(p->dev,
			 "S31_MAC_RX_FORMAT outcome=%s attempted=%u verified=%u expected=%08x\n",
			 reload && reload->format_verified ? "prepared" : "failed",
			 reload && reload->format_attempted,
			 reload && reload->format_verified,
			 reload ? reload->format[0] : U32_MAX);
	if (p->worker_mac_on_rx_reload)
		dev_info(p->dev,
			 "S31_MAC_RX_RELOAD outcome=%s stage=%s attempted=%u verified=%u polls=%u rx=disabled armed=0 pinned=%u\n",
			 reload && reload->complete ? "observed" : "failed", reload_stage,
			 reload ? reload->attempted : 0, reload ? reload->verified : 0,
			 reload ? reload->polls : 0, !!p->mac_clock_attempted);
	if (p->worker_mac_on_rx_enable)
		dev_info(p->dev,
			 "S31_MAC_RX_ENABLE outcome=%s stage=%s attempted=%u verified=%u checkpoints=%u disabled_verified=%u pinned=%u\n",
			 ret ? "failed" : "observed",
			 reload && reload->enable_stage ? reload->enable_stage : "d62.1",
			 reload ? reload->enable_attempted : 0,
			 reload ? reload->enable_verified : 0,
			 reload ? reload->enable_checkpoints : 0,
			 reload && reload->enable_verified == 2, !!p->mac_clock_attempted);
	if (p->worker_mac_on_tx_isolation)
		dev_info(p->dev,
			 "S31_MAC_TX_ISOLATION outcome=%s stage=%s checkpoints=%u pairs=%u pinned=%u\n",
			 ret ? "failed" : "observed",
			 !ret ? "complete" :
			 reload && reload->tx_stage ? reload->tx_stage : tx_stage,
			 reload ? reload->tx_checkpoints : 0, reload ? reload->tx_pairs : 0,
			 !!p->mac_clock_attempted);
	if (p->worker_mac_on_rx_window) {
		if (!ret && window) {
			rc->joint = &joint;
			window_ret = s31_worker_mac_rx_window_trial(rc, reload, window,
								    expected, cpu, dma, encoding);
			rc->joint = NULL;
		} else {
			dev_info(p->dev,
				 "S31_MAC_RX_WINDOW outcome=skipped stage=prerequisite pinned=%u\n",
				 !!p->mac_clock_attempted);
			if (window && p->worker_mac_on_rx_d78)
				s31_d78_report(rc, &window->mpdu);
		}
	}
	if (window && window->mpdu.reg) {
		iounmap(window->mpdu.reg);
		if (!p->mac_clock_attempted)
			release_mem_region(S31_D74_MPDU_ADDR, sizeof(u32));
	}
	if (window && window->mpdu.brx.reg) {
		iounmap(window->mpdu.brx.reg);
		if (!p->mac_clock_attempted)
			release_mem_region(S31_D78_BRX_ADDR, sizeof(u32));
	}
	kfree(window);

	if (p->worker_mac_on_rx_state)
		dev_info(p->dev,
			 "S31_MAC_RX_STATE outcome=%s checkpoints=%u pairs=%u armed=0\n",
			 (!ret || state_observed) ? "observed" : "failed",
			 joint.state_checkpoints, joint.state_pairs);
	if (p->worker_mac_on_base) {
		for (i = 0; i < p->mac_on_base_attempted; i++)
			dev_info(p->dev, "S31_MAC_ON_BASE_STORE attempt=%u addr=20104084 value=%08x\n",
				 i + 1, i ? s31_mac_clock_rx_expected[1] : (u32)dma);
		for (i = 0; i < S31_MAC_ON_STAGES; i++) {
			unsigned int j;

			dev_info(p->dev, "S31_MAC_ON_BASE_CLOCK stage=%u pair=%08x/%08x\n",
				 i, base_samples[i].clock[0], base_samples[i].clock[1]);
			for (j = 0; j < base_samples[i].sampled; j++)
				dev_info(p->dev,
					 "S31_MAC_ON_BASE_WORD stage=%u addr=%08x pair=%08x/%08x\n",
					 i, addresses[j], base_samples[i].pairs[j][0],
					 base_samples[i].pairs[j][1]);
			dev_info(p->dev, "S31_MAC_ON_BASE_DESC stage=%u checked=%u match=%u\n",
				 i, base_samples[i].descriptors_checked,
				 base_samples[i].descriptors_match);
		}
		dev_info(p->dev,
			 "S31_MAC_ON_BASE outcome=%s attempted=%u verified=%u encoding=%s raw=%08x armed=0\n",
			 (ret && !state_observed) ? "failed" : "restored",
			 p->mac_on_base_attempted, p->mac_on_base_verified,
			 encoding == U32_MAX ? "unverified" :
			 encoding == dma ? "exact" : "d51-observed", encoding);
	}
	if (p->worker_mac_rx_survey) {
		for (i = 0; survey_started && i < S31_MAC_RX_SURVEY_WORDS; i++)
			dev_info(p->dev,
				 "S31_MAC_RX_SURVEY_WORD addr=%08x pair=%08x/%08x stable=%u\n",
				 s31_mac_rx_survey_addresses[i], survey[i][0], survey[i][1],
				 survey[i][0] != U32_MAX && survey[i][0] == survey[i][1]);
		dev_info(p->dev, "S31_MAC_RX_SURVEY outcome=%s\n",
			 !survey_started ? "skipped" : survey_ok ? "stable" : "failed");
	}
	for (i = 0; i < sampled; i++) {
		unsigned int j;

		if (i)
			dev_info(p->dev,
				 "S31_MAC_CLOCK_STORE phase=%u from=%08x to=%08x readback=%08x/%08x\n",
				 i, s31_mac_clock_words[i - 1], s31_mac_clock_words[i],
				 samples[i].clock[0], samples[i].clock[1]);
		for (j = 0; j < S31_MAC_CLOCK_WORDS; j++)
			dev_info(p->dev, "S31_MAC_CLOCK_WORD phase=%u addr=%08x pair=%08x/%08x\n",
				 i, addresses[j], samples[i].words[j][0], samples[i].words[j][1]);
	}
	if (window_ret)
		ret = window_ret;
	dev_info(p->dev,
		 "S31_MAC_CLOCK_RESET_REQUIRED generation=%llu outcome=%s attempted=%u verified=%u restored=%u cac_changed=%u\n",
		 p->runtime->session.lease.live.generation, ret ? "failed" : "observed",
		 p->mac_clock_attempted, p->mac_clock_verified, 0, cac_changed);
	/* Never restore the DAC clock in this terminal profile. */
	/* Keep claims through reset on an uncertain store or endpoint. */
	if (reload) {
		while (reload->tx_claimed) {
			i = --reload->tx_claimed;
			if (reload->tx_regs[i])
				iounmap(reload->tx_regs[i]);
			if (!p->mac_clock_attempted)
				release_mem_region(s31_mac_tx_isolation_addresses[i], sizeof(u32));
		}
		while (reload->claimed) {
			i = --reload->claimed;
			if (reload->regs[i])
				iounmap(reload->regs[i]);
			if (!p->mac_clock_attempted)
				release_mem_region(s31_mac_reload_format_addresses[i], sizeof(u32));
		}
		kfree(reload);
	}
	while (state_claimed) {
		i = --state_claimed;
		if (state_regs[i])
			iounmap(state_regs[i]);
		if (!p->mac_clock_attempted)
			release_mem_region(s31_mac_rx_state_addresses[i], sizeof(u32));
	}
	while (claimed) {
		i = S31_MAC_CLOCK_RX_WORDS + --claimed;
		if (regs[i])
			iounmap(regs[i]);
		if (!p->mac_clock_attempted)
			release_mem_region(addresses[i], sizeof(u32));
	}
	kfree(base_samples);
	return ret;
}

static int s31_worker_mac_rx_trial(struct s31_rc_trial *rc, u64 reserve,
				   dma_addr_t dma, const u8 *cpu, bool *pin)
{
	static const struct {
		resource_size_t base, size;
	} windows[] = {
		{ 0x20104080, 16 }, /* Control, base, next, last */
		{ 0x20104c68, 12 }, /* Address window */
		{ 0x20104c48, 4 },  /* Event status */
	};
	static const u32 baseline[] = {
		0x8005b000, 0x00800000, 0, 0, 0x0007ffff, 0, S31_MAC_RX_WINDOW_HI, 0,
	};
	static const struct {
		const char *forward, *inverse;
		u32 mask, value;
	} fields[] = {
		{ "window-c68", "restore-c68", GENMASK(19, 0), 0x000fffff },
		{ "window-c6c", "restore-c6c", GENMASK(19, 0), 4 },
		{ "window-c70", "restore-c70", GENMASK(31, 20), S31_MAC_RX_WINDOW_HI },
	};
	struct s31_prepared_bench *p = rc->p;
	u64 clock_ms = s31_worker_mac_clock_ms(p);
	void __iomem *map[ARRAY_SIZE(windows)];
	const char *stage = "claim";
	const char *encoding = "unverified";
	u32 before[ARRAY_SIZE(baseline)][2], forward[2], inverse[2], ctrl[2];
	u32 window[2], forward_window[2];
	bool exact;
	unsigned int claimed = 0, i, offset, word = 0;
	int ret = -EIO;

	memset(before, 0xff, sizeof(before));
	memset(forward, 0xff, sizeof(forward));
	memset(inverse, 0xff, sizeof(inverse));
	memset(ctrl, 0xff, sizeof(ctrl));
	memset(window, 0xff, sizeof(window));
	memset(forward_window, 0xff, sizeof(forward_window));

	rc->reserve = reserve + s31_worker_mac_rx_ms(p) - S31_MAC_RX_MS;
	rc->deadline = ktime_add_us(ktime_get(), S31_MAC_RX_MS * 1000);
	if (!s31_worker_bias_time_check(p, rc->reserve + S31_MAC_RX_MS, false)) {
		stage = "entry";
		goto report;
	}

	for (i = 0; i < ARRAY_SIZE(windows); i++) {
		if (!request_mem_region(windows[i].base, windows[i].size,
					dev_name(p->dev)))
			goto report;
		claimed++;
		map[i] = ioremap(windows[i].base, windows[i].size);
		if (!map[i])
			goto report;
	}

	stage = "snapshot";
	for (i = 0; i < ARRAY_SIZE(windows); i++)
		for (offset = 0; offset < windows[i].size; offset += sizeof(u32))
			if (!s31_worker_mac_rx_pair(rc, map[i] + offset, before[word++]))
				goto report;

	stage = "baseline";
	for (i = 0; i < ARRAY_SIZE(baseline); i++)
		if (before[i][0] != baseline[i])
			goto report;
	if (!s31_worker_mac_rx_pair(rc, map[0], ctrl) ||
	    ctrl[0] != baseline[0] || !s31_worker_mac_rx_guard(rc))
		goto report;

	/* SDK hal_mac_rx_disable clears only the RX enable bit. */
	stage = "disable";
	writel(ctrl[0] & ~S31_MAC_RX_ENABLE, map[0]);
	if (!s31_worker_mac_rx_disabled(rc, map[0], ctrl))
		goto report;

	for (i = 0; i < ARRAY_SIZE(fields); i++) {
		void __iomem *reg = map[1] + i * sizeof(u32);
		u32 old = before[4 + i][0];
		u32 value = (old & ~fields[i].mask) | fields[i].value;

		stage = fields[i].forward;
		memset(window, 0xff, sizeof(window));
		if (!s31_worker_mac_rx_disabled(rc, map[0], ctrl) ||
		    !s31_worker_mac_rx_guard(rc))
			goto report;
		if (value != old)
			writel(value, reg);
		if (!s31_worker_mac_rx_pair(rc, reg, window) || window[0] != value)
			goto report;
	}

	stage = "base-entry";
	if (!s31_worker_mac_rx_pair(rc, map[0] + S31_MAC_RX_BASE, inverse) ||
	    inverse[0] != baseline[1] ||
	    !s31_worker_mac_rx_disabled(rc, map[0], ctrl) ||
	    !s31_worker_mac_rx_guard(rc))
		goto report;

	/* A store may land even if none of its readbacks can be trusted. */
	stage = "forward-readback";
	memset(inverse, 0xff, sizeof(inverse));
	*pin = true;
	writel(dma, map[0] + S31_MAC_RX_BASE);
	if (!s31_worker_mac_rx_pair(rc, map[0] + S31_MAC_RX_BASE, forward))
		goto report;
	exact = forward[0] == dma;
	/* Admit only the D51 observation on the non-exact path. */
	if (!exact && (dma != S31_MAC_RX_D51_DMA ||
		       forward[0] != S31_MAC_RX_D51_BASE))
		goto report;

	stage = "forward-window";
	if (!s31_worker_mac_rx_pair(rc, map[1] + 2 * sizeof(u32), forward_window) ||
	    forward_window[0] != S31_MAC_RX_WINDOW_HI ||
	    (dma & GENMASK(31, 20)) != forward_window[0])
		goto report;
	if (!exact && (forward_window[0] | forward[0]) != dma)
		goto report;

	stage = "inverse";
	if (!s31_worker_mac_rx_disabled(rc, map[0], ctrl) ||
	    !s31_worker_mac_rx_guard(rc))
		goto report;
	encoding = exact ? "exact" : "d51-observed";
	writel(baseline[1], map[0] + S31_MAC_RX_BASE);

	stage = "restore";
	if (!s31_worker_mac_rx_pair(rc, map[0] + S31_MAC_RX_BASE, inverse) ||
	    inverse[0] != baseline[1] ||
	    !s31_worker_mac_rx_disabled(rc, map[0], ctrl))
		goto report;
	for (i = ARRAY_SIZE(fields); i-- > 0;) {
		void __iomem *reg = map[1] + i * sizeof(u32);
		u32 old = before[4 + i][0];

		stage = fields[i].inverse;
		memset(window, 0xff, sizeof(window));
		if (!s31_worker_mac_rx_disabled(rc, map[0], ctrl) ||
		    !s31_worker_mac_rx_guard(rc))
			goto report;
		if ((old & fields[i].mask) != fields[i].value)
			writel(old, reg);
		if (!s31_worker_mac_rx_pair(rc, reg, window) || window[0] != old)
			goto report;
	}

	stage = "final";
	if (!s31_worker_mac_rx_disabled(rc, map[0], ctrl) ||
	    !s31_worker_mac_rx_guard(rc))
		goto report;

	*pin = false;
	stage = "restored";
	ret = 0;

report:
	dev_info(p->dev,
		 "S31_MAC_RX_PREP stage=%s sampled=%u ctrl=%08x/%08x base=%08x/%08x next=%08x/%08x last=%08x/%08x window=%08x/%08x,%08x/%08x,%08x/%08x event=%08x/%08x\n",
		 stage, word, before[0][0], before[0][1], before[1][0], before[1][1],
		 before[2][0], before[2][1], before[3][0], before[3][1],
		 before[4][0], before[4][1], before[5][0], before[5][1],
		 before[6][0], before[6][1], before[7][0], before[7][1]);
	dev_info(p->dev,
		 "S31_MAC_RX_BASE stage=%s forward=%08x/%08x inverse=%08x/%08x ctrl=%08x/%08x pinned=%u armed=0 encoding=%s forward_c70=%08x/%08x\n",
		 stage, forward[0], forward[1], inverse[0], inverse[1], ctrl[0], ctrl[1], *pin,
		 encoding, forward_window[0], forward_window[1]);
	dev_info(p->dev, "S31_MAC_RX_WINDOW stage=%s readback=%08x/%08x\n",
		 stage, window[0], window[1]);
	if (!ret && p->worker_mac_policy)
		ret = s31_worker_mac_snapshot(rc, rc->reserve - S31_MAC_POLICY_MS,
					      map[0], S31_MAC_SNAPSHOT_POLICY);
	if (!ret && p->worker_mac_tx)
		ret = s31_worker_mac_snapshot(rc, rc->reserve - S31_MAC_TX_MS,
					      map[0], S31_MAC_SNAPSHOT_TX);
	if (!ret && p->worker_mac_response)
		ret = s31_worker_mac_snapshot(rc, reserve + clock_ms, map[0],
					      S31_MAC_SNAPSHOT_RESPONSE);
	if (!ret && p->worker_mac_clock) {
		ret = s31_worker_mac_clock_trial(rc, reserve, map[0], map[1], map[2],
						 *pin, cpu, dma);
		if (p->mac_clock_attempted)
			*pin = true;
	}
	while (claimed--) {
		if (map[claimed])
			iounmap(map[claimed]);
		if (!p->mac_clock_attempted)
			release_mem_region(windows[claimed].base, windows[claimed].size);
	}
	return ret;
}

static int s31_worker_rx_dma_trial(struct s31_rc_trial *rc, u64 reserve)
{
	struct platform_device *pdev = READ_ONCE(s31_owner_bound);
	struct device *owner = rc->p->dev;
	struct device *dev;
	bool pin = false;
	dma_addr_t dma;
	void *cpu;
	int ret;

	/* Detach waits for the worker mutex before releasing the binding. */
	lockdep_assert_held(&s31_icg_bench_lock);
	if (!pdev)
		return -ENODEV;
	dev = &pdev->dev;
	if (dev_is_dma_coherent(dev) || get_dma_ops(dev) || device_iommu_mapped(dev)) {
		dev_err(dev, "RX DMA trial requires direct allocation from the global pool\n");
		return -EOPNOTSUPP;
	}

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret) {
		dev_err(dev, "RX DMA mask unavailable: %d\n", ret);
		return ret;
	}

	cpu = dma_alloc_coherent(dev, S31_RX_DMA_BYTES, &dma, GFP_KERNEL);
	if (!cpu)
		return -ENOMEM;

	/* MAC expects identity-mapped SRAM addresses, as on this board. */
	if (!s31_rx_dma_range(dma, S31_RX_DMA_BYTES) ||
	    dma_to_phys(dev, dma) != dma ||
	    dma_to_phys(dev, dma + S31_RX_DMA_BYTES - 1) != dma + S31_RX_DMA_BYTES - 1 ||
	    !s31_rx_dma_build_capacity(cpu, dma, dma + S31_RX_DMA_DESC_BYTES,
				       rc->p->rx_dma_capacity)) {
		dev_err(dev, "RX DMA allocation outside identity-mapped pool: %pad\n", &dma);
		ret = -ERANGE;
		goto free;
	}

	dev_info(owner, "S31_RX_DMA_PREP base=%pad descriptors=%u buffer_bytes=%u tail=NULL armed=0\n",
		 &dma, S31_RX_DMA_COUNT, S31_RX_DMA_BUF_SIZE);
	if (!rc->p->worker_mac_rx)
		dev_info(owner, "S31_RX_MAC_SNAPSHOT deferred: MAC/BB-disabled guard does not qualify MAC MMIO access\n");
	ret = s31_worker_rx_observe(rc, reserve + s31_worker_mac_rx_ms(rc->p));
	if (!ret && rc->p->worker_mac_rx)
		ret = s31_worker_mac_rx_trial(rc, reserve, dma, cpu, &pin);
free:
	/* Keep the global pool allocation out of circulation until reboot. */
	if (pin)
		dev_err(owner, "RX MAC base uncertain: DMA allocation %pad pinned until reboot\n",
			&dma);
	else
		dma_free_coherent(dev, S31_RX_DMA_BYTES, cpu, dma);
	return ret;
}

static int s31_worker_rx_bootstrap(struct s31_rc_trial *rc, u64 reserve)
{
	/* Experimental vendor ELF .data default phy_param[2] = 0xbf. */
	static const u32 gain[] = { 0x40200000, 0xe2010080, 0x000000fe };
	enum { AGC, BB_A4, BB, FE };
	static const struct {
		unsigned int bank;
		u32 offset, mask, value;
	} steps[] = {
		{ AGC, 0x13c, GENMASK(24, 18), 78 << 18 },
		{ AGC, 0x094, GENMASK(8, 2), 78 << 2 },
		{ AGC, S31_RX_AGC_CTRL, GENMASK(14, 8), 79 << 8 },
		{ AGC, 0x05c, GENMASK(18, 0), 3000 },
		{ FE, 0, GENMASK(19, 4), (159 << 12) | (79 << 4) },
		{ AGC, S31_RX_AGC_CTRL, GENMASK(31, 24), 0x32000000 },
		{ AGC, 0x128, GENMASK(31, 24), 0xd2000000 },
		{ AGC, 0x064, U32_MAX, 0x81825 },
		{ AGC, 0x114, U32_MAX, 0x81825 },
		{ BB, 0x70 - 4, U32_MAX, 0x8c7 },
		{ BB_A4, 0, U32_MAX, 0x1721f },
		{ BB, 0, BIT(26), 0 },
		{ BB, 0x10 - 4, U32_MAX, 0x852a1 },
		{ BB, 0x18 - 4, U32_MAX, 0x600030 },
		{ BB, 0x1c - 4, U32_MAX, 0x010000a0 },
		{ BB, 0x20 - 4, U32_MAX, 0x180 },
		{ BB, 0x28 - 4, U32_MAX, 0xc0403020 },
		{ BB, 0x2c - 4, U32_MAX, 0x01000080 },
		{ BB, 0x78 - 4, 0x00700000, 0x00700000 },
		{ AGC, 0x044, U32_MAX, 0xfe3fe1fe },
		{ AGC, 0x048, U32_MAX, 0xff7da4f3 },
		{ AGC, 0x104, U32_MAX, 0x06acc7c8 },
		{ AGC, 0x124, U32_MAX, 0xb2208553 },
	};
	struct s31_prepared_bench *p = rc->p;
	void __iomem *banks[] = { p->b->rx_agc, p->b->rx_bb_a4, p->b->rx_bb, p->b->rx_fe };
	void __iomem *ctrl = p->b->fe + S31_RX_GAIN_CTRL;
	const char *stage = "entry";
	unsigned int strobes = 0, ports = 0, steps_done = 0, i;
	u32 word, observed;
	int ret = -EIO;

	rc->reserve = reserve + s31_worker_rx_active_ms(p) + s31_worker_mac_rx_ms(p);
	rc->deadline = ktime_add_us(ktime_get(), S31_RX_BOOTSTRAP_MS * 1000);
	if (!banks[AGC] || !banks[BB_A4] || !banks[BB] || !banks[FE] ||
	    rc->expected[S31_ANA_OBS_CFG] != S31_TSENS_DAC_SELECTOR ||
	    rc->expected[S31_ANA_OBS_ROUTE] != S31_TSENS_DAC_ROUTE ||
	    !s31_worker_bias_time_check(p, rc->reserve + S31_RX_BOOTSTRAP_MS, false) ||
	    !s31_worker_rc_check(rc) ||
	    (readl(banks[AGC] + S31_RX_AGC_CTRL) & S31_RX_AGC_PULSE))
		goto report;

	while (strobes < S31_RX_GAIN_ENTRIES) {
		stage = "gain-data";
		for (i = 0; i < ARRAY_SIZE(gain); i++) {
			if (s31_worker_rx_store(rc, p->b->fe + S31_RX_GAIN_DATA + i * sizeof(u32),
						U32_MAX, gain[i]))
				goto report;
			ports++;
		}
		stage = "gain-strobe";
		if (!s31_worker_rc_check(rc))
			goto report;
		word = readl(ctrl);
		if (word == U32_MAX)
			goto report;
		word &= S31_RX_GAIN_KEEP;
		writel(word | S31_RX_GAIN_STROBE | (strobes << 11), ctrl);
		strobes++;
		/* Flush the port write and check only the preserved upper field. */
		observed = readl(ctrl);
		if (observed == U32_MAX || (observed & S31_RX_GAIN_KEEP) != word)
			goto report;
	}

	/* Defer the AGC activation pulse and the modem-syscon clock change. */
	stage = "registers";
	for (i = 0; i < ARRAY_SIZE(steps); i++) {
		if (s31_worker_rx_store(rc, banks[steps[i].bank] + steps[i].offset,
					steps[i].mask, steps[i].value))
			goto report;
		steps_done++;
	}

	stage = "final";
	if (s31_worker_rc_check(rc) &&
	    !(readl(banks[AGC] + S31_RX_AGC_CTRL) & S31_RX_AGC_PULSE))
		ret = 0;
report:
	dev_info(p->dev,
		 "S31_RX_BOOTSTRAP_RESET_REQUIRED generation=%llu outcome=%s stage=%s static_param2=bf port_readbacks=%u strobes_issued=%u register_readbacks=%u\n",
		 p->runtime->session.lease.live.generation, ret ? "failed" : "prepared",
		 stage, ports, strobes, steps_done);
	if (!ret && p->worker_rx_active) {
		if (p->worker_rx_dma)
			return s31_worker_rx_dma_trial(rc, reserve);
		return s31_worker_rx_observe(rc, reserve);
	}
	return ret;
}

static int s31_worker_sar2_xtal(struct s31_rc_trial *rc, u64 reserve)
{
	static const u8 xtal_regs[] = { 9, 7, 10 };
	const u32 sar2_code = (S31_SAR2_CODE_REG << 8) | S31_SAR2_SLAVE;
	const u32 sar2_init = (S31_SAR2_INIT_REG << 8) | S31_SAR2_SLAVE;
	struct s31_prepared_bench *p = rc->p;
	const char *stage = "entry";
	u8 old = 0, code = 0, init = 0, xtal[ARRAY_SIZE(xtal_regs)] = {};
	unsigned int i, xtal_reads = 0;
	bool program = false;
	int ret = -EIO;

	rc->reserve = reserve + s31_worker_sar2_xtal_ms(p) - S31_SAR2_XTAL_MS;
	rc->deadline = ktime_add_us(ktime_get(), S31_SAR2_XTAL_MS * 1000);
	rc->commands = 0;
	if (!s31_worker_bias_time_check(p, rc->reserve + S31_SAR2_XTAL_MS, false) ||
	    !s31_worker_rc_check(rc))
		goto report;

	/* PERIF/SAR2 shares the live TSENS selector and master 0 route. */
	stage = "sar2-read";
	if (s31_worker_sar2_xtal_command(rc, sar2_code, 0, &old))
		goto report;
	code = old;
	program = !(old & S31_SAR2_CODE_MASK);
	if (program) {
		stage = "sar2-code";
		if (s31_worker_sar2_store(rc, sar2_code, old | S31_SAR2_CODE, &code))
			goto report;
		stage = "sar2-init";
		if (s31_worker_sar2_store(rc, sar2_init, S31_SAR2_INIT, &init))
			goto report;
	}

	/* The RC gate slave is on master 1 with route bit 10 already clear. */
	stage = "xtal-select";
	if (s31_worker_rc_conf(rc, S31_ANA_OBS_CFG, S31_ANA_CONF1,
			       S31_RC_TSENS_SELECT, S31_RC_TSENS_SELECT) ||
	    s31_worker_rc_conf(rc, S31_ANA_OBS_CFG, S31_ANA_CONF1, S31_RC_GATE_SELECT, 0))
		goto report;

	stage = "xtal-read";
	for (i = 0; i < ARRAY_SIZE(xtal_regs); i++) {
		if (s31_worker_sar2_xtal_command(rc, (xtal_regs[i] << 8) | S31_RC_GATE_SLAVE,
						 1, &xtal[i]))
			break;
		xtal_reads++;
	}

	/* The guarded restore refuses stores if the command lost live ownership. */
	if (s31_worker_xtal_restore(rc)) {
		stage = "xtal-restore";
		goto report;
	}
	if (xtal_reads == ARRAY_SIZE(xtal_regs)) {
		stage = "final";
		ret = 0;
	}
report:
	dev_info(p->dev,
		 "S31_SAR2_XTAL_PREP_RESET_REQUIRED generation=%llu outcome=%s stage=%s program=%u sar2_reg4=%02x/%02x sar2_reg3=%02x xtal_reads=%u xtal_reg9=%02x xtal_reg7=%02x xtal_reg10=%02x commands=%u selector=%08x route=%08x\n",
		 p->runtime->session.lease.live.generation, ret ? "failed" : "prepared",
		 stage, program, old, code, init, xtal_reads, xtal[0], xtal[1], xtal[2],
		 rc->commands, rc->expected[S31_ANA_OBS_CFG], rc->expected[S31_ANA_OBS_ROUTE]);
	if (!ret && p->worker_rx_bootstrap)
		return s31_worker_rx_bootstrap(rc, reserve);
	return ret;
}

static int s31_worker_post_cap(struct s31_rc_trial *rc, u64 reserve)
{
	static const struct {
		u32 offset, mask, verify;
	} fe_steps[] = {
		{ S31_FE_UPDATE_LATCH, BIT(25), BIT(25) },
		{ S31_FE_UPDATE_LATCH, BIT(26), S31_FE_UPDATE_LATCH_MASK },
		{ 0, GENMASK(23, 16), GENMASK(23, 16) },
		{ 0, GENMASK(15, 8), S31_FE_UPDATE_DAC_MASK },
	};
	struct s31_prepared_bench *p = rc->p;
	u32 words[S31_CMD_RAM_WORDS];
	u32 ram_expected = 0, ram_observed = 0, latch = 0, dac = 0, adc = 0;
	unsigned int written = 0, checked = 0, fe_stores = 0, i;
	const char *stage = "entry";
	int ret = -EIO;

	rc->reserve = reserve + s31_worker_sar2_xtal_ms(p);
	rc->deadline = ktime_add_us(ktime_get(), S31_POST_CAP_MS * 1000);
	if (!p->worker_rfpll_cap || !p->b->cmd_ram || !p->b->fe_update ||
	    rc->expected[S31_ANA_OBS_CFG] != S31_TSENS_DAC_SELECTOR ||
	    rc->expected[S31_ANA_OBS_ROUTE] != S31_TSENS_DAC_ROUTE ||
	    !s31_worker_bias_time_check(p, rc->reserve + S31_POST_CAP_MS, false))
		goto report;

	/*
	 * The full RC check holds the terminal owner and PAU reset, checks
	 * both analog masters and PBUS, and requires frequency disable and
	 * TX/RX off. These words go only to command RAM, never to a master.
	 */
	s31_worker_cmd_words(rc, words);
	stage = "ram-store";
	for (i = 0; i < ARRAY_SIZE(words); i++) {
		if (!s31_worker_rc_check(rc))
			goto report;
		writel(words[i], p->b->cmd_ram + i * sizeof(u32));
		written++;
	}

	stage = "ram-readback";
	for (i = 0; i < ARRAY_SIZE(words); i++) {
		if (!s31_worker_rc_check(rc))
			goto report;
		ram_expected = words[i];
		ram_observed = readl(p->b->cmd_ram + i * sizeof(u32));
		if (ram_observed != ram_expected)
			goto report;
		checked++;
	}

	for (i = 0; i < ARRAY_SIZE(fe_steps); i++) {
		void __iomem *addr = p->b->fe_update + fe_steps[i].offset;
		u32 word;

		if (i == 2) {
			stage = "fe-adc";
			if (!s31_worker_rc_check(rc))
				goto report;
			adc = readl(p->b->fe + S31_FE_ADC_DIGITAL);
			if ((adc & S31_FE_UPDATE_ADC_MASK) != S31_FE_UPDATE_ADC_MASK)
				goto report;
		}

		stage = i < 2 ? "fe-latch" : "fe-dac";
		if (!s31_worker_rc_check(rc))
			goto report;
		word = readl(addr);
		if (word == U32_MAX)
			goto report;
		writel(word | fe_steps[i].mask, addr);
		fe_stores++;
		word = readl(addr);
		if (i < 2)
			latch = word;
		else
			dac = word;
		if (word == U32_MAX || (word & fe_steps[i].verify) != fe_steps[i].verify)
			goto report;
	}

	stage = "final";
	if (s31_worker_rc_check(rc))
		ret = 0;
report:
	dev_info(p->dev,
		 "S31_POST_CAP_PREP_RESET_REQUIRED generation=%llu outcome=%s stage=%s ram_written=%u ram_verified=%u ram_expected=%08x ram_observed=%08x fe_stores=%u latch=%08x/%08x adc=%08x/%08x dac=%08x/%08x\n",
		 p->runtime->session.lease.live.generation, ret ? "failed" : "prepared",
		 stage, written, checked, ram_expected, ram_observed, fe_stores, latch,
		 (u32)S31_FE_UPDATE_LATCH_MASK, adc, (u32)S31_FE_UPDATE_ADC_MASK, dac,
		 (u32)S31_FE_UPDATE_DAC_MASK);
	if (!ret && p->worker_sar2_xtal)
		return s31_worker_sar2_xtal(rc, reserve);
	return ret;
}

static int s31_worker_rfpll_frequency(struct s31_rc_trial *rc, u64 reserve)
{
	struct s31_prepared_bench *p = rc->p;
	const u32 word = p->worker_rfpll_ch7 ? S31_FREQ_CH7_WORD : S31_FREQ_WORD;
	const u8 sdm_bytes[] = { word >> 19, (word >> 11) & 0xff,
				 (word >> 3) & 0xff, word & 7 };
	const unsigned int channel = p->worker_rfpll_ch7 ? S31_FREQ_CH7_CHANNEL : S31_FREQ_CHANNEL;
	const unsigned int mhz = p->worker_rfpll_ch7 ? S31_FREQ_CH7_MHZ : S31_FREQ_MHZ;
	u32 *expected = rc->expected;
	ktime_t start = ktime_get();
	ktime_t deadline = ktime_add_us(start, S31_RFPLL_FREQ_MS * 1000);
	u8 status[S31_RFPLL_STATUS_POLLS] = {};
	u8 sdm[ARRAY_SIZE(sdm_bytes)] = {};
	u8 baseline = 0, cap5 = 0, cap7 = 0, cap12 = 0;
	u32 cap_code = 0;
	unsigned int i, polls = 0, sdm_reads = 0, cap_reads = 0;
	bool entered = false, programmed = false, done = false, edge = false, saw_low;
	const char *stage = "chgp-endpoint";
	const char *outcome = "refused";
	int ret = -EIO;

	rc->commands = 0;
	rc->reserve = reserve + s31_worker_post_cap_ms(p);
	rc->deadline = ktime_add_us(deadline, -S31_FREQ_RESTORE_US);
	p->freq_ana_verified = S31_FREQ_ANA_HIGH;
	p->freq_ana_phase = stage;
	p->freq_ana_boundary = "entry";
	if (!p->worker_rfpll_freq || !p->worker_rfpll ||
	    (p->worker_rfpll_ch7 && !p->worker_mac_on_rx_analog) ||
	    (p->xtal & S31_LP_XTAL_MHZ) != 40 ||
	    !s31_worker_bias_time_check(p, rc->reserve + S31_RFPLL_FREQ_MS, false) ||
	    expected[S31_ANA_OBS_CFG] != S31_TSENS_DAC_SELECTOR ||
	    expected[S31_ANA_OBS_ROUTE] != S31_TSENS_DAC_ROUTE ||
	    (expected[S31_ANA_OBS_CTRL1] & ~S31_ANA_RESULT_DATA) !=
		((S31_RFPLL_CONTROL_REG << 8) | S31_RFPLL_SLAVE) ||
	    !s31_worker_rc_check(rc))
		goto report;

	entered = true;
	stage = "rfpll-setup";
	p->freq_ana_phase = stage;
	if (s31_worker_freq_select(rc, S31_RFPLL_SELECT) ||
	    s31_worker_freq_update(rc, S31_RFPLL_SLAVE, 11, BIT(6), 0) ||
	    s31_worker_freq_update(rc, S31_RFPLL_SLAVE, 2, BIT(7), BIT(7)) ||
	    s31_worker_freq_update(rc, S31_RFPLL_SLAVE, 2, GENMASK(5, 0), 63))
		goto report;

	stage = "sdm-program";
	p->freq_ana_phase = stage;
	if (s31_worker_freq_select(rc, S31_SDM_SELECT) ||
	    s31_worker_freq_update(rc, S31_SDM_SLAVE, 0, BIT(3), 0))
		goto report;
	for (i = 0; i < ARRAY_SIZE(sdm_bytes); i++)
		if (s31_worker_freq_update(rc, S31_SDM_SLAVE, 3 + i,
					   i == 3 ? GENMASK(2, 0) : 0xff, sdm_bytes[i]))
			goto report;
	if (s31_worker_freq_update(rc, S31_SDM_SLAVE, 0, BIT(3), BIT(3)))
		goto report;

	stage = "baseline";
	p->freq_ana_phase = stage;
	if (s31_worker_freq_select(rc, S31_RFPLL_SELECT) ||
	    s31_worker_freq_read(rc, S31_RFPLL_SLAVE, 7, &baseline))
		goto report;
	saw_low = !(baseline & S31_FREQ_CAL_DONE);

	stage = "restart-bit6-clear";
	p->freq_ana_phase = stage;
	if (s31_worker_freq_update(rc, S31_RFPLL_SLAVE, 0, BIT(6), 0))
		goto report;
	stage = "restart-bit5-clear";
	p->freq_ana_phase = stage;
	rc->freq_write = S31_FREQ_CLEAR_WRITE;
	if (s31_worker_freq_update(rc, S31_RFPLL_SLAVE, 0, BIT(5), 0))
		goto report;
	stage = "restart-bit5-set";
	p->freq_ana_phase = stage;
	if (s31_worker_freq_update(rc, S31_RFPLL_SLAVE, 0, BIT(5), BIT(5)))
		goto report;
	stage = "restart-bit6-set";
	p->freq_ana_phase = stage;
	rc->freq_write = S31_FREQ_REASSERT_WRITE;
	if (s31_worker_freq_update(rc, S31_RFPLL_SLAVE, 0, BIT(6), BIT(6)))
		goto report;
	programmed = true;

	stage = "status";
	p->freq_ana_phase = stage;
	while (polls < ARRAY_SIZE(status)) {
		usleep_range(S31_RFPLL_WAIT_US, S31_RFPLL_WAIT_US + 10);
		if (!ktime_before(ktime_get(), rc->deadline))
			break;
		if (s31_worker_freq_read(rc, S31_RFPLL_SLAVE, 7, &status[polls]))
			goto report;
		if (status[polls++] & S31_FREQ_CAL_DONE) {
			done = true;
			edge = saw_low;
			break;
		}
		saw_low = true;
	}
	if (!done) {
		outcome = "timeout";
		goto report;
	}

	stage = "sdm-readback";
	p->freq_ana_phase = stage;
	if (s31_worker_freq_select(rc, S31_SDM_SELECT))
		goto report;
	for (i = 0; i < ARRAY_SIZE(sdm); i++) {
		if (s31_worker_freq_read(rc, S31_SDM_SLAVE, 3 + i, &sdm[i]))
			goto report;
		sdm_reads++;
		if ((sdm[i] & (i == 3 ? GENMASK(2, 0) : 0xff)) != sdm_bytes[i])
			goto report;
	}

	stage = "cap-read";
	p->freq_ana_phase = stage;
	if (s31_worker_freq_select(rc, S31_RFPLL_SELECT) ||
	    s31_worker_freq_read(rc, S31_RFPLL_SLAVE, 5, &cap5))
		goto report;
	cap_reads++;
	if (s31_worker_freq_read(rc, S31_RFPLL_SLAVE, 7, &cap7))
		goto report;
	cap_reads++;
	if (s31_worker_freq_read(rc, S31_RFPLL_SLAVE, 12, &cap12))
		goto report;
	cap_reads++;
	if (p->worker_rfpll_cap) {
		u8 high = cap7 & S31_RFPLL_CAP_HIGH_IN ? S31_RFPLL_CAP_HIGH_OUT : 0;

		stage = "cap-transfer";
		p->freq_ana_phase = stage;
		cap_code = cap5 | (high ? BIT(8) : 0);
		if (s31_worker_freq_update(rc, S31_RFPLL_SLAVE, 1, 0xff, cap5) ||
		    s31_worker_freq_update(rc, S31_RFPLL_SLAVE, 2, S31_RFPLL_CAP_HIGH_OUT, high))
			goto report;
	}
	stage = "restore";
	p->freq_ana_phase = stage;
	outcome = edge ? "done-edge" : "done-observed";
	ret = 0;

report:
	if (ret && !ktime_before(ktime_get(), rc->deadline))
		outcome = "timeout";
	rc->deadline = deadline;
	p->freq_ana_phase = "restore";
	/* A failed transition cannot authorize a selector store. */
	if (rc->freq_write)
		p->freq_ana_state = S31_FREQ_ANA_FAULT;
	if (entered &&
	    ((p->freq_ana_state != S31_FREQ_ANA_STRICT &&
	      p->freq_ana_state != S31_FREQ_ANA_VERIFIED) ||
	     s31_worker_freq_select(rc, S31_RC_TSENS_SELECT))) {
		if (!ret)
			outcome = "restore-failed";
		ret = -EIO;
	}
	dev_info(p->dev,
		 "S31_RFPLL_FREQ_RESET_REQUIRED generation=%llu outcome=%s stage=%s channel=%u mhz=%u word=%07x programmed=%u baseline=%02x polls=%u first=%02x last=%02x status=%*phN low_to_high=%u done=%u sdm_reads=%u sdm=%*phN cap_reads=%u cap5=%02x cap7=%02x cap12=%02x commands=%u route=%08x selector=%08x ana_observed=%08x ana_verified=%08x\n",
		 p->runtime->session.lease.live.generation, outcome, stage, channel,
		 mhz, word, programmed, baseline, polls, status[0],
		 polls ? status[polls - 1] : 0, (int)polls, status, edge, done, sdm_reads,
		 (int)ARRAY_SIZE(sdm), sdm, cap_reads, cap5, cap7, cap12, rc->commands,
		 expected[S31_ANA_OBS_ROUTE], expected[S31_ANA_OBS_CFG],
		 p->freq_ana_observed, p->freq_ana_verified);
	if (!ret && p->worker_rfpll_cap)
		dev_info(p->dev,
			 "S31_RFPLL_CAP_TRANSFER_RESET_REQUIRED generation=%llu code=%03x done_edge=%u\n",
			 p->runtime->session.lease.live.generation, cap_code, edge);
	if (!ret && p->worker_post_cap)
		return s31_worker_post_cap(rc, reserve);
	return ret;
}

/* Called only after all filter bytes and its restored endpoint were verified. */
static int s31_worker_rfpll_chgp(struct s31_rc_trial *rc, u64 reserve)
{
	static const u8 regs[] = { 0, 4, S31_RFPLL_CONTROL_REG, 11, 21, 13 };
	struct s31_prepared_bench *p = rc->p;
	u32 *expected = rc->expected;
	ktime_t start = ktime_get();
	u8 values[] = { 0x68, 0xa8, 0, 0x44, 0x08, 0x0a };
	u8 init_readback[ARRAY_SIZE(regs)] = {};
	u8 status[S31_RFPLL_STATUS_POLLS] = {};
	u8 saved = 0, baseline = 0, raw = 0, code = 0, derived = 0, final = 0;
	unsigned int i, polls = 0;
	bool saw_low = false, edge = false;
	const char *stage = "filter-endpoint";
	const char *outcome = "refused";
	int ret = -EIO;

	rc->commands = 0;
	rc->reserve = reserve + s31_worker_rfpll_freq_ms(p);
	rc->deadline = ktime_add_us(start, S31_RFPLL_CHGP_MS * 1000);
	if (!s31_worker_bias_time_check(p, rc->reserve + S31_RFPLL_CHGP_MS, false) ||
	    expected[S31_ANA_OBS_CFG] != S31_TSENS_DAC_SELECTOR ||
	    expected[S31_ANA_OBS_ROUTE] != S31_TSENS_DAC_ROUTE ||
	    (expected[S31_ANA_OBS_CTRL1] & ~S31_ANA_RESULT_DATA) !=
		((15 << 8) | S31_FILTER_SLAVE) ||
	    !s31_worker_rc_check(rc))
		goto report;

	stage = "select";
	if (s31_worker_rc_conf(rc, S31_ANA_OBS_CFG, S31_ANA_CONF1,
			       S31_RC_TSENS_SELECT, S31_RC_TSENS_SELECT) ||
	    s31_worker_rc_conf(rc, S31_ANA_OBS_ROUTE, S31_ANA_CONF2, S31_RFPLL_ROUTE, 0) ||
	    s31_worker_rc_conf(rc, S31_ANA_OBS_CFG, S31_ANA_CONF1, S31_RFPLL_SELECT, 0))
		goto report;

	stage = "save-reg15";
	if (s31_worker_rfpll_read(rc, S31_RFPLL_CONTROL_REG, &saved))
		goto report;

	/* Only the verified RFPLL writes from phy_i2c_init1. */
	stage = "init1-rfpll";
	values[2] = saved;
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		if (s31_worker_rfpll_store(rc, regs[i], values[i], &init_readback[i]))
			goto report;

	stage = "baseline";
	if (s31_worker_rfpll_read(rc, S31_RFPLL_STATUS_REG, &baseline))
		goto report;
	saw_low = !(baseline & BIT(7));

	stage = "trigger";
	if (s31_worker_rfpll_store(rc, S31_RFPLL_CONTROL_REG, saved & ~BIT(6), &final) ||
	    s31_worker_rfpll_store(rc, S31_RFPLL_CONTROL_REG, final & ~BIT(5), &final) ||
	    s31_worker_rfpll_store(rc, S31_RFPLL_CONTROL_REG, final | BIT(5), &final))
		goto report;

	stage = "status";
	usleep_range(S31_RFPLL_WAIT_US, S31_RFPLL_WAIT_US + 10);
	while (polls < ARRAY_SIZE(status)) {
		if (s31_worker_rfpll_read(rc, S31_RFPLL_STATUS_REG, &raw))
			goto report;
		status[polls++] = raw;
		code = raw & GENMASK(4, 0);
		if (raw & BIT(7)) {
			edge = saw_low;
			break;
		}
		saw_low = true;
	}
	if (!(raw & BIT(7))) {
		outcome = "timeout";
		goto report;
	}

	stage = "program";
	derived = min(31, 9 + 7 * code / 6);
	if (s31_worker_rfpll_store(rc, S31_RFPLL_CONTROL_REG, final | BIT(6), &final) ||
	    s31_worker_rfpll_store(rc, S31_RFPLL_CONTROL_REG,
				   (final & ~GENMASK(4, 0)) | derived, &final))
		goto report;

	stage = "restore";
	if (s31_worker_rc_conf(rc, S31_ANA_OBS_CFG, S31_ANA_CONF1,
			       S31_RFPLL_SELECT, S31_RFPLL_SELECT) ||
	    s31_worker_rc_conf(rc, S31_ANA_OBS_CFG, S31_ANA_CONF1, S31_RC_TSENS_SELECT, 0) ||
	    expected[S31_ANA_OBS_CFG] != S31_TSENS_DAC_SELECTOR ||
	    expected[S31_ANA_OBS_ROUTE] != S31_TSENS_DAC_ROUTE)
		goto report;
	outcome = "chgp-complete";
	ret = 0;

report:
	if (ret && ktime_compare(ktime_get(), rc->deadline) >= 0)
		outcome = "timeout";
	dev_info(p->dev,
		 "S31_RFPLL_CHGP_RESET_REQUIRED generation=%llu outcome=%s stage=%s saved=%02x init_readback=%*phN baseline=%02x polls=%u status=%*phN low_to_high=%u raw=%02x done=%u code=%u derived=%u final=%02x commands=%u elapsed_us=%lld route=%08x selector=%08x ctrl0=%08x ctrl1=%08x\n",
		 p->runtime->session.lease.live.generation, outcome, stage, saved,
		 (int)ARRAY_SIZE(init_readback), init_readback, baseline, polls,
		 (int)polls, status, edge, raw, !!(raw & BIT(7)), code, derived, final,
		 rc->commands, ktime_us_delta(ktime_get(), start), expected[S31_ANA_OBS_ROUTE],
		 expected[S31_ANA_OBS_CFG], expected[S31_ANA_OBS_CTRL0],
		 expected[S31_ANA_OBS_CTRL1]);
	if (!ret)
		rc->chgp = final;
	if (!ret && p->worker_rfpll_freq)
		return s31_worker_rfpll_frequency(rc, reserve);
	return ret;
}

static int s31_worker_filter_program(struct s31_rc_trial *rc, u8 code, u64 reserve)
{
	static const u8 regs[] = {
		20, 21, 22, 23, 24, 25, 28, 29, 30, 31, 4, 5, 6, 7, 12, 13, 14, 15,
	};
	const int *params = rc->params;
	const u8 values[] = {
		clamp(params[2] + 6, 2, 60), clamp(params[2] + 6, 2, 60),
		clamp(params[2] - 2, 2, 60), params[2], params[3], params[3],
		params[5], params[5], params[5] | BIT(6), params[5],
		params[0], params[0], params[1], params[1],
		params[0], params[0], params[1], params[1],
	};
	struct s31_prepared_bench *p = rc->p;
	u32 *expected = rc->expected;
	ktime_t start = ktime_get();
	u8 readback[ARRAY_SIZE(regs)];
	unsigned int i = 0, changed = 0;

	rc->commands = 0;
	rc->reserve = reserve + (p->worker_rfpll ? S31_RFPLL_CHGP_MS : 0) +
		      s31_worker_rfpll_freq_ms(p);
	rc->deadline = ktime_add_us(start, S31_FILTER_PROGRAM_MS * 1000);

	/* Deselect TSENS before changing the route or selecting the filter. */
	if (!s31_worker_bias_time_check(p, rc->reserve + S31_FILTER_PROGRAM_MS, false) ||
	    expected[S31_ANA_OBS_CFG] != S31_TSENS_DAC_SELECTOR ||
	    expected[S31_ANA_OBS_ROUTE] != S31_TSENS_DAC_ROUTE ||
	    s31_worker_rc_conf(rc, S31_ANA_OBS_CFG, S31_ANA_CONF1,
			       S31_FILTER_SELECT_MASK, S31_FILTER_SELECT_MASK) ||
	    s31_worker_rc_conf(rc, S31_ANA_OBS_ROUTE, S31_ANA_CONF2, S31_FILTER_ROUTE, 0) ||
	    s31_worker_rc_conf(rc, S31_ANA_OBS_CFG, S31_ANA_CONF1,
			       S31_FILTER_SELECT, 0))
		goto fail;

	for (; i < ARRAY_SIZE(regs); i++) {
		u32 command = (regs[i] << 8) | S31_FILTER_SLAVE;

		if (s31_worker_guarded_master1_command(rc, command))
			goto fail;
		readback[i] = FIELD_GET(S31_ANA_RESULT_DATA, expected[S31_ANA_OBS_CTRL1]);
		if (readback[i] == values[i])
			continue;

		changed++;
		if (s31_worker_guarded_master1_command(rc, S31_ANA_WR |
						       (values[i] << 16) | command) ||
		    s31_worker_guarded_master1_command(rc, command))
			goto fail;
		readback[i] = FIELD_GET(S31_ANA_RESULT_DATA, expected[S31_ANA_OBS_CTRL1]);
		if (readback[i] != values[i])
			goto fail;
	}

	/* Isolate the filter before returning the selector to TSENS. */
	if (s31_worker_rc_conf(rc, S31_ANA_OBS_CFG, S31_ANA_CONF1,
			       S31_FILTER_SELECT, S31_FILTER_SELECT) ||
	    s31_worker_rc_conf(rc, S31_ANA_OBS_CFG, S31_ANA_CONF1, S31_RC_TSENS_SELECT, 0))
		goto fail;

	dev_info(p->dev,
		 "S31_FILTER_PROGRAM_RESET_REQUIRED generation=%llu code=%u regs=%*phN expected=%*phN readback=%*phN changed=%u commands=%u elapsed_us=%lld route=%08x selector=%08x ctrl0=%08x ctrl1=%08x\n",
		 p->runtime->session.lease.live.generation, code,
		 (int)ARRAY_SIZE(regs), regs, (int)ARRAY_SIZE(values), values,
		 (int)ARRAY_SIZE(readback), readback, changed, rc->commands,
		 ktime_us_delta(ktime_get(), start), expected[S31_ANA_OBS_ROUTE],
		 expected[S31_ANA_OBS_CFG], expected[S31_ANA_OBS_CTRL0],
		 expected[S31_ANA_OBS_CTRL1]);
	if (p->worker_rfpll)
		return s31_worker_rfpll_chgp(rc, reserve);
	return 0;

fail:
	dev_err(p->dev,
		"modem-worker filter refused index=%u commands=%u elapsed_us=%lld; external reset required\n",
		i, rc->commands, ktime_us_delta(ktime_get(), start));
	return -EIO;
}

static int s31_worker_rc_measure(struct s31_prepared_bench *p, u32 *expected,
				 const u32 *clocks, u64 reserve,
				 const struct s31_tsens_state *state)
{
	struct s31_rc_trial rc = {
		.p = p, .tsens = state, .clocks = clocks, .expected = expected,
		.reserve = reserve,
	};
	unsigned int rc_ms = p->worker_filter ? S31_FILTER_RC_MEASURE_MS : S31_RC_MEASURE_MS;
	ktime_t start = ktime_get();
	const int *params = rc.params;
	u8 result, raw, code, gate, cal;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (p->worker_filter)
		rc.reserve += S31_FILTER_PROGRAM_MS;
	if (p->worker_rfpll)
		rc.reserve += S31_RFPLL_CHGP_MS + s31_worker_rfpll_freq_ms(p);
	rc.deadline = ktime_add_us(start, rc_ms * 1000);
	if (!s31_worker_bias_time_check(p, rc.reserve + rc_ms, false) ||
	    expected[S31_ANA_OBS_CFG] != S31_TSENS_DAC_SELECTOR ||
	    expected[S31_ANA_OBS_ROUTE] != S31_TSENS_DAC_ROUTE ||
	    expected[S31_ANA_OBS_CTRL1] != S31_RF_SDM_READY)
		goto fail;

	/* Deselect TSENS before changing the route, then select one slave at a time. */
	if (s31_worker_rc_conf(&rc, S31_ANA_OBS_CFG, S31_ANA_CONF1,
			       S31_RC_TSENS_SELECT, S31_RC_TSENS_SELECT) ||
	    s31_worker_rc_conf(&rc, S31_ANA_OBS_ROUTE, S31_ANA_CONF2, S31_RC_ROUTE_MASK, 0) ||
	    s31_worker_rc_update(&rc, S31_RC_CAL_SLAVE, 17, GENMASK(5, 4), 3 << 4, &result) ||
	    s31_worker_rc_update(&rc, S31_RC_CAL_SLAVE, 15, GENMASK(7, 3), 1 << 3, &result) ||
	    s31_worker_rc_update(&rc, S31_RC_CAL_SLAVE, 19, GENMASK(5, 2), 9 << 2, &result) ||
	    s31_worker_rc_update(&rc, S31_RC_GATE_SLAVE, 8, BIT(2), BIT(2), &result) ||
	    s31_worker_rc_update(&rc, S31_RC_CAL_SLAVE, 19, BIT(0), BIT(0), &result) ||
	    s31_worker_rc_update(&rc, S31_RC_CAL_SLAVE, 19, BIT(1), 0, &result) ||
	    s31_worker_rc_update(&rc, S31_RC_CAL_SLAVE, 19, BIT(1), BIT(1), &result))
		goto fail;

	usleep_range(S31_RC_WAIT_US, S31_RC_WAIT_US + 50);
	if (s31_worker_rc_read(&rc, S31_RC_CAL_SLAVE, 20, &raw) ||
	    s31_worker_rc_update(&rc, S31_RC_GATE_SLAVE, 8, BIT(2), 0, &gate) ||
	    s31_worker_rc_update(&rc, S31_RC_CAL_SLAVE, 19, BIT(0), 0, &cal) ||
	    s31_worker_rc_conf(&rc, S31_ANA_OBS_CFG, S31_ANA_CONF1,
			       S31_RC_GATE_SELECT | S31_RC_CAL_SELECT | S31_RC_TSENS_SELECT,
			       S31_RC_GATE_SELECT | S31_RC_CAL_SELECT))
		goto fail;

	code = raw & GENMASK(5, 0);
	s31_worker_rc_params(code, rc.params);
	dev_info(p->dev,
		 "S31_RC_MEASURE_RESET_REQUIRED generation=%llu outcome=read-completed raw=%02x code=%u params=%d,%d,%d,%d,%d,%d gate_mask=04 gate=%02x cal_mask=01 cal=%02x commands=%u elapsed_us=%lld route=%08x selector=%08x ctrl0=%08x ctrl1=%08x\n",
		 p->runtime->session.lease.live.generation, raw, code, params[0], params[1],
		 params[2], params[3], params[4], params[5], gate, cal, rc.commands,
		 ktime_us_delta(ktime_get(), start), expected[S31_ANA_OBS_ROUTE],
		 expected[S31_ANA_OBS_CFG], expected[S31_ANA_OBS_CTRL0],
		 expected[S31_ANA_OBS_CTRL1]);
	if (p->worker_filter)
		return s31_worker_filter_program(&rc, code, reserve);
	return 0;

fail:
	dev_err(p->dev, "modem-worker RC refused commands=%u elapsed_us=%lld; external reset required\n",
		rc.commands, ktime_us_delta(ktime_get(), start));
	return -EIO;
}

static int s31_worker_tsens_measure(struct s31_prepared_bench *p, u32 *expected,
				    const u32 *clocks, u64 reserve)
{
	static const u32 clock_steps[] = {
		0, S31_TSENS_CLK_EN, S31_TSENS_CLK_EN | S31_TSENS_RST, S31_TSENS_CLK_EN,
	};
	void __iomem *lp_clk = p->b->lp_peri + S31_LP_TSENS_CTRL;
	void __iomem *base = p->b->tsens;
	struct s31_tsens_state state;
	ktime_t deadline, start;
	s64 elapsed;
	u32 samples[S31_TSENS_SAMPLE_COUNT];
	u32 baseline, baseline_raw, clk_before, wake_before, int_before, before;
	u32 raw_min = 0xff, raw_max = 0;
	unsigned int i, changed = 0, qualified = 0, ready_high = 0;
	bool ready_edge = false, raw_active, baseline_only;
	u64 rc_ms = s31_worker_rc_chain_ms(p);

	lockdep_assert_held(&s31_icg_bench_lock);
	if (!s31_worker_bias_time_check(p, reserve + rc_ms + S31_TSENS_MEASURE_MS, false))
		return -EIO;
	deadline = ktime_add_us(ktime_get(), S31_TSENS_MEASURE_MS * 1000);

	/* The master terminal owner is already pinned before the first store. */
	for (i = 1; i < ARRAY_SIZE(clock_steps); i++) {
		if (!s31_worker_tsens_measure_check(p, expected, clocks, deadline,
						    reserve + rc_ms, clock_steps[i - 1]))
			return -EIO;
		writel(clock_steps[i], lp_clk);
	}

	if (!s31_worker_tsens_measure_check(p, expected, clocks, deadline,
					    reserve + rc_ms, S31_TSENS_CLK_EN))
		return -EIO;
	clk_before = readl(base + S31_TSENS_CLK_CONF);
	if (clk_before == U32_MAX ||
	    !s31_worker_tsens_measure_check(p, expected, clocks, deadline,
					    reserve + rc_ms, S31_TSENS_CLK_EN) ||
	    readl(base + S31_TSENS_CLK_CONF) != clk_before ||
	    !s31_worker_tsens_measure_check(p, expected, clocks, deadline,
					    reserve + rc_ms, S31_TSENS_CLK_EN))
		return -EIO;
	state.clk = clk_before | S31_TSENS_REG_CLK_EN;
	writel(state.clk, base + S31_TSENS_CLK_CONF);
	if (!s31_worker_tsens_measure_check(p, expected, clocks, deadline,
					    reserve + rc_ms, S31_TSENS_CLK_EN) ||
	    readl(base + S31_TSENS_CLK_CONF) != state.clk ||
	    !s31_worker_tsens_measure_check(p, expected, clocks, deadline,
					    reserve + rc_ms, S31_TSENS_CLK_EN))
		return -EIO;

	baseline = readl(base);
	state.ctrl = baseline & ~S31_TSENS_STATUS;
	wake_before = readl(base + S31_TSENS_WAKEUP_CTRL);
	state.wake = wake_before & ~S31_TSENS_OVER_UPPER;
	int_before = readl(base + S31_TSENS_INT_ENA);
	state.int_ena = int_before;
	state.rate = readl(base + S31_TSENS_SAMPLE_RATE);
	if (baseline == U32_MAX || state.ctrl & (S31_TSENS_POWER | S31_TSENS_SAMPLE_EN) ||
	    wake_before == U32_MAX || state.wake & S31_TSENS_WAKE_EN ||
	    state.int_ena == U32_MAX || state.rate == U32_MAX ||
	    !s31_worker_tsens_measure_check(p, expected, clocks, deadline,
					    reserve + rc_ms, S31_TSENS_CLK_EN) ||
	    !s31_tsens_state_matches(base, &state, &before) ||
	    !s31_worker_tsens_measure_check(p, expected, clocks, deadline,
					    reserve + rc_ms, S31_TSENS_CLK_EN))
		return -EIO;

	if (state.int_ena & S31_TSENS_INT_ENA_BIT) {
		state.int_ena &= ~S31_TSENS_INT_ENA_BIT;
		writel(state.int_ena, base + S31_TSENS_INT_ENA);
		if (!s31_worker_tsens_measure_check(p, expected, clocks, deadline,
						    reserve + rc_ms, S31_TSENS_CLK_EN) ||
		    !s31_tsens_state_matches(base, &state, &before) ||
		    !s31_worker_tsens_measure_check(p, expected, clocks, deadline,
						    reserve + rc_ms, S31_TSENS_CLK_EN))
			return -EIO;
	}

	/* Keep sample and wakeup disabled; take settled reads of CTRL.out. */
	state.ctrl = (state.ctrl & ~S31_TSENS_INT_EN) | S31_TSENS_WAKE_MASK | S31_TSENS_POWER;
	writel(state.ctrl, base);
	start = ktime_get();
	usleep_range(300, 400);

	baseline_raw = baseline & S31_TSENS_RAW;
	for (i = 0; i < ARRAY_SIZE(samples); i++) {
		u32 raw;

		if (i)
			usleep_range(1000, 1100);
		if (!s31_worker_tsens_measure_check(p, expected, clocks, deadline,
						    reserve + rc_ms, S31_TSENS_CLK_EN) ||
		    !s31_tsens_state_matches(base, &state, &samples[i]) ||
		    !s31_worker_tsens_measure_check(p, expected, clocks, deadline,
						    reserve + rc_ms, S31_TSENS_CLK_EN))
			return -EIO;

		raw = samples[i] & S31_TSENS_RAW;
		raw_min = min(raw_min, raw);
		raw_max = max(raw_max, raw);
		if (raw != baseline_raw) {
			changed++;
			if (raw && raw != 0xff)
				qualified++;
		}
		if (samples[i] & S31_TSENS_READY) {
			ready_high++;
			if (i && !(samples[i - 1] & S31_TSENS_READY))
				ready_edge = true;
		}
	}

	elapsed = ktime_us_delta(ktime_get(), start);
	raw_active = qualified >= 2 && raw_min && raw_max != 0xff;
	/* The capacitor trial consumes no temperature value. */
	baseline_only = p->worker_rfpll_cap && baseline_raw == 0x80 &&
			raw_min == 0x80 && raw_max == 0x80;
	dev_info(p->dev,
		 "modem-worker TSENS reset CTRL=%08x CLK_CONF=%08x->%08x WAKEUP_CTRL=%08x INT_ENA=%08x sample_rate=%u\n",
		 baseline, clk_before, state.clk, wake_before, int_before, state.rate);
	dev_info(p->dev,
		 "S31_TSENS_CONTINUOUS_RESET_REQUIRED generation=%llu outcome=%s count=%u baseline_raw=%02x min=%02x max=%02x changed=%u qualified=%u ready_high=%u ready_edge=%u elapsed_us=%lld ctrl=%08x clk=%08x wake=%08x int_ena=%08x rate=%u samples=%08x,%08x,%08x,%08x,%08x,%08x,%08x,%08x\n",
		 p->runtime->session.lease.live.generation,
		 raw_active ? "raw-active" : baseline_only ? "baseline-only" : "inconclusive",
		 (unsigned int)ARRAY_SIZE(samples), baseline_raw, raw_min, raw_max,
		 changed, qualified, ready_high, (unsigned int)ready_edge,
		 elapsed, state.ctrl, state.clk, state.wake, state.int_ena,
		 state.rate, samples[0], samples[1], samples[2], samples[3], samples[4],
		 samples[5], samples[6], samples[7]);
	if (p->worker_rc) {
		if (!raw_active && !baseline_only)
			return -EIO;
		return s31_worker_rc_measure(p, expected, clocks, reserve, &state);
	}
	return 0;
}

/* Each idle boundary checks the full powered master and inhibits. */
static bool s31_worker_tsens_check(struct s31_prepared_bench *p,
				   const u32 *expected, const u32 *clocks,
				   ktime_t deadline, u64 reserve)
{
	return !readl(p->b->lp_peri + S31_LP_TSENS_CTRL) &&
	       s31_worker_master_check(p, expected, clocks, deadline, reserve, BIT(20));
}

/*
 * Only SARADC slave 0x69 register 6 is admitted. A write is constructed
 * from the immediately preceding fresh read while the bench lock is held.
 */
static int s31_worker_tsens_command(struct s31_prepared_bench *p, u32 *expected,
				    const u32 *clocks, ktime_t deadline, u64 reserve,
				    bool write)
{
	struct s31_rf_read_diag diag = { .fresh = true, .reserve = reserve };
	u32 latch = expected[S31_ANA_OBS_CTRL0];
	u32 command = S31_TSENS_DAC_READ;

	if (expected[S31_ANA_OBS_ROUTE] != S31_TSENS_DAC_ROUTE ||
	    expected[S31_ANA_OBS_CFG] != S31_TSENS_DAC_SELECTOR ||
	    !s31_worker_tsens_check(p, expected, clocks, deadline, reserve))
		return -EIO;
	if (write) {
		if ((latch & ~S31_ANA_RESULT_DATA) != S31_TSENS_DAC_READ ||
		    (latch & (S31_TSENS_DAC_CODE << 16)) == S31_TSENS_DAC_CODE << 16)
			return -EIO;
		command |= S31_ANA_WR | (latch & GENMASK(23, 20)) |
			   (S31_TSENS_DAC_CODE << 16);
	}

	if (s31_worker_rf_pwr_read(p, expected, clocks, S31_RF_PWC_ON,
				   command, 0, deadline, &diag)) {
		dev_err(p->dev, "modem-worker TSENS cmd=%08x before=%08x status=%08x stage=%s fault=%s\n",
			command, diag.before, diag.actual, diag.stage, diag.fault);
		return -EIO;
	}
	if (!s31_worker_tsens_check(p, expected, clocks, deadline, reserve))
		return -EIO;

	dev_info(p->dev, "modem-worker TSENS cmd=%08x before=%08x status=%08x poll_us=%lld\n",
		 command, diag.before, diag.actual, diag.poll_us);
	return 0;
}

static int s31_worker_tsens_dac(struct s31_prepared_bench *p, const u32 *endpoint,
				const u32 *clocks, u64 reserve)
{
	static const struct {
		unsigned int index;
		u32 offset;
		u32 word;
	} setup[] = {
		{ S31_ANA_OBS_CFG, S31_ANA_CONF1, S31_TSENS_DAC_SELECTOR },
		{ S31_ANA_OBS_ROUTE, S31_ANA_CONF2, S31_TSENS_DAC_ROUTE },
	};
	u32 expected[S31_ANA_OBS_COUNT], old, target, result;
	u64 margin = reserve + s31_worker_tsens_measure_ms(p);
	unsigned int i;
	ktime_t deadline;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (p->worker_master_stores != 2 || p->worker_pwdet_fe_stores != 13 ||
	    !s31_worker_bias_time_check(p, margin + S31_TSENS_DAC_MS, false))
		return -EIO;
	deadline = ktime_add_us(ktime_get(), S31_TSENS_DAC_MS * 1000);
	memcpy(expected, endpoint, sizeof(expected));

	/* The terminal owner already holds the resources until external reset. */
	for (i = 0; i < ARRAY_SIZE(setup); i++) {
		if (!s31_worker_tsens_check(p, expected, clocks, deadline, margin))
			return -EIO;
		expected[setup[i].index] = setup[i].word;
		writel(setup[i].word, p->b->ana + setup[i].offset);
	}
	if (s31_worker_tsens_command(p, expected, clocks, deadline, margin, false))
		return -EIO;

	old = (expected[S31_ANA_OBS_CTRL0] & S31_ANA_RESULT_DATA) >> 16;
	target = old | S31_TSENS_DAC_CODE;
	if (old != target &&
	    (s31_worker_tsens_command(p, expected, clocks, deadline, margin, true) ||
	     s31_worker_tsens_command(p, expected, clocks, deadline, margin, false)))
		return -EIO;
	result = (expected[S31_ANA_OBS_CTRL0] & S31_ANA_RESULT_DATA) >> 16;
	if (result != target)
		return -EIO;

	dev_info(p->dev,
		 "S31_TSENS_DAC_RESET_REQUIRED generation=%llu old=%02x result=%02x changed=%u commands=%u\n",
		 p->runtime->session.lease.live.generation, old, result,
		 old != target, old == target ? 1 : 3);
	return p->b->tsens ? s31_worker_tsens_measure(p, expected, clocks, reserve) : 0;
}

static int s31_worker_pwdet_fe_partial(struct s31_prepared_bench *p,
				       const u32 *expected, const u32 *clocks,
				       u64 reserve)
{
	static const u32 baseline[] = {
		0x00184008, 0x07072700, 0x004f1757, 0x000005a8, 0xc0000000, 0x00000003,
		0, 0, 0x00000100, 0x16100003, 0x26240c02, 0,
	};
	static const struct {
		enum s31_pwdet_fe_word word;
		u32 mask;
		u32 value;
	} stores[] = {
		{ S31_FE_810, U32_MAX, 0x0f0f0fff },
		{ S31_FE_814, U32_MAX, 0x00ff0f64 },
		{ S31_FE_808, 0x00000ff0, 0x00000500 },
		{ S31_FE_818, U32_MAX, 0x0000aaaa },
		{ S31_FE_808, 0x00700000, 0x00200000 },
		{ S31_FE_894, BIT(20), BIT(20) },
		{ S31_FE_408, BIT(25), BIT(25) },
		{ S31_FE_408, BIT(26), BIT(26) },
		{ S31_FE_444, BIT(8), 0 },
		{ S31_FE_408, 0xff000000, 0xa0000000 },
		{ S31_FE_40C, BIT(2), BIT(2) },
		{ S31_FE_444, BIT(11), 0 },
		{ S31_FE_86C, 0xff, 0x04 },
	};
	u32 words[ARRAY_SIZE(baseline)], pwdet[ARRAY_SIZE(baseline)];
	ktime_t deadline;
	unsigned int stage, pass, i;
	u64 tsens_ms = s31_worker_tsens_measure_ms(p) +
		       (p->worker_tsens_dac ? S31_TSENS_DAC_MS : 0);

	lockdep_assert_held(&s31_icg_bench_lock);
	if (p->worker_master_stores != 2 || p->worker_pwdet_fe_stores ||
	    !s31_worker_bias_time_check(p, reserve + tsens_ms + S31_PWDET_FE_PARTIAL_MS, false))
		return -EIO;
	deadline = ktime_add_us(ktime_get(), S31_PWDET_FE_PARTIAL_MS * 1000);
	memcpy(words, baseline, sizeof(words));

	/* The master check precedes the first pass and follows each pass. */
	for (stage = 0; stage <= ARRAY_SIZE(stores); stage++) {
		for (pass = 0; pass < 2; pass++) {
			for (i = 0; i < ARRAY_SIZE(words); i++) {
				if (ktime_compare(ktime_get(), deadline) >= 0 ||
				    !s31_worker_bias_time_check(p, reserve + tsens_ms, false) ||
				    readl(p->b->fe + s31_pwdet_fe_offsets[i]) != words[i])
					return -EIO;
			}
			if (!s31_worker_master_check(p, expected, clocks, deadline,
						     reserve + tsens_ms, words[S31_FE_894]))
				return -EIO;
		}
		if (stage == 5)
			memcpy(pwdet, words, sizeof(pwdet));
		if (stage == ARRAY_SIZE(stores))
			break;

		i = stores[stage].word;
		words[i] = (words[i] & ~stores[stage].mask) | stores[stage].value;
		if (ktime_compare(ktime_get(), deadline) >= 0 ||
		    !s31_worker_bias_time_check(p, reserve + tsens_ms, false))
			return -EIO;
		p->worker_pwdet_fe_stores++;
		writel(words[i], p->b->fe + s31_pwdet_fe_offsets[i]);
	}

	if (p->worker_analog_inventory &&
	    s31_worker_analog_inventory(p, expected, clocks, deadline, reserve + tsens_ms))
		return -EIO;

	s31_worker_pwdet_fe_report(p, "entry", baseline);
	s31_worker_pwdet_fe_report(p, "pwdet", pwdet);
	s31_worker_pwdet_fe_report(p, "partial-fe", words);
	dev_info(p->dev, "S31_PWDET_FE_PARTIAL_RESET_REQUIRED generation=%llu stores=%u\n",
		 p->runtime->session.lease.live.generation, p->worker_pwdet_fe_stores);
	if (p->worker_tsens_dac && s31_worker_tsens_dac(p, expected, clocks, reserve)) {
		dev_err(p->dev, "modem-worker TSENS trial refused; external reset required\n");
		return -EIO;
	}
	return S31_PHY_WORKER_MASTER_TERMINAL;
}

/*
 * The store count is a write-ahead terminal state. The independent root
 * owner retains the clock journal and mappings even on driver unbind.
 */
static int s31_worker_master_terminal(struct s31_prepared_bench *p,
				      const u32 *expected, const u32 *clocks,
				      ktime_t deadline, u64 reserve)
{
	void __iomem *conf = p->b->ana + 0x18;
	u32 word;
	unsigned int i;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (!p->worker_master_trial || p->worker_master_stores ||
	    !p->worker_adc_digital_pending || !p->worker_powered_reg4_pending ||
	    !p->worker_rf_status_active || p->worker_pbus_pending ||
	    p->worker_sw_timing_pending || p->bbpll_route_attempted ||
	    p->worker_freq_stage != 3 || p->worker_fe_stage != 2 ||
	    expected[S31_ANA_OBS_CTRL0] != 0x00630466 ||
	    expected[S31_ANA_OBS_CTRL1] != S31_RF_SDM_READY ||
	    expected[S31_ANA_OBS_SW0] != 0x42 ||
	    expected[S31_ANA_OBS_SW1] != 0x42 ||
	    expected[S31_ANA_OBS_ARB] != 0x42)
		return -EIO;

	for (i = 0; i < 2; i++) {
		if (!s31_worker_powered_reg4_check(p, expected, clocks, deadline, 0, 0) ||
		    !s31_worker_adc_sample(p, 0x16100003) ||
		    s31_worker_freq_check(p, 3, expected))
			return -EIO;
		word = readl(conf);
		if (word != 0x2900e408 ||
		    ktime_compare(ktime_get(), deadline) >= 0 ||
		    !s31_worker_bias_time_check(p, 0, false))
			return -EIO;

		p->worker_master_stores = i + 1;
		writel(i ? word | BIT(6) : (word & ~0x600) | 0x400, conf);
	}

	if (!s31_worker_master_check(p, expected, clocks, deadline, 0, 0))
		return -EIO;
	if (p->worker_pwdet_fe_partial)
		return s31_worker_pwdet_fe_partial(p, expected, clocks, reserve);
	if (p->worker_pwdet_fe_inventory)
		return s31_worker_pwdet_fe_inventory(p, expected, clocks, deadline);

	return S31_PHY_WORKER_MASTER_TERMINAL;
}

static int s31_worker_adc_digital(struct s31_prepared_bench *p, const u32 *expected,
				  const u32 *clocks, u64 reserve)
{
	static const u32 words[] = {
		S31_FE_ADC_BASE, 0x16100002, 0x16100003, 0x16100002, S31_FE_ADC_BASE,
	};
	ktime_t deadline = ktime_add_us(ktime_get(), S31_ADC_DIGITAL_PHASE_MS * 1000);
	u64 margin = reserve + s31_worker_adc_window_ms(p) - S31_ADC_DIGITAL_PHASE_MS;
	unsigned int i;

	if (expected[S31_ANA_OBS_CTRL0] & (0x0c << 16))
		return -ENODATA;
	if (!s31_worker_bias_time_check(p, reserve + s31_worker_adc_window_ms(p), false))
		return -ENODATA;

	for (i = 0; i < ARRAY_SIZE(words); i++) {
		/* The restored RF-on context brackets both FE readbacks. */
		if (!s31_worker_powered_reg4_check(p, expected, clocks, deadline, margin, 0) ||
		    !s31_worker_adc_sample(p, words[i]) ||
		    !s31_worker_powered_reg4_check(p, expected, clocks, deadline, margin, 0))
			goto fail;
		if (i == ARRAY_SIZE(words) - 1)
			break;

		/* Allocate the second phase only after verifying the forward endpoint. */
		if (i == 2) {
			deadline = ktime_add_us(ktime_get(), S31_ADC_DIGITAL_PHASE_MS * 1000);
			if (p->worker_master_trial)
				return s31_worker_master_terminal(p, expected, clocks, deadline,
							  reserve);
			margin = reserve;
			if (!s31_worker_powered_reg4_check(p, expected, clocks, deadline,
							   margin, 0))
				goto fail;
		}
		p->worker_adc_digital_pending = true;
		writel(words[i + 1], p->b->fe + S31_FE_ADC_DIGITAL);
	}

	return 0;

fail:
	dev_err(p->dev, "modem-worker digital ADC boundary=%u refused\n", i);
	return -EIO;
}

/* Called with both BIAS stores verified and both uncertainty flags set. */
static int s31_worker_rf_pwr_probe(struct s31_prepared_bench *p, u32 *expected,
				   const u32 *clocks, u32 *sdm, int *observation,
				   u32 *powered_reg4, u64 inverse_margin)
{
	void __iomem *pmu = p->b->pmu;
	void __iomem *conf = p->b->ana + S31_ANA_CONF1;
	u32 bias_latch = expected[S31_ANA_OBS_CTRL1];
	u32 bias_timing = expected[S31_ANA_OBS_TIMING1], timing;
	ktime_t deadline;
	unsigned int stage = 0;
	bool group_admitted = p->worker_pbus_group &&
		s31_worker_bias_time_check(p, S31_PBUS_GROUP_MS + inverse_margin +
					   s31_worker_rf_window_ms(p) +
					   (p->worker_sw_timing ? S31_SW_TIMING_MS : 0), false);

	if (p->worker_rf_status_active || !s31_worker_rf_pwr_match(p, clocks, 0))
		goto fail;
	usleep_range(100, 150);
	stage = 1;
	if (s31_worker_bias_check(p, expected, true) ||
	    !s31_worker_rf_pwr_match(p, clocks, 0) ||
	    !s31_worker_rf_pwr_match(p, clocks, 0) ||
	    !s31_worker_bias_time(p, s31_worker_rf_window_ms(p)))
		goto fail;

	deadline = ktime_add_us(ktime_get(), S31_RF_WINDOW_US +
			       (p->b->tsens ? S31_TSENS_RF_MARGIN_US : 0));
	stage = 2;
	writel(S31_RF_PWC_ON, pmu + S31_RF_PWC);
	if (!s31_worker_rf_pwr_match(p, clocks, S31_RF_PWC_ON))
		goto fail;
	p->worker_rf_status_active = true;
	stage = 3;
	if (s31_worker_bias_check(p, expected, true) ||
	    !s31_worker_rf_pwr_match(p, clocks, S31_RF_PWC_ON) ||
	    !s31_worker_bias_time(p, 0) ||
	    ktime_compare(ktime_get(), deadline) >= 0)
		goto fail;

	stage = 4;
	/* Preserve the complete timing word, including the RO selector status. */
	timing = readl(p->b->ana + 0x0c);
	if ((timing & ~BIT(24)) != bias_timing ||
	    timing != readl(p->b->ana + 0x0c) ||
	    s31_runtime_verify(p->runtime) ||
	    !s31_worker_rf_pwr_match(p, clocks, S31_RF_PWC_ON) ||
	    !s31_worker_bias_time(p, 0) ||
	    ktime_compare(ktime_get(), deadline) >= 0)
		goto fail;

	/* Clear only the SDM mask bit in the qualified 16-bit selector. */
	expected[S31_ANA_OBS_TIMING1] = timing;
	expected[S31_ANA_OBS_CFG] = S31_RF_SDM_CONF;
	stage = 5;
	writel(S31_RF_SDM_CONF, conf);
	if (s31_worker_rf_pwr_read(p, expected, clocks, S31_RF_PWC_ON,
				   S31_RF_SDM_READ, 1, deadline, NULL))
		goto fail;
	*sdm = expected[S31_ANA_OBS_CTRL1];
	stage = 6;
	if (s31_worker_rf_pwr_read(p, expected, clocks, S31_RF_PWC_ON,
				   S31_RF_SDM_READ, 1, deadline, NULL) ||
	    expected[S31_ANA_OBS_CTRL1] != *sdm)
		goto fail;

	if (p->worker_rf_observe && *sdm == S31_RF_SDM_READY) {
		deadline = ktime_add_us(deadline, S31_RF_OBSERVE_MS * 1000);
		*observation = s31_worker_rf_observe(p, expected, clocks, deadline);
		if (*observation == -EIO)
			goto fail;
	}

	if (p->worker_pbus_inverse && !*observation && *sdm == S31_RF_SDM_READY) {
		ktime_t start = ktime_get();

		if (ktime_compare(start, deadline) >= 0)
			goto fail;
		*observation = s31_worker_pbus_trial(p, expected, clocks, deadline,
						     inverse_margin, group_admitted);
		if (*observation == -EIO)
			goto fail;
		if (p->worker_sw_timing && !*observation) {
			u64 margin = inverse_margin + s31_worker_rf_window_ms(p);

			*observation = s31_worker_sw_timing_trial(p, expected, clocks, margin);
			if (*observation == -EIO)
				goto fail;
		}
		/* Keep the original remaining RF window for the power inverse. */
		deadline = ktime_add_us(deadline, ktime_us_delta(ktime_get(), start));
		if (!s31_worker_pbus_live(p, clocks, deadline))
			goto fail;
	}

	if (p->worker_powered_reg4 && !*observation && *sdm == S31_RF_SDM_READY) {
		ktime_t start = ktime_get();
		u64 reserve = inverse_margin + s31_worker_rf_window_ms(p) -
			      S31_POWERED_REG4_MS - (p->b->tsens ? S31_TSENS_REG4_MARGIN_MS : 0);

		if (ktime_compare(start, deadline) >= 0 ||
		    !s31_worker_bias_time_check(p, reserve, false))
			goto fail;
		*observation = s31_worker_powered_reg4(p, expected, clocks, start, reserve);
		if (*observation == -EIO)
			goto fail;
		if (!*observation) {
			*powered_reg4 = expected[S31_ANA_OBS_CTRL0];
			if (p->worker_adc_digital) {
				u64 adc_reserve = reserve - s31_worker_adc_window_ms(p);
				int ret = s31_worker_adc_digital(p, expected, clocks, adc_reserve);

				if (ret == S31_PHY_WORKER_MASTER_TERMINAL)
					return ret;
				if (ret == -EIO)
					goto fail;
			}
		}
		deadline = ktime_add_us(deadline, ktime_us_delta(ktime_get(), start));
		if (!s31_worker_pbus_live(p, clocks, deadline))
			goto fail;
	}

	stage = 7;
	writel(0, pmu + S31_RF_PWC);
	p->worker_rf_status_active = false;
	if (!s31_worker_rf_pwr_match(p, clocks, 0))
		goto fail;
	/*
	 * RO TIMING1 bit24 can clear asynchronously after RF_PWC=0.
	 * Wait for the exact original word before checking resources
	 * or issuing another store. No other status transition is admitted.
	 */
	if (bias_timing != 0x06000000)
		goto fail;
	for (;;) {
		if (s31_runtime_verify(p->runtime) ||
		    !s31_worker_rf_pwr_match(p, clocks, 0) ||
		    !s31_worker_bias_time(p, 0) ||
		    ktime_compare(ktime_get(), deadline) >= 0)
			goto fail;
		timing = readl(p->b->ana + 0x0c);
		if (timing == bias_timing &&
		    readl(p->b->ana + 0x0c) == bias_timing)
			break;
		if (timing != 0x07000000 ||
		    expected[S31_ANA_OBS_TIMING1] != 0x07000000)
			goto fail;
		udelay(1);
	}
	expected[S31_ANA_OBS_TIMING1] = bias_timing;
	if (s31_worker_bias_check(p, expected, true) ||
	    !s31_worker_rf_pwr_match(p, clocks, 0) ||
	    !s31_worker_bias_time(p, 0) ||
	    ktime_compare(ktime_get(), deadline) >= 0)
		goto fail;

	stage = 8;
	expected[S31_ANA_OBS_CFG] = 0xffbd;
	expected[S31_ANA_OBS_TIMING1] = bias_timing;
	writel(0xffbd, conf);
	/* CTRL1 is a command latch. Re-read BIAS reg1 to restore it. */
	if (s31_worker_rf_pwr_read(p, expected, clocks, 0, 0x016a, 1, deadline, NULL) ||
	    expected[S31_ANA_OBS_CTRL1] != bias_latch)
		goto fail;
	return 0;
fail:
	dev_err(p->dev, "modem-worker rf-pwr stage=%u refused sdm=%08x\n", stage, *sdm);
	return -EIO;
}

static const char *s31_worker_rf_final_check(struct s31_prepared_bench *p,
					     const u32 *expected,
					     const u32 *clocks, ktime_t deadline)
{
	const char *fault = s31_worker_rf_read_check(p, expected, clocks, 0, false, false);

	if (!fault && ktime_compare(ktime_get(), deadline) >= 0)
		return "final-deadline";
	return fault;
}

static int s31_worker_rf_final_bbpll(struct s31_prepared_bench *p, u32 *expected,
				     const u32 *clocks, bool observe_reg4)
{
	void __iomem *ana = p->b->ana;
	u32 initial[2] = { p->bbpll_compare_latch[0], p->bbpll_compare_latch[1] };
	struct s31_rf_read_diag reads[2][2] = {};
	struct s31_rf_read_diag reg4_diag = {}, *diag;
	unsigned int i, j, latch, final_ms = s31_worker_rf_final_ms(p);
	u32 reg4 = 0;
	int master = -1;
	const char *fault, *stage = "entry";
	ktime_t deadline;

	deadline = ktime_add_us(ktime_get(), final_ms * 1000);
	if (!s31_worker_bias_time(p, final_ms)) {
		fault = "session-budget";
		goto fail;
	}
	if (p->bbpll_route_attempted) {
		fault = "route-pending";
		goto fail;
	}
	if (p->worker_rf_status_active) {
		fault = "rf-active";
		goto fail;
	}
	fault = s31_worker_rf_final_check(p, expected, clocks, deadline);
	if (fault)
		goto fail;

	stage = "selector-baseline";
	expected[S31_ANA_OBS_CFG] = 0x2d;
	writel(0x2d, ana + S31_ANA_CONF1);
	fault = s31_worker_rf_final_check(p, expected, clocks, deadline);
	if (fault)
		goto fail;

	for (i = 0; i < 2; i++) {
		master = 1 - i;
		latch = master ? S31_ANA_OBS_CTRL1 : S31_ANA_OBS_CTRL0;
		if (!master) {
			stage = "master0-route";
			p->bbpll_route_attempted = true;
			expected[S31_ANA_OBS_ROUTE] = 4 | S31_ANA_BBPLL_ROUTE;
			writel(expected[S31_ANA_OBS_ROUTE], ana + S31_ANA_CONF2);
			fault = s31_worker_rf_final_check(p, expected, clocks, deadline);
			if (fault)
				goto fail;
		}

		expected[S31_ANA_OBS_CFG] = 0xff7d;
		writel(0xff7d, ana + S31_ANA_CONF1);
		if (!master && observe_reg4) {
			stage = "reg4-compare";
			for (j = 0; j < 2; j++) {
				if (s31_worker_rf_pwr_read(p, expected, clocks, 0,
							   S31_ANA_BBPLL_REG4, 0,
							   deadline, &reg4_diag)) {
					dev_err(p->dev, "modem-worker bbpll-reg4 read=%u stage=%s failed=%s\n",
						j, reg4_diag.stage, reg4_diag.fault);
					return -EIO;
				}
				if (j && expected[latch] != reg4) {
					fault = "reg4-inconsistent";
					goto fail;
				}
				reg4 = expected[latch];
			}
		}
		for (j = 0; j < 2; j++) {
			diag = &reads[i][j];
			if (s31_worker_rf_pwr_read(p, expected, clocks, 0,
						   S31_ANA_BBPLL_STATUS, master,
						   deadline, diag))
				goto read_fail;
			/*
			 * Reg8 bits 3:0 may vary between fresh commands. The
			 * full post-command snapshot still verifies the exact
			 * returned latch; do not compare it to an older result.
			 */
			if (!s31_runtime_bbpll_result(expected[latch])) {
				diag->stage = "result";
				diag->fault = "unhealthy-status";
				goto read_fail;
			}
		}
		stage = "selector-restore";
		expected[S31_ANA_OBS_CFG] = 0x2d;
		writel(0x2d, ana + S31_ANA_CONF1);
		fault = s31_worker_rf_final_check(p, expected, clocks, deadline);
		if (fault)
			goto fail;
	}

	stage = "route-restore";
	expected[S31_ANA_OBS_ROUTE] = 4;
	writel(4, ana + S31_ANA_CONF2);
	fault = s31_worker_rf_final_check(p, expected, clocks, deadline);
	if (fault)
		goto fail;

	memcpy(p->held_ana, expected, sizeof(u32) * S31_ANA_OBS_COUNT);
	p->bbpll_compare_latch[0] = expected[S31_ANA_OBS_CTRL0];
	p->bbpll_compare_latch[1] = expected[S31_ANA_OBS_CTRL1];
	p->bbpll_route_attempted = false;
	dev_info(p->dev, "modem-worker rf-final-bbpll generation=%llu initial=%08x/%08x master0=%08x master1=%08x reads=2/2 route=00000004 cfg=0000002d\n",
		 p->runtime->session.lease.live.generation, initial[0], initial[1],
		 p->bbpll_compare_latch[0], p->bbpll_compare_latch[1]);
	for (i = 0; i < 2; i++)
		for (j = 0; j < 2; j++)
			dev_info(p->dev, "modem-worker rf-final-bbpll master=%u read=%u cmd=%08x before=%08x actual=%08x pre/poll/post_us=%lld/%lld/%lld\n",
				 1 - i, j, S31_ANA_BBPLL_STATUS, reads[i][j].before,
				 reads[i][j].actual, reads[i][j].pre_us, reads[i][j].poll_us,
				 reads[i][j].post_us);
	if (observe_reg4)
		dev_info(p->dev, "modem-worker bbpll-reg4 generation=%llu master=0 reads=2 data=%02x\n",
			 p->runtime->session.lease.live.generation,
			 (u32)((reg4 & S31_ANA_RESULT_DATA) >> 16));
	return 0;

read_fail:
	if (observe_reg4 && !master) {
		stage = diag->stage;
		fault = diag->fault;
		goto fail;
	}
	dev_err(p->dev, "modem-worker rf-final-bbpll master=%d read=%u cmd=%08x stage=%s failed=%s before=%08x sampled=%u actual=%08x pre/poll/post_us=%lld/%lld/%lld\n",
		master, j, S31_ANA_BBPLL_STATUS, diag->stage, diag->fault,
		diag->before, diag->sampled, diag->actual,
		diag->pre_us, diag->poll_us, diag->post_us);
	return -EIO;

fail:
	dev_err(p->dev, "modem-worker rf-final-bbpll stage=%s master=%d failed=%s\n",
		stage, master, fault);
	return -EIO;
}

static int s31_worker_bias_run(struct s31_prepared_bench *p, unsigned int cmd)
{
	static const u32 reads[] = {
		0x006a, 0x006a, 0x016a, 0x016a, S31_ANA_BBPLL_STATUS,
	};
	/* Fresh baseline, then verify both bytes twice after each fixed store. */
	static const u32 tests[] = {
		0x006a, 0x006a, 0x016a, 0x016a,
		S31_ANA_WR | 0x0077006a,
		0x006a, 0x006a, 0x016a, 0x016a,
		S31_ANA_WR | 0x0077016a,
		0x006a, 0x006a, 0x016a, 0x016a,
		S31_ANA_BBPLL_STATUS,
	};
	static const u32 bit1_tests[] = {
		0x006a, 0x006a, 0x016a, 0x016a,
		S31_ANA_WR | 0x007f016a,
		0x006a, 0x006a, 0x016a, 0x016a,
		S31_ANA_WR | 0x0077016a,
		0x006a, 0x006a, 0x016a, 0x016a,
		S31_ANA_BBPLL_STATUS,
	};
	static const u32 vendor_tests[] = {
		0x006a, 0x006a, 0x016a, 0x016a,
		S31_ANA_WR | 0x00af006a,
		0x006a, 0x006a, 0x016a, 0x016a,
		S31_ANA_WR | 0x007f016a,
		0x006a, 0x006a, 0x016a, 0x016a,
		S31_ANA_WR | 0x0077016a,
		0x006a, 0x006a, 0x016a, 0x016a,
		S31_ANA_WR | 0x0077006a,
		0x006a, 0x006a, 0x016a, 0x016a,
		S31_ANA_BBPLL_STATUS,
	};
	bool vendor = cmd == S31_PHY_WORKER_BIAS_VENDOR;
	bool rf_pwr = vendor && p->worker_rf_pwr;
	bool control = cmd == S31_PHY_WORKER_BIAS_CTRL;
	bool bit1 = cmd == S31_PHY_WORKER_BIAS_BIT1 || control;
	bool trial = cmd != S31_PHY_WORKER_BIAS_READ;
	bool m0_test = p->worker_bias_m0_test &&
		       (cmd == S31_PHY_WORKER_BIAS_TEST ||
			(cmd == S31_PHY_WORKER_BIAS_BIT1 && p->worker_bias_bit1));
	bool strict = m0_test || vendor;
	bool full_check = bit1 || p->worker_bias_m0_test || p->worker_bias_vendor;
	const u32 *commands = vendor ? vendor_tests : bit1 ? bit1_tests : trial ? tests : reads;
	unsigned int count = vendor ? ARRAY_SIZE(vendor_tests) :
			     bit1 ? ARRAY_SIZE(bit1_tests) :
			     trial ? ARRAY_SIZE(tests) : ARRAY_SIZE(reads);
	u64 margin = trial ? (count + 1) * (S31_BIAS_POLL_US / 1000) :
			     S31_BIAS_MARGIN_MS;
	void __iomem *ana = p->b->ana;
	u32 expected[S31_ANA_OBS_COUNT], status = 0, bb, results[4];
	u32 reg0_data = 0x00770000, reg1_data = 0x00770000;
	u32 rf_clocks[4], sdm = 0, powered_reg4 = 0;
	int observation = 0;
	unsigned int i;

	lockdep_assert_held(&s31_icg_bench_lock);
	if ((p->worker_bias_m0_test || p->worker_bias_vendor) &&
	    (!p->runtime_bbpll_m0 || p->ana_power_expected != 0xc0000000 ||
	     p->worker_bias_m0_store_pending || p->worker_pbus_pending ||
	     p->worker_sw_timing_pending || p->worker_powered_reg4_pending ||
	     p->worker_adc_digital_pending))
		return -EIO;
	memcpy(expected, p->held_ana, sizeof(expected));
	/*
	 * Admission uses the initial exact comparison. The RF vendor command
	 * runs once per hold. Restoration then checks each saved latch as-is.
	 */
	if (p->runtime_bbpll_m0) {
		if ((trial && !strict) ||
		    !s31_runtime_bbpll_result(p->bbpll_compare_latch[0]) ||
		    p->bbpll_compare_latch[0] != p->bbpll_compare_latch[1] ||
		    expected[S31_ANA_OBS_CTRL0] != p->bbpll_compare_latch[0] ||
		    expected[S31_ANA_OBS_CTRL1] != p->bbpll_compare_latch[1])
			return -EIO;
		expected[S31_ANA_OBS_CTRL0] = 0;
	}
	if (!s31_runtime_ana_reference(expected) ||
	    (!full_check && (s31_worker_fe_clock_check(p, &bb, NULL) || bb != 0x3fffffff)))
		return -EIO;

	expected[S31_ANA_OBS_CTRL0] = p->held_ana[S31_ANA_OBS_CTRL0];
	if (s31_worker_bias_check(p, expected, full_check))
		return -EIO;
	if (rf_pwr) {
		for (i = 0; i < ARRAY_SIZE(rf_clocks); i++)
			rf_clocks[i] = readl(p->b->pmu + S31_PMU_CLK_STATE0 + i * sizeof(u32));
		dev_info(p->dev, "modem-worker rf-pwr baseline=%08x clocks=%08x/%08x/%08x/%08x\n",
			 readl(p->b->pmu + S31_RF_PWC), rf_clocks[0],
			 rf_clocks[1], rf_clocks[2], rf_clocks[3]);
		if (!(rf_clocks[0] & S31_RF_BB_I2C) ||
		    !s31_worker_rf_pwr_match(p, rf_clocks, 0))
			return -EOPNOTSUPP;
		margin += s31_worker_rf_window_ms(p) + s31_worker_rf_final_ms(p);
		if (p->worker_pbus_inverse)
			margin += p->worker_pbus_group ? S31_PBUS_GROUP_MS : S31_PBUS_TRIAL_MS;
		if (p->worker_sw_timing)
			margin += S31_SW_TIMING_MS;
	}
	if (!s31_worker_bias_time(p, margin))
		return -ESTALE;

	/* CONF2=4 routes BIAS and BBPLL through master 1. */
	expected[S31_ANA_OBS_CFG] = 0xffbd;
	writel(0xffbd, ana + S31_ANA_CONF1);
	for (i = 0; i < count - rf_pwr; i++) {
		u32 command = control && i == 4 ? S31_ANA_WR | 0x0077016a : commands[i];
		bool write = command & S31_ANA_WR;
		u32 read_data = command == 0x016a ? reg1_data : reg0_data;
		u32 echo_mask = write ? U32_MAX : ~S31_ANA_RESULT_DATA;
		u64 poll_ms = S31_BIAS_POLL_US / 1000;
		u64 post_margin = strict ? (count - i) * poll_ms : 0;
		ktime_t timeout;

		/* Keep a poll interval in reserve for final verification. */
		if (strict || write || (bit1 && p->worker_bias_bit1_attempted))
			poll_ms *= count - i + 1;

		if (rf_pwr) {
			poll_ms += s31_worker_rf_final_ms(p);
			post_margin += s31_worker_rf_final_ms(p);
		}

		/* The next command is the first inverse, after both double reads. */
		if (rf_pwr && i == 14) {
			int ret = -EIO;

			if (s31_worker_bias_time(p, poll_ms + s31_worker_rf_window_ms(p)))
				ret = s31_worker_rf_pwr_probe(p, expected, rf_clocks, &sdm,
							      &observation, &powered_reg4, poll_ms);
			if (ret == S31_PHY_WORKER_MASTER_TERMINAL)
				return ret;
			if (ret) {
				dev_err(p->dev, "modem-worker rf-pwr midpoint verification failed\n");
				return -EIO;
			}
		}

		if (command == S31_ANA_BBPLL_STATUS) {
			if (!s31_worker_bias_time(p, full_check ? poll_ms : 0))
				return -EIO;
			expected[S31_ANA_OBS_CFG] = 0x2d;
			writel(0x2d, ana + S31_ANA_CONF1);
			if (s31_worker_bias_check(p, expected, full_check) ||
			    !s31_worker_bias_time(p, 0))
				return -EIO;
			expected[S31_ANA_OBS_CFG] = 0xff7d;
			writel(0xff7d, ana + S31_ANA_CONF1);
		}

		if (s31_worker_bias_check(p, expected, full_check) ||
		    !s31_worker_bias_time(p, poll_ms)) {
			dev_err(p->dev, "modem-worker bias step=%u pre cmd=%08x latch=%08x refused\n",
				i, command, expected[S31_ANA_OBS_CTRL1]);
			return -EIO;
		}
		if (bit1 && write) {
			/* Keep this set through any unknown completion or failed inverse. */
			p->worker_bias_bit1_attempted = true;
			reg1_data = command & S31_ANA_RESULT_DATA;
		}
		/* Treat any issued store as uncertain until final verification. */
		if (vendor && write) {
			p->worker_bias_bit1_attempted = true;
			if ((command & 0xffff) == 0x006a)
				reg0_data = command & S31_ANA_RESULT_DATA;
			else
				reg1_data = command & S31_ANA_RESULT_DATA;
		}
		if (strict && write)
			p->worker_bias_m0_store_pending = true;
		timeout = ktime_add_us(ktime_get(), S31_BIAS_POLL_US);
		writel(command, ana + 4);
		if (readl_poll_timeout(ana + 4, status, !(status & S31_ANA_BUSY),
				       1, S31_BIAS_POLL_US) ||
		    ktime_compare(ktime_get(), timeout) > 0 ||
		    (status & echo_mask) != command) {
			if (write)
				dev_err(p->dev, "modem-worker analog write command=%08x status=%08x unverified\n",
					command, status);
			else
				dev_err(p->dev, "modem-worker analog read command=%04x status=%08x unverified\n",
					command, status);
			return -EIO;
		}

		expected[S31_ANA_OBS_CTRL1] = status;
		if (s31_worker_bias_check(p, expected, full_check) ||
		    !s31_worker_bias_time(p, post_margin)) {
			dev_err(p->dev, "modem-worker bias step=%u post cmd=%08x status=%08x refused\n",
				i, command, status);
			return -EIO;
		}
		if (trial) {
			if (command != S31_ANA_BBPLL_STATUS &&
			    !write && status != (command | read_data)) {
				dev_err(p->dev, "modem-worker bias-test step=%u status=%08x expected=%08x\n",
					i, status, command | read_data);
				return -EIO;
			}
		} else if (i < ARRAY_SIZE(results)) {
			results[i] = status;
			if ((i == 1 || i == 3) && status != results[i - 1])
				return -EIO;
		}
	}

	if (rf_pwr) {
		if (s31_worker_rf_final_bbpll(p, expected, rf_clocks,
					      p->worker_bbpll_reg4 && !observation &&
					      sdm == S31_RF_SDM_READY))
			return -EIO;
		if (p->worker_adc_digital_pending &&
		    (s31_runtime_verify(p->runtime) ||
		     !s31_worker_rf_pwr_match(p, rf_clocks, 0) ||
		     !s31_worker_adc_sample(p, S31_FE_ADC_BASE) ||
		     s31_worker_rf_read_check(p, expected, rf_clocks, 0, false, false)))
			return -EIO;
		status = expected[S31_ANA_OBS_CTRL1];
	} else {
		if (!s31_runtime_bbpll_result(status) ||
		    ((trial || p->runtime_bbpll_m0) && status != p->held_ana[S31_ANA_OBS_CTRL1])) {
			dev_err(p->dev, "modem-worker bias final BBPLL status=%08x expected=%08x\n",
				status, p->held_ana[S31_ANA_OBS_CTRL1]);
			return -EIO;
		}
		expected[S31_ANA_OBS_CFG] = 0x2d;
		writel(0x2d, ana + S31_ANA_CONF1);
		if (s31_worker_bias_check(p, expected, full_check) || !s31_worker_bias_time(p, 0)) {
			dev_err(p->dev, "modem-worker bias final selector/latch check refused\n");
			return -EIO;
		}

		/* CTRL1 is a command latch. Keep the qualified observation only. */
		p->held_ana[S31_ANA_OBS_CTRL1] = status;
	}
	p->worker_bias_m0_store_pending = false;
	if (vendor) {
		p->worker_bias_bit1_attempted = false;
		if (rf_pwr) {
			dev_info(p->dev, "modem-worker rf-pwr generation=%llu sdm=%08x rf=00000000 ctrl1=%08x clocks=%08x/%08x/%08x/%08x\n",
				 p->runtime->session.lease.live.generation, sdm, status,
				 rf_clocks[0], rf_clocks[1], rf_clocks[2], rf_clocks[3]);
			if (observation || sdm != S31_RF_SDM_READY)
				return -ENODATA;
			if (p->worker_powered_reg4_pending) {
				p->worker_powered_reg4_pending = false;
				dev_info(p->dev, "modem-worker bbpll-reg4-powered generation=%llu master=0 reads=2 data=%02x\n",
					 p->runtime->session.lease.live.generation,
					 (u32)((powered_reg4 & S31_ANA_RESULT_DATA) >> 16));
			}
			if (p->worker_adc_digital) {
				if (!p->worker_adc_digital_pending) {
					dev_info(p->dev, "modem-worker digital ADC skipped data=%02x\n",
						 (u32)((powered_reg4 & S31_ANA_RESULT_DATA) >> 16));
					return -ENODATA;
				}
				p->worker_adc_digital_pending = false;
				dev_info(p->dev, "modem-worker digital ADC verified generation=%llu stores=4 restored=1\n",
					 p->runtime->session.lease.live.generation);
			}
			return S31_PHY_WORKER_RF_PWR_READY;
		}
		dev_info(p->dev, "modem-worker bias-vendor generation=%llu reg0=af,77 reg1=7f,77 ctrl1=%08x\n",
			 p->runtime->session.lease.live.generation, status);
		return 0;
	}
	if (bit1) {
		p->worker_bias_bit1_attempted = false;
		if (control) {
			dev_info(p->dev, "modem-worker bias-control generation=%llu reg0=77 reg1=77,77 ctrl1=%08x\n",
				 p->runtime->session.lease.live.generation, status);
			return 0;
		}
		dev_info(p->dev, "modem-worker bias-bit1 generation=%llu reg0=77 reg1=7f,77 ctrl1=%08x\n",
			 p->runtime->session.lease.live.generation, status);
		return 0;
	}
	if (trial) {
		dev_info(p->dev, "modem-worker bias-test generation=%llu reg0=77 reg1=77 ctrl1=%08x\n",
			 p->runtime->session.lease.live.generation, status);
		return 0;
	}
	dev_info(p->dev, "modem-worker bias-read generation=%llu reg0=%02x reg1=%02x ctrl1=%08x\n",
		 p->runtime->session.lease.live.generation,
		 (results[0] >> 16) & 0xff, (results[2] >> 16) & 0xff, status);
	return 0;
}

static void s31_runtime_expiry_work(struct work_struct *work)
{
	struct s31_prepared_bench *p = container_of(to_delayed_work(work),
						   struct s31_prepared_bench, expiry);
	struct s31_runtime *r = p->runtime;
	u32 sample[S31_ANA_OBS_COUNT], fe[3];
	int ret;

	mutex_lock(&s31_icg_bench_lock);
	if (r->closed || s31_icg_bench_fault || p->worker_master_stores)
		goto out;
	if (p->worker_bias_bit1_attempted || p->worker_bias_m0_store_pending ||
	    p->worker_pbus_pending || p->worker_sw_timing_pending ||
	    p->worker_powered_reg4_pending || p->worker_adc_digital_pending) {
		s31_runtime_latch(p);
		goto out;
	}
	if (p->worker_fe_stage) {
		/* Do not reverse early, while the authorized worker can continue. */
		u64 now = s31_runtime_now_ms(p);

		if (now < r->deadline_ms) {
			if (s31_runtime_verify(r) ||
			    !schedule_delayed_work(&p->expiry,
					msecs_to_jiffies(max_t(u64, 1, r->deadline_ms - now))))
				s31_runtime_latch(p);
			goto out;
		}
		if (s31_worker_clock_pair_restore(p) || s31_worker_fe_clock_restore(p)) {
			s31_runtime_latch(p);
			goto out;
		}
		if (p->worker_clock_seen) {
			u32 clock[5];

			if (s31_worker_clock_sample(p, clock, NULL) ||
			    memcmp(clock, p->worker_clock_saved, sizeof(clock))) {
				s31_runtime_latch(p);
				goto out;
			}
			p->worker_clock_seen = false;
		}
		if (s31_worker_rf_restore(p)) {
			s31_runtime_latch(p);
			goto out;
		}
		if (p->worker_xtal_checked) {
			if (s31_worker_xtal_check(p, NULL)) {
				s31_runtime_latch(p);
				goto out;
			}
			p->worker_xtal_checked = false;
		}
		if (s31_worker_freq_restore(p) || s31_worker_fe_restore(p)) {
			s31_runtime_latch(p);
			goto out;
		}
	}
	if (s31_prepared_ana_sample(p, sample) ||
	    memcmp(sample, p->held_ana, sizeof(sample))) {
		s31_runtime_latch(p);
		goto out;
	}
	if (p->b->fe) {
		if (s31_runtime_fe_sample(p, fe) ||
		    memcmp(fe, p->held_fe, sizeof(fe))) {
			s31_runtime_latch(p);
			goto out;
		}
		s31_runtime_fe_log(p, "expiry", fe);
	}
	/* The only admitted store writes the already verified zero word.
	 * Check it independently of the worker file, even after worker death.
	 */
	if (p->worker_bb_checked &&
	    (s31_runtime_verify(r) || readl(p->sys + 0x18) ||
	     readl(p->sys + 0x18) || s31_runtime_verify(r))) {
		s31_runtime_latch(p);
		goto out;
	}
	ret = s31_runtime_expire(r, p->expiry_generation, s31_runtime_now_ms(p));
	if (ret == -EAGAIN) {
		u64 now = s31_runtime_now_ms(p);
		unsigned long delay = msecs_to_jiffies(max_t(u64, 1, r->deadline_ms > now ?
							      r->deadline_ms - now : 1));

		if (!schedule_delayed_work(&p->expiry, delay))
			s31_runtime_latch(p);
	} else if (ret) {
		s31_runtime_latch(p);
	} else {
		p->worker_bb_checked = false;
		dev_info(p->dev, "modem-runtime restored generation=%llu elapsed_ms=%llu calls=0 sar-checks=%u\n",
			 r->session.lease.live.generation, r->serviced_ms - r->started_ms,
			 p->b->sar_checks);
	}
out:
	mutex_unlock(&s31_icg_bench_lock);
}

static int s31_runtime_clock_arm(void *ctx, __u64 generation, __u64 deadline_ms)
{
	struct s31_prepared_bench *p = ctx;
	u64 now = s31_runtime_now_ms(p);

	p->expiry_generation = generation;
	return schedule_delayed_work(&p->expiry,
		msecs_to_jiffies(max_t(u64, 1, deadline_ms > now ?
				      deadline_ms - now : 1))) ? 0 : -EIO;
}

static int s31_runtime_clock_enable(struct s31_prepared_bench *p)
{
	struct s31_runtime *r = p->runtime;

	if (!r || !s31_handoff_inhibited(p))
		return -EAGAIN;
	p->held_ana = devm_kcalloc(p->dev, S31_ANA_OBS_COUNT, sizeof(u32), GFP_KERNEL);
	if (!p->held_ana)
		return -ENOMEM;
	INIT_DELAYED_WORK(&p->expiry, s31_runtime_expiry_work);
	r->ops.resource.take = s31_prepared_take;
	r->ops.resource.drop = s31_prepared_drop;
	r->ops.resource.verify = s31_prepared_verify;
	r->ops.resource.quiet = s31_runtime_clock_quiet;
	r->ops.grant = s31_runtime_clock_grant;
	r->ops.arm = s31_runtime_clock_arm;
	p->journal.check = s31_runtime_clock_check;
	p->journal.write = s31_prepared_write;
	p->b->runtime_owner = p;
	p->runtime_enabled = true;
	return 0;
}

static int s31_prepared_run(struct device *dev, struct device *claims,
			    struct s31_icg_bench *b,
			    void __iomem *sys, void __iomem *lp)
{
	bool bias_m0 = of_property_present(dev->of_node, S31_RUNTIME_BIAS_M0_DT) ||
		       of_property_present(dev->of_node, S31_RUNTIME_BIAS_M0_TEST_DT) ||
		       of_property_present(dev->of_node, S31_RUNTIME_BIAS_M0_BIT_DT) ||
		       of_property_present(dev->of_node, S31_RUNTIME_BIAS_VENDOR_DT) ||
		       of_property_present(dev->of_node, S31_RUNTIME_RF_PWR_DT);
	struct s31_prepared_bench local = {
		.dev = dev, .b = b, .sys = sys, .lp = lp,
		.runtime_bbpll_m0 = of_property_present(dev->of_node, S31_RUNTIME_BBPLL_M0_DT) ||
				    bias_m0,
		.ana_power_expected = (of_property_present(dev->of_node, S31_RUNTIME_BIAS_REL_DT) ||
				       of_property_present(dev->of_node, S31_RUNTIME_BBPLL_M0_DT) ||
				       bias_m0) ?
				      0xc0000000 : 0x40000000,
		.journal = {
			.expected = { [S31_PREP_CLK0] = S31_CAL_CLK0_BASE },
		},
	};
	struct s31_prepared_bench *p = &local;
	struct s31_cal_ops ops = {
		.ctx = p, .take = s31_prepared_take, .drop = s31_prepared_drop,
		/* Applicable only to this no-call bench, never a general RF predicate. */
		.verify = s31_prepared_verify, .quiet = s31_prepared_verify,
	};
	u32 ana_start[S31_ANA_OBS_COUNT], ana_end[S31_ANA_OBS_COUNT];
	int ret;

	/*
	 * In the owner experiment, never reference the probe stack or
	 * platform device from retained callbacks. Allocate before writes.
	 */
	if (claims != dev) {
		p = devm_kzalloc(claims, sizeof(*p), GFP_KERNEL);
		if (!p)
			return -ENOMEM;
		*p = local;
		p->backend = *b;
		p->b = &p->backend;
		p->dev = claims;
		b = p->b;
		ops.ctx = p;
		dev_set_drvdata(claims, p);
	}
	if (p->ana_power_expected == 0xc0000000) {
		u32 actual = readl(b->pmu + 0x208);

		dev_info(dev, "modem-perif-regi2c expected=%08x actual=%08x\n",
			 p->ana_power_expected, actual);
		if (actual != p->ana_power_expected)
			return -EAGAIN;
	}
	p->pmu_clk = readl(b->pmu + S31_PMU_CLK_STATE0);
	p->pmu_power = readl(b->pmu + S31_PMU_PWR_STATE);
	if (!s31_fe_sar_baseline(b) || !b->xtal_snapshot ||
	    p->pmu_clk & (S31_PMU_ICG_CODE_MASK | S31_PMU_ICG_SWITCH) ||
	    regmap_read(b->hp, S31_HP_MODEM_CTRL0, &p->ctrl) ||
	    regmap_read(b->hp, S31_HP_MODEM_CONF, &p->journal.expected[S31_PREP_PLL]) ||
	    (p->journal.expected[S31_PREP_PLL] & S31_MODEM_CONF_FIELDS) != 0x25 ||
	    regmap_read(b->lp_aon, S31_LP_HP_CLK_CTRL, &p->xtal) ||
	    !s31_prepared_check(&p->journal))
		return -EAGAIN;

	if (claims != dev)
		s31_prepared_lp_log(dev, b, "baseline");

	s31_ana_clock_log(dev, p, "baseline");
	s31_pau_log(dev, p, "baseline");
	if (of_property_present(dev->of_node, S31_HANDOFF_OBSERVE_DT)) {
		ret = s31_handoff_observe(p);
		if (ret)
			return ret;
	}
	if (of_property_present(dev->of_node, S31_RUNTIME_NEGATIVE_DT)) {
		ret = s31_runtime_negative_init(p);
		if (!ret && of_property_present(dev->of_node, S31_HANDOFF_INHIBIT_DT))
			ret = s31_handoff_inhibit(p);
		if (!ret && of_property_present(dev->of_node, S31_RUNTIME_HOLD_DT)) {
			ret = s31_runtime_clock_enable(p);
			p->runtime_ana = !ret &&
				of_property_present(dev->of_node, S31_RUNTIME_ANA_DT);
		}
		return ret;
	}

	p->journal.check = s31_prepared_check;
	p->journal.write = s31_prepared_write;
	ret = s31_prepared_session_start(&p->session, &ops);
	if (ret == -EAGAIN)
		return ret;
	if (ret)
		goto fault;
	dev_info(dev, "modem-prepared held clk0=%08x clk1=%08x dwell=50ms\n",
		 p->journal.expected[S31_PREP_CLK0], p->journal.expected[S31_PREP_CLK1]);
	s31_ana_clock_log(dev, p, "held");
	s31_pau_log(dev, p, "held");
	if (b->ana && s31_prepared_ana_sample(p, ana_start))
		goto fault;
	msleep(50);
	if (b->ana) {
		if (s31_prepared_ana_sample(p, ana_end) ||
		    memcmp(ana_start, ana_end, sizeof(ana_start)))
			goto fault;
		dev_info(dev, "modem-ana-prepared date=%08x ctrl=%08x/%08x cfg=%08x route=%08x arb=%08x burst=%08x timing=%08x/%08x\n",
			 ana_end[S31_ANA_OBS_DATE], ana_end[S31_ANA_OBS_CTRL0],
			 ana_end[S31_ANA_OBS_CTRL1], ana_end[S31_ANA_OBS_CFG],
			 ana_end[S31_ANA_OBS_ROUTE], ana_end[S31_ANA_OBS_ARB],
			 ana_end[S31_ANA_OBS_BURST], ana_end[S31_ANA_OBS_TIMING0],
			 ana_end[S31_ANA_OBS_TIMING1]);
	}
	if (claims != dev)
		s31_prepared_lp_log(dev, b, "held");
	if (s31_prepared_session_stop(&p->session))
		goto fault;

	if (!s31_prepared_session_disposable(&p->session, &p->journal, b->granted) ||
	    !s31_prepared_check(&p->journal))
		goto fault;
	if (claims != dev)
		s31_prepared_lp_log(dev, b, "restored");
	s31_ana_clock_log(dev, p, "restored");
	s31_pau_log(dev, p, "restored");
	dev_info(dev, "modem-prepared restored calls=0 sar-checks=%u\n", b->sar_checks);
	return 0;

fault:
	/* Even an uncertain final IDLE baseline must latch a fault. */
	s31_cal_fault(&p->session.lease);
	s31_icg_bench_fault = true;
	dev_err(dev, "modem-prepared fault prefix=%u attempted=%u verified=%u; retaining clocks\n",
		p->session.lease.prefix, p->journal.attempted, p->journal.verified);
	return -EIO;
}

/*
 * The policy regmaps allow only two words. The optional selector test
 * also writes three exact PMU registers. Named devm resources exclude
 * other Linux claimants of these apertures; this is not a firmware grant.
 * Restrict to the observed inactive selector and known bench baseline.
 */
static int s31_icg_bench_run(struct platform_device *pdev, struct device *claims,
			     struct regmap *hp,
			     void __iomem *pmu, void __iomem *syscon,
			     void __iomem *lpcon, const int *irqs)
{
	struct device *dev = &pdev->dev;
	const struct regmap_config syscfg = {
		.name = "s31-icg-sys",
		.reg_bits = 32, .val_bits = 32, .reg_stride = 4,
		.max_register = 0x0c,
		.readable_reg = s31_icg_sys_reg,
		.writeable_reg = s31_icg_sys_reg,
	};
	const struct regmap_config lpcfg = {
		.name = "s31-icg-lp",
		.reg_bits = 32, .val_bits = 32, .reg_stride = 4,
		.max_register = 0x20,
		.readable_reg = s31_icg_lp_reg,
		.writeable_reg = s31_icg_lp_reg,
	};
	struct s31_icg_bench b = { .hp = hp, .pmu = pmu,
				   .irq = { irqs[0], irqs[1] } };
	const struct s31_icg_io io = {
		.ctx = &b, .owned = s31_icg_bench_owned,
		.read = s31_icg_bench_read, .update = s31_icg_bench_update,
	};
	struct s31_icg_request req[] = {
		{ S31_ICG_SYSCON, S31_ICG_SYS_BITS },
		{ S31_ICG_LPCON, S31_ICG_LP_BITS },
	};
	const u32 baseline[] = { 0, 0 };
	struct s31_icg_lease lease = {};
	u32 sys, lp, active_cfg;
	bool select = of_property_present(dev->of_node, "esp,modem-icg-select-bench");
	bool pll = of_property_present(dev->of_node, "esp,modem-pll-bench");
	int ret;

	b.pau_snapshot = of_property_present(dev->of_node, "esp,modem-pau-snapshot");
	b.sys_bits = S31_ICG_SYS_BITS;
	if (of_property_present(dev->of_node, "esp,modem-cal-clock-bench"))
		b.sys_bits |= S31_ICG_CAL_BITS;
	req[0].bits = b.sys_bits;

	if (pll && !select)
		return -EINVAL;
	if (!of_property_present(dev->of_node, "esp,modem-icg-bench"))
		return select ? -EINVAL : 0;
	/* No live rebind or user-initiated suspend during selector experiment. */
	if (select && system_state != SYSTEM_SCHEDULING)
		return -EBUSY;

	mutex_lock(&s31_icg_bench_lock);
	if (s31_icg_bench_fault) {
		ret = -EIO;
		goto out;
	}

	active_cfg = readl(pmu + S31_PMU_ACTIVE_ICG_MODEM);
	b.active_code = active_cfg;
	dev_info(dev, "modem-icg-selector active_cfg=%08x selected=%u switch=%u\n",
		 active_cfg, (readl(pmu + S31_PMU_CLK_STATE0) >> 21) & 3,
		 !!(readl(pmu + S31_PMU_CLK_STATE0) & S31_PMU_ICG_SWITCH));

	/* The state maps being added must be inactive in the present mode. */
	if ((active_cfg >> 30) != 0 || !s31_icg_bench_policy(&b) ||
	    readl(syscon + 0x30) != 0x02508080 ||
	    readl(lpcon + 0x58) != 0x02508150 ||
	    readl(syscon + 0x04) != 0x00201002 ||
	    readl(syscon + 0x14) != 0 ||
	    readl(lpcon + 0x18) != 4) {
		ret = -EAGAIN;
		goto out;
	}

	b.map[0] = devm_regmap_init_mmio(claims, syscon, &syscfg);
	if (IS_ERR(b.map[0])) {
		ret = PTR_ERR(b.map[0]);
		goto out;
	}
	b.map[1] = devm_regmap_init_mmio(claims, lpcon, &lpcfg);
	if (IS_ERR(b.map[1])) {
		ret = PTR_ERR(b.map[1]);
		goto out;
	}

	ret = s31_sar_prepare(pdev, claims, &b);
	if (ret)
		goto out;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_TIMG_DT)) {
		b.timg0 = esp32s31_wifi_map_snapshot(pdev, claims, "timg0", 0x20580000, 0x100);
		if (IS_ERR(b.timg0)) {
			ret = PTR_ERR(b.timg0);
			goto out;
		}
		b.timg_tee = esp32s31_wifi_map_snapshot(pdev, claims, "timg0-tee-supervisor",
							0x20504200, 4);
		if (IS_ERR(b.timg_tee)) {
			ret = PTR_ERR(b.timg_tee);
			goto out;
		}
		b.timg_pms_self = esp32s31_wifi_map_snapshot(pdev, claims, "timg0-pms-self",
							     0x2058a098, 4);
		if (IS_ERR(b.timg_pms_self)) {
			ret = PTR_ERR(b.timg_pms_self);
			goto out;
		}
		b.timg_pms_timer = esp32s31_wifi_map_snapshot(pdev, claims, "timg0-pms-timer",
							      0x2058a074, 4);
		if (IS_ERR(b.timg_pms_timer)) {
			ret = PTR_ERR(b.timg_pms_timer);
			goto out;
		}
	}

	/* The terminal owner claims the TSENS bank before any lease. */
	if (of_property_present(dev->of_node, S31_RUNTIME_TSENS_MEASURE_DT)) {
		b.tsens = esp32s31_wifi_map_snapshot(pdev, claims, "tsens", 0x20818000, 0x2c);
		if (IS_ERR(b.tsens)) {
			ret = PTR_ERR(b.tsens);
			goto out;
		}
	}

	if (of_property_present(dev->of_node, S31_RUNTIME_POST_CAP_DT)) {
		b.cmd_ram = esp32s31_wifi_map_snapshot(pdev, claims, "phy-command-ram",
						       0x2010fc00, 0xb4);
		if (IS_ERR(b.cmd_ram)) {
			ret = PTR_ERR(b.cmd_ram);
			goto out;
		}
		b.fe_update = esp32s31_wifi_map_snapshot(pdev, claims, "phy-fe-update",
							 0x20100c04, 8);
		if (IS_ERR(b.fe_update)) {
			ret = PTR_ERR(b.fe_update);
			goto out;
		}
	}

	/* Map before acquisition; do not read until the PREPARED policy holds. */
	if (of_property_present(dev->of_node, "esp,modem-prepared-ana-snapshot")) {
		b.ana = esp32s31_wifi_map_snapshot(pdev, claims, "modem-ana",
						   0x2010f800, 0x40);
		if (IS_ERR(b.ana)) {
			ret = PTR_ERR(b.ana);
			goto out;
		}
	}

	if (of_property_present(dev->of_node, S31_HANDOFF_OBSERVE_DT)) {
		b.lp_sys = esp32s31_wifi_map_snapshot(pdev, claims, "lp-system",
						      0x20700000, 0x160);
		if (IS_ERR(b.lp_sys)) {
			ret = PTR_ERR(b.lp_sys);
			goto out;
		}
		b.pau = esp32s31_wifi_map_snapshot(pdev, claims, "pau",
						   0x20341000, 0x400);
		if (IS_ERR(b.pau)) {
			ret = PTR_ERR(b.pau);
			goto out;
		}
		b.lp_pwr = esp32s31_wifi_map_snapshot(pdev, claims, "lp-power",
						      0x20804000, 0xa8);
		if (IS_ERR(b.lp_pwr)) {
			ret = PTR_ERR(b.lp_pwr);
			goto out;
		}
	}

	if (of_property_present(dev->of_node, S31_RUNTIME_FE_DT)) {
		resource_size_t size = of_property_present(dev->of_node, S31_RUNTIME_PBUS_READ_DT) ?
				       0x8a8 : 0x894;

		b.fe = esp32s31_wifi_map_snapshot(pdev, claims, "modem-fe-observe",
						  0x20100000, size);
		if (IS_ERR(b.fe)) {
			ret = PTR_ERR(b.fe);
			goto out;
		}
	}

	if (of_property_present(dev->of_node, S31_RUNTIME_FE_CLOCK_DT)) {
		b.bb80 = esp32s31_wifi_map_snapshot(pdev, claims, "bb-clock-observe",
						    0x20107c80, 4);
		if (IS_ERR(b.bb80)) {
			ret = PTR_ERR(b.bb80);
			goto out;
		}
	}

	if (of_property_present(dev->of_node, S31_RUNTIME_RX_NOISE_DT)) {
		b.rx_noise[0] = esp32s31_wifi_map_snapshot(pdev, claims, "phy-rx-noise-44",
							   S31_RX_NOISE_44_PHYS, 4);
		if (IS_ERR(b.rx_noise[0])) {
			ret = PTR_ERR(b.rx_noise[0]);
			goto out;
		}
		b.rx_noise[1] = esp32s31_wifi_map_snapshot(pdev, claims, "phy-rx-noise-50",
							   S31_RX_NOISE_50_PHYS, 4);
		if (IS_ERR(b.rx_noise[1])) {
			ret = PTR_ERR(b.rx_noise[1]);
			goto out;
		}
	}

	if (of_property_present(dev->of_node, S31_RUNTIME_RX_BOOTSTRAP_DT)) {
		b.rx_agc = esp32s31_wifi_map_snapshot(pdev, claims, "phy-rx-agc",
						      0x20107000, 0x140);
		if (IS_ERR(b.rx_agc)) {
			ret = PTR_ERR(b.rx_agc);
			goto out;
		}
		b.rx_bb_a4 = esp32s31_wifi_map_snapshot(pdev, claims, "phy-rx-bb-a4",
							0x201078a4, 4);
		if (IS_ERR(b.rx_bb_a4)) {
			ret = PTR_ERR(b.rx_bb_a4);
			goto out;
		}
		b.rx_bb = esp32s31_wifi_map_snapshot(pdev, claims, "phy-rx-bb",
						     0x20108004, 0x78);
		if (IS_ERR(b.rx_bb)) {
			ret = PTR_ERR(b.rx_bb);
			goto out;
		}
		b.rx_fe = esp32s31_wifi_map_snapshot(pdev, claims, "phy-rx-fe",
						     0x201008bc, 4);
		if (IS_ERR(b.rx_fe)) {
			ret = PTR_ERR(b.rx_fe);
			goto out;
		}
	}

	/* The prepared dwell needs no transaction on the shared analog master. */
	if (of_property_present(dev->of_node, "esp,modem-persistent-prepared-bench")) {
		ret = s31_prepared_run(dev, claims, &b, syscon, lpcon);
		goto out;
	}

	if (of_property_present(dev->of_node, "esp,modem-ana-read-bench")) {
		b.ana = esp32s31_wifi_map_snapshot(pdev, claims, "modem-ana",
						   0x2010f800, 0x40);
		if (IS_ERR(b.ana)) {
			ret = PTR_ERR(b.ana);
			goto out;
		}
	}

	b.granted = true;
	ret = s31_icg_acquire(&lease, &io, &b, baseline, req, ARRAY_SIZE(req));
	if (ret)
		goto check_fault;

	ret = s31_icg_bench_read(&b, S31_ICG_SYSCON, &sys);
	if (!ret)
		ret = s31_icg_bench_read(&b, S31_ICG_LPCON, &lp);
	if (!ret && (sys != b.sys_bits || lp != S31_ICG_LP_BITS))
		ret = -EIO;
	if (!ret)
		dev_info(dev, "modem-icg-held sys=%08x lp=%08x\n", sys, lp);

	if (!ret && select)
		ret = s31_icg_select_bench(dev, &b, syscon, lpcon);
	if (s31_icg_bench_fault)
		goto check_fault;

	/* Always release after the selector is confirmed restored. */
	if (s31_icg_release(&lease, &b))
		ret = -EIO;

check_fault:
	if (s31_icg_bench_fault || lease.state == S31_ICG_FAULT) {
		s31_icg_bench_fault = true;
		dev_err(dev, "modem-icg-fault: reboot required; journal=%08x/%08x\n",
			lease.added[0], lease.added[1]);
		ret = -EIO;
	} else if (!ret) {
		if (!s31_icg_bench_policy(&b) ||
		    readl(syscon + 0x04) != 0x00201002 ||
		    readl(syscon + 0x14) != 0 || readl(lpcon + 0x18) != 4) {
			s31_icg_bench_fault = true;
			ret = -EIO;
		} else {
			dev_info(dev, "modem-icg-restored sys=00000000 lp=00000000\n");
			ret = s31_sar_read(dev, &b, "restored", false);
			if (!ret && b.adc)
				dev_info(dev, "modem-sar-checks=%u\n", b.sar_checks);
		}
	}
	b.granted = false;
out:
	mutex_unlock(&s31_icg_bench_lock);
	return ret;
}

/*
 * Bench-only observation. Force bits describe programmed policy, not rail
 * telemetry. Require the exact forced-on policy before attempting reads in
 * the modem windows; never switch power, reset or clock state here.
 */
static int esp32s31_wifi_pmu_snapshot(struct platform_device *pdev,
				     struct device *claims,
				     struct regmap *hp, unsigned int ctrl,
				     unsigned int conf, const int *irqs)
{
	struct device *dev = &pdev->dev;
	void __iomem *pmu, *syscon, *lpcon;
	u32 active, pwr, top, main, state, clk0, clk3, sd, ld;
	u32 sc0, sc1, sicg, lc, licg;

	if (!of_property_present(dev->of_node, "esp,modem-pmu-snapshot"))
		return of_property_present(dev->of_node, "esp,modem-icg-bench") ? -EINVAL : 0;

	pmu = esp32s31_wifi_map_snapshot(pdev, claims, "pmu", 0x20704000, 0x400);
	if (IS_ERR(pmu))
		return PTR_ERR(pmu);

	active = readl(pmu + S31_PMU_ACTIVE_POWER);
	pwr = readl(pmu + S31_PMU_MODEM_PWR);
	top = readl(pmu + S31_PMU_MODEM_TOP);
	main = readl(pmu + S31_PMU_MAIN_STATE);
	state = readl(pmu + S31_PMU_PWR_STATE);
	clk0 = readl(pmu + S31_PMU_CLK_STATE0);
	clk3 = readl(pmu + S31_PMU_CLK_STATE3);

	dev_info(dev, "modem-pmu active=%08x pwr=%08x top=%08x main=%08x state=%08x clk0=%08x clk3=%08x\n",
		 active, pwr, top, main, state, clk0, clk3);
	if (!main || main == U32_MAX || !(ctrl & S31_MODEM_BUS_GATE) ||
	    (conf & S31_MODEM_CONF_FIELDS) != 0x25 ||
	    (active & S31_PMU_MODEM_PD) ||
	    (pwr & S31_PMU_FORCE_MASK) != S31_PMU_FORCE_ON ||
	    (top & S31_PMU_FORCE_MASK) != S31_PMU_FORCE_ON) {
		dev_info(dev, "modem-window-snapshot skipped: policy unqualified\n");
		return of_property_present(dev->of_node, "esp,modem-icg-bench") ? -EAGAIN : 0;
	}

	/* Do not map the modem apertures unless the above policy passed. */
	syscon = esp32s31_wifi_map_snapshot(pdev, claims, "modem-syscon",
					    0x20109c00, 0x34);
	if (IS_ERR(syscon))
		return PTR_ERR(syscon);
	lpcon = esp32s31_wifi_map_snapshot(pdev, claims, "modem-lpcon",
					   0x2010f000, 0x5c);
	if (IS_ERR(lpcon))
		return PTR_ERR(lpcon);

	sd = readl(syscon + 0x30);
	ld = readl(lpcon + 0x58);
	dev_info(dev, "modem-window-date sys=%08x lp=%08x\n", sd, ld);
	if (!sd || !ld || sd == U32_MAX || ld == U32_MAX)
		return -EIO;

	sc0 = readl(syscon + 0x04);
	sc1 = readl(syscon + 0x14);
	sicg = readl(syscon + 0x0c);
	lc = readl(lpcon + 0x18);
	licg = readl(lpcon + 0x20);
	if (sc0 != readl(syscon + 0x04) || sc1 != readl(syscon + 0x14) ||
	    sicg != readl(syscon + 0x0c) || lc != readl(lpcon + 0x18) ||
	    licg != readl(lpcon + 0x20) ||
	    active != readl(pmu + S31_PMU_ACTIVE_POWER) ||
	    pwr != readl(pmu + S31_PMU_MODEM_PWR) ||
	    top != readl(pmu + S31_PMU_MODEM_TOP))
		return -EAGAIN;

	dev_info(dev, "modem-window-snapshot clk0=%08x clk1=%08x sys_icg=%08x lp_clk=%08x lp_icg=%08x\n",
		 sc0, sc1, sicg, lc, licg);
	return s31_icg_bench_run(pdev, claims, hp, pmu, syscon, lpcon, irqs);
}

/* Validate the profile before IRQ lookups can program a route. */
static int s31_check_profile(struct device *dev, struct device *claims)
{
	bool bias_m0 = of_property_present(dev->of_node, S31_RUNTIME_BIAS_M0_DT);
	bool bias_m0_test = of_property_present(dev->of_node, S31_RUNTIME_BIAS_M0_TEST_DT);
	bool bias_m0_bit = of_property_present(dev->of_node, S31_RUNTIME_BIAS_M0_BIT_DT);
	bool bias_vendor = of_property_present(dev->of_node, S31_RUNTIME_BIAS_VENDOR_DT);
	bool rf_pwr = of_property_present(dev->of_node, S31_RUNTIME_RF_PWR_DT);

	/* D94-B combines the two qualified RX edges, never implicitly. */
	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_RX_COMBINED_D94_DT) &&
	    (!of_property_present(dev->of_node, S31_RUNTIME_RX_DMA_CAPACITY_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_MAC_RX_FORMAT_D92_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_MAC_RX_BEACON_RELOAD_D93_DT)))
		return -EINVAL;

	/* D93 isolates CTRL bit 27 on the complete D90-C path. */
	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_RX_BEACON_RELOAD_D93_DT) &&
	    (!of_property_present(dev->of_node, S31_RUNTIME_RX_DMA_CAPACITY_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_MAC_RX_FORMAT_D92_DT)))
		return -EINVAL;

	/* D92 changes only the format low byte on the complete D90-C path. */
	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_RX_FORMAT_D92_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_RX_DMA_CAPACITY_DT))
		return -EINVAL;

	/* D88 sampling is unconditional on the complete D78 RX path. */
	if (of_property_present(dev->of_node, S31_RUNTIME_RX_DMA_CAPACITY_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_D78_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_D78_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_D75_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_D75_DT) &&
	    (!of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_D74_DT) ||
	     !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_D73_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_COEX_DT)))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_D74_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_D73_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_D73_DT) &&
	    (!of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_D72_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_COEX_DT)))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_D72_DT) &&
	    (!of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_D71_DT) ||
	     !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_TIMG_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_COEX_DT)))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_D71_DT) &&
	    (!of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_TIMG_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_COEX_DT)))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_TIMG_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_LP_ROOT_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_LP_ROOT_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_LP_ROUTE_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_LP_ROUTE_DT) &&
	    (!of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_PHY_SNAPSHOT_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_COEX_DT)))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_COEX_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_PHY_SNAPSHOT_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_PHY_SNAPSHOT_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_SNIFFER_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_SNIFFER_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_RELEASE_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_RELEASE_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_WINDOW_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_WINDOW_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_TX_ISOLATION_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_TX_ISOLATION_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_ENABLE_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_ENABLE_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_FORMAT_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_FORMAT_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_RELOAD_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_RELOAD_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_STATE_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_STATE_DT) &&
	    (!of_property_present(dev->of_node, S31_RUNTIME_RFPLL_CH7_DT) ||
	     !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_ANALOG_DT)))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_RFPLL_CH7_DT) &&
	    (!of_property_present(dev->of_node, S31_RUNTIME_RFPLL_FREQ_DT) ||
	     !of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_ANALOG_DT)))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_RX_ANALOG_DT) &&
	    (!of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_BASE_DT) ||
	     !of_property_present(dev->of_node, S31_RUNTIME_RX_ANALOG_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_RX_NOISE_DT)))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_ON_BASE_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_RX_SURVEY_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_RX_SURVEY_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_CLOCK_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_CLOCK_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_RESPONSE_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_RESPONSE_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_TX_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_TX_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_POLICY_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_POLICY_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MAC_RX_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MAC_RX_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_RX_DMA_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_RX_DMA_DT) &&
	    (!IS_ENABLED(CONFIG_DMA_GLOBAL_POOL) ||
	     !of_property_present(dev->of_node, S31_RUNTIME_RX_ANALOG_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_RX_NOISE_DT)))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_RX_NOISE_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_RX_ANALOG_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_RX_ANALOG_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_RX_ACTIVE_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_RX_ACTIVE_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_RX_BOOTSTRAP_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_RX_BOOTSTRAP_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_SAR2_XTAL_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_SAR2_XTAL_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_POST_CAP_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_POST_CAP_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_RFPLL_CAP_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_RFPLL_CAP_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_RFPLL_FREQ_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_RFPLL_FREQ_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_RFPLL_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_RFPLL_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_FILTER_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_FILTER_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_RC_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_RC_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_TSENS_MEASURE_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_TSENS_MEASURE_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_TSENS_DAC_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_TSENS_DAC_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_ANALOG_INVENTORY_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_ANALOG_INVENTORY_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_PWDET_FE_PARTIAL_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_PWDET_FE_PARTIAL_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_PWDET_FE_INVENTORY_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_PWDET_FE_INVENTORY_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_MASTER_TERMINAL_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_MASTER_TERMINAL_DT) &&
	    (claims == dev ||
	     !of_property_present(dev->of_node, S31_RUNTIME_ADC_DIGITAL_DT)))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_ADC_DIGITAL_DT) &&
	    (!of_property_present(dev->of_node, S31_RUNTIME_POWERED_REG4_DT) ||
	     IS_ENABLED(CONFIG_DEVMEM) || IS_ENABLED(CONFIG_IIO) ||
	     IS_ENABLED(CONFIG_MODULES) || IS_ENABLED(CONFIG_OF_OVERLAY) ||
	     IS_ENABLED(CONFIG_REMOTEPROC)))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_POWERED_REG4_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_BBPLL_REG4_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_BBPLL_REG4_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_SW_TIMING_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_SW_TIMING_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_PBUS_GROUP_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_PBUS_GROUP_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_PBUS_INVERSE_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_PBUS_INVERSE_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_PBUS_READ_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_PBUS_READ_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_RF_OBSERVE_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_RF_OBSERVE_DT) &&
	    (!rf_pwr || !of_property_present(dev->of_node, S31_RUNTIME_FE_DT)))
		return -EINVAL;

	if ((bias_m0 || bias_m0_test || bias_m0_bit || bias_vendor || rf_pwr) &&
	    (claims == dev || bias_m0 + bias_m0_test + bias_m0_bit + bias_vendor + rf_pwr > 1 ||
	     !of_property_present(dev->of_node, S31_RUNTIME_ANA_DT) ||
	     !of_property_present(dev->of_node, S31_RUNTIME_WORKER_DT) ||
	     !of_property_present(dev->of_node, S31_RUNTIME_CLOCK_PAIR_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_BBPLL_M0_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_BIAS_REL_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_BIAS_READ_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_BIAS_TEST_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_BIAS_BIT1_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_BIAS_CTRL_DT)))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_BBPLL_M0_DT) &&
	    (claims == dev ||
	     !of_property_present(dev->of_node, S31_RUNTIME_ANA_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_FE_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_WORKER_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_BIAS_REL_DT)))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_BIAS_REL_DT) &&
	    (claims == dev ||
	     !of_property_present(dev->of_node, S31_RUNTIME_CLOCK_PAIR_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_BIAS_READ_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_BIAS_TEST_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_BIAS_BIT1_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_BIAS_CTRL_DT)))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_BIAS_READ_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_CLOCK_PAIR_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_CLOCK_PAIR_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_FE_CLOCK_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_FE_CLOCK_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_CLOCK_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_CLOCK_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_PREFIX_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_PREFIX_DT) &&
	    (!of_property_present(dev->of_node, S31_RUNTIME_WORKER_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_WORKER_WRITE_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_WORKER_FE_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_WORKER_FREQ_DT) ||
	     of_property_present(dev->of_node, S31_RUNTIME_WORKER_XTAL_DT)))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_WORKER_XTAL_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_WORKER_FREQ_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_WORKER_FREQ_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_WORKER_FE_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_WORKER_FE_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_WORKER_WRITE_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_WORKER_WRITE_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_WORKER_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_WORKER_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_FE_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_FE_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_ANA_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_ANA_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_HOLD_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_HOLD_DT) &&
	    (!of_property_present(dev->of_node, S31_HANDOFF_INHIBIT_DT) ||
	     IS_ENABLED(CONFIG_OF_OVERLAY)))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_HANDOFF_INHIBIT_DT) &&
	    !of_property_present(dev->of_node, S31_HANDOFF_OBSERVE_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_HANDOFF_OBSERVE_DT) &&
	    !of_property_present(dev->of_node, S31_RUNTIME_NEGATIVE_DT))
		return -EINVAL;

	if (of_property_present(dev->of_node, S31_RUNTIME_NEGATIVE_DT) &&
	    (claims == dev || !IS_ENABLED(CONFIG_RISCV_EXPERIMENTAL_F_ONLY) ||
	     !IS_ENABLED(CONFIG_SMP) || !IS_ENABLED(CONFIG_MMU) ||
	     !IS_ENABLED(CONFIG_PM_SLEEP) || !IS_ENABLED(CONFIG_SYSFS) ||
	     IS_ENABLED(CONFIG_BT) ||
	     IS_ENABLED(CONFIG_REMOTEPROC) || IS_ENABLED(CONFIG_UIO) ||
	     IS_ENABLED(CONFIG_KEXEC) || IS_ENABLED(CONFIG_CPU_IDLE) ||
	     !of_property_present(dev->of_node, "esp,modem-pau-snapshot") ||
	     !of_property_present(dev->of_node, "esp,modem-icg-select-bench") ||
	     !of_property_present(dev->of_node, "esp,modem-hp-clkrst") ||
	     !of_property_present(dev->of_node, "esp,modem-lp-aon-clkrst")))
		return -EINVAL;

	if (of_property_present(dev->of_node, "esp,modem-pau-snapshot") &&
	    !of_property_present(dev->of_node, "esp,modem-prepared-ana-snapshot"))
		return -EINVAL;

	if (of_property_present(dev->of_node, "esp,modem-prepared-ana-snapshot") &&
	    (claims == dev || IS_ENABLED(CONFIG_DEVMEM) || IS_ENABLED(CONFIG_DEBUG_FS) ||
	     !of_property_present(dev->of_node, "esp,modem-persistent-prepared-bench")))
		return -EINVAL;

	if (of_property_present(dev->of_node, "esp,modem-persistent-prepared-bench") &&
	    (system_state != SYSTEM_SCHEDULING || IS_ENABLED(CONFIG_IIO) ||
	     !of_property_present(dev->of_node, "esp,modem-cal-clock-bench") ||
	     !of_property_present(dev->of_node, "esp,modem-xtal-snapshot") ||
	     of_property_present(dev->of_node, "esp,modem-ana-read-bench")))
		return -EINVAL;

	if (of_property_present(dev->of_node, "esp,modem-xtal-snapshot") &&
	    !of_property_present(dev->of_node, "esp,modem-sar-snapshot"))
		return -EINVAL;

	if (of_property_present(dev->of_node, "esp,modem-ana-read-bench") &&
	    !of_property_present(dev->of_node, "esp,modem-cal-clock-bench"))
		return -EINVAL;

	if (of_property_present(dev->of_node, "esp,modem-cal-clock-bench") &&
	    !of_property_present(dev->of_node, "esp,modem-fe-bench"))
		return -EINVAL;

	if (of_property_present(dev->of_node, "esp,modem-fe-bench") &&
	    !of_property_present(dev->of_node, "esp,modem-sar-snapshot"))
		return -EINVAL;

	if (of_property_present(dev->of_node, "esp,modem-sar-snapshot") &&
	    !of_property_present(dev->of_node, "esp,modem-bb-bench"))
		return -EINVAL;

	if (of_property_present(dev->of_node, "esp,modem-bb-bench") &&
	    !of_property_present(dev->of_node, "esp,modem-gate-bench"))
		return -EINVAL;

	if (of_property_present(dev->of_node, "esp,modem-gate-bench") &&
	    (!of_property_present(dev->of_node, "esp,modem-pll-bench") ||
	     !of_property_present(dev->of_node, "esp,modem-icg-bench")))
		return -EINVAL;

	return 0;
}

/* Optional experimental diagnostic; do not touch clocks or reset here. */
static int esp32s31_wifi_clock_snapshot(struct platform_device *pdev,
					struct device *claims,
					const int *irqs)
{
	struct device *dev = &pdev->dev;
	struct device_node *np;
	struct resource res;
	struct regmap *map;
	unsigned int ctrl, conf;
	int ret;

	if (!of_property_present(dev->of_node, "esp,modem-hp-clkrst"))
		return of_property_present(dev->of_node, "esp,modem-icg-bench") ? -EINVAL : 0;

	np = of_parse_phandle(dev->of_node, "esp,modem-hp-clkrst", 0);
	if (!np)
		return -EINVAL;
	if (!of_device_is_compatible(np, "esp,esp32s31-clkrst") ||
	    of_address_to_resource(np, 0, &res) ||
	    res.start != S31_HP_CLKRST_BASE || resource_size(&res) < 0x1e4) {
		of_node_put(np);
		return -EINVAL;
	}
	map = syscon_node_to_regmap(np);
	of_node_put(np);
	if (IS_ERR(map))
		return PTR_ERR(map);

	ret = regmap_read(map, S31_HP_MODEM_CTRL0, &ctrl);
	if (ret)
		return ret;
	ret = regmap_read(map, S31_HP_MODEM_CONF, &conf);
	if (ret)
		return ret;

	dev_info(dev, "modem-clock-snapshot bus=%u conf=0x%02x apb=%u reset=%u source_gate=%u source_sel=%u pll=%u xtal=%u\n",
		 !!(ctrl & S31_MODEM_BUS_GATE), (unsigned int)(conf & S31_MODEM_CONF_FIELDS),
		 !!(conf & BIT(0)), !!(conf & BIT(1)), !!(conf & BIT(2)),
		 !!(conf & BIT(3)), !!(conf & BIT(4)), !!(conf & BIT(5)));
	return esp32s31_wifi_pmu_snapshot(pdev, claims, map, ctrl, conf, irqs);
}

static const struct {
	const char *name;
	u32 source;
} wifi_irqs[] = {
	{ "mac", 120 },
	{ "pwr", 122 },
};

static irqreturn_t esp32s31_wifi_irq(int irq, void *data)
{
	/* Peripheral acknowledgment and deassertion are unverified. */
	return IRQ_NONE;
}

/*
 * Boot-only ROM identity and pointer observation. Keep both mappings
 * read-only and non-executable; no address is exposed to userspace.
 * Recover from ordinary CPU load faults via the exception table.
 */
struct s31_rom_sample {
	u32 offset;
	u32 value;
};

static int s31_rom_read_samples(struct platform_device *pdev, const char *name,
				resource_size_t base, resource_size_t size,
				struct s31_rom_sample *sample, size_t count)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	void __iomem *map;
	u32 value;
	int ret = 0;
	size_t i;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res || res->start != base || resource_size(res) != size)
		return -EINVAL;
	if (!request_mem_region(base, size, dev_name(dev)))
		return -EBUSY;

	map = ioremap_prot(base, size, PAGE_KERNEL_READ);
	if (!map) {
		ret = -ENOMEM;
		goto release;
	}

	for (i = 0; i < count; i++) {
		if (sample[i].offset & 3 || sample[i].offset > size - sizeof(u32)) {
			ret = -EINVAL;
			goto unmap;
		}
		ret = copy_from_kernel_nofault(&sample[i].value,
				(__force const void *)(map + sample[i].offset), sizeof(u32));
		if (ret)
			goto unmap;
	}
	for (i = 0; i < count; i++) {
		ret = copy_from_kernel_nofault(&value,
				(__force const void *)(map + sample[i].offset), sizeof(u32));
		if (ret)
			goto unmap;
		if (value != sample[i].value) {
			ret = -EAGAIN;
			goto unmap;
		}
	}

unmap:
	iounmap(map);
release:
	release_mem_region(base, size);
	return ret;
}

static int s31_rom_snapshot(struct platform_device *pdev, const int *irqs)
{
	struct device *dev = &pdev->dev;
	struct s31_rom_sample rom[] = {
		{ .offset = 0x10 },	/* ROM chip ID */
		{ .offset = 0x14 },	/* ROM ECO */
		{ .offset = 0x40 },	/* ets_get_cpu_frequency */
		{ .offset = 0x584 },	/* abs */
		{ .offset = 0x11f8 },	/* phy_param_addr */
		{ .offset = 0x11fc },	/* phy_get_romfuncs */
	};
	struct s31_rom_sample state[] = {
		{ .offset = 0xc3c },	/* rom_phyFuns */
		{ .offset = 0xc40 },	/* phy_param_rom */
	};
	bool masked;
	int ret, i;

	if (!of_property_present(dev->of_node, "esp,modem-rom-snapshot"))
		return 0;
	if (system_state != SYSTEM_SCHEDULING ||
	    !of_property_present(dev->of_node, "esp,modem-xtal-snapshot"))
		return -EINVAL;

	mutex_lock(&s31_icg_bench_lock);
	if (s31_icg_bench_fault) {
		ret = -EIO;
		goto out;
	}
	for (i = 0; i < 2; i++) {
		ret = irq_get_irqchip_state(irqs[i], IRQCHIP_STATE_MASKED, &masked);
		if (ret || !masked) {
			ret = ret ?: -EIO;
			goto out;
		}
	}

	ret = s31_rom_read_samples(pdev, "rom-entry", 0x2f800000, 0x2000,
				   rom, ARRAY_SIZE(rom));
	if (ret)
		goto out;
	dev_info(dev, "modem-rom identity chip=%08x eco=%08x\n",
		 rom[0].value, rom[1].value);
	dev_info(dev, "modem-rom entry ticks=%08x abs=%08x param=%08x funcs=%08x\n",
		 rom[2].value, rom[3].value, rom[4].value, rom[5].value);
	for (i = 2; i < ARRAY_SIZE(rom); i++) {
		if (!rom[i].value || rom[i].value == U32_MAX) {
			ret = -EIO;
			goto out;
		}
	}

	ret = s31_rom_read_samples(pdev, "rom-state", 0x2f07f000, 0x1000,
				   state, ARRAY_SIZE(state));
	if (ret)
		goto out;
	dev_info(dev, "modem-rom state funcs=%08x param=%08x\n",
		 state[0].value, state[1].value);

	for (i = 0; i < 2; i++) {
		ret = irq_get_irqchip_state(irqs[i], IRQCHIP_STATE_MASKED, &masked);
		if (ret || !masked) {
			ret = ret ?: -EIO;
			goto out;
		}
	}
	dev_info(dev, "modem-rom snapshot complete; no execution\n");
out:
	mutex_unlock(&s31_icg_bench_lock);
	return ret;
}

static int esp32s31_wifi_irq_probe_inner(struct platform_device *pdev,
					 struct device *claims)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	irq_hw_number_t slots[ARRAY_SIZE(wifi_irqs)];
	int irqs[ARRAY_SIZE(wifi_irqs)];
	struct of_phandle_args spec;
	int i, index, ret;
	bool valid;

	if (!np || of_irq_count(np) != ARRAY_SIZE(wifi_irqs) ||
	    of_property_count_strings(np, "interrupt-names") != ARRAY_SIZE(wifi_irqs))
		return dev_err_probe(dev, -EINVAL, "expected MAC and PWR interrupts\n");

	ret = s31_check_profile(dev, claims);
	if (ret)
		return dev_err_probe(dev, ret, "invalid modem profile\n");

	/* Check both specifiers before a name lookup can allocate a route. */
	for (i = 0; i < ARRAY_SIZE(wifi_irqs); i++) {
		index = of_property_match_string(np, "interrupt-names", wifi_irqs[i].name);
		if (index < 0 || of_irq_parse_one(np, index, &spec))
			return dev_err_probe(dev, -EINVAL, "invalid %s interrupt\n",
					     wifi_irqs[i].name);
		valid = of_device_is_compatible(spec.np, "esp,esp32s31-intmtx") &&
			spec.args_count == 2 && spec.args[0] == wifi_irqs[i].source &&
			spec.args[1] == IRQ_TYPE_LEVEL_HIGH;
		of_node_put(spec.np);
		if (!valid)
			return dev_err_probe(dev, -EINVAL, "invalid %s interrupt route\n",
					     wifi_irqs[i].name);
	}

	for (i = 0; i < ARRAY_SIZE(wifi_irqs); i++) {
		irqs[i] = platform_get_irq_byname(pdev, wifi_irqs[i].name);
		if (irqs[i] < 0)
			return irqs[i];
		if (irq_get_trigger_type(irqs[i]) != IRQ_TYPE_LEVEL_HIGH)
			return dev_err_probe(dev, -EINVAL, "%s IRQ must be level-high\n",
					     wifi_irqs[i].name);
	}
	if (irqs[0] == irqs[1])
		return dev_err_probe(dev, -EINVAL, "MAC and PWR share a Linux IRQ\n");

	/*
	 * Never start either line. Physical masking before route allocation
	 * is a separate irqchip prerequisite; leave the DT node disabled
	 * until that is qualified. Devres frees and synchronizes installed
	 * actions on failure or unbind, not the OF IRQ-domain mappings.
	 */
	for (i = 0; i < ARRAY_SIZE(wifi_irqs); i++) {
		ret = devm_request_irq(claims, irqs[i], esp32s31_wifi_irq,
				       IRQF_NO_AUTOEN | IRQF_TRIGGER_HIGH,
				       dev_name(claims), claims == dev ? (void *)pdev : claims);
		if (ret)
			return dev_err_probe(dev, ret, "cannot reserve %s IRQ\n",
					     wifi_irqs[i].name);
	}

	for (i = 0; i < ARRAY_SIZE(wifi_irqs); i++) {
		struct irq_data *d = irq_get_irq_data(irqs[i]);
		bool masked = false;

		if (!d || d->hwirq != wifi_irqs[i].source || !d->parent_data)
			return dev_err_probe(dev, -EINVAL, "invalid %s IRQ mapping\n",
					     wifi_irqs[i].name);
		slots[i] = d->parent_data->hwirq;
		ret = irq_get_irqchip_state(irqs[i], IRQCHIP_STATE_MASKED, &masked);
		if (ret || !masked)
			return dev_err_probe(dev, ret ?: -EIO,
					     "%s source=%u virq=%d slot=%lu physical_masked=%s\n",
					     wifi_irqs[i].name, wifi_irqs[i].source,
					     irqs[i], slots[i], ret ? "unknown" : "0");
	}
	if (slots[0] == slots[1])
		return dev_err_probe(dev, -EINVAL, "MAC and PWR share slot %lu\n", slots[0]);

	for (i = 0; i < ARRAY_SIZE(wifi_irqs); i++)
		dev_info(dev, "%s source=%u virq=%d slot=%lu physical_masked=1\n",
			 wifi_irqs[i].name, wifi_irqs[i].source, irqs[i], slots[i]);

	/* In the owner experiment, finish ROM observation before any writes. */
	if (claims != dev) {
		ret = s31_rom_snapshot(pdev, irqs);
		if (ret)
			return dev_err_probe(dev, ret, "cannot read ROM snapshot\n");
	}
	ret = esp32s31_wifi_clock_snapshot(pdev, claims, irqs);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read modem clock snapshot\n");

	if (claims == dev) {
		ret = s31_rom_snapshot(pdev, irqs);
		if (ret)
			return dev_err_probe(dev, ret, "cannot read ROM snapshot\n");
	}

	return 0;
}

/*
 * The opt-in owner is a separate, driverless root device. Its devres are
 * not released by failure or removal of the platform driver's binding.
 * The early static DT, built-in code and permanent syscon/IRQ providers
 * are prerequisites of this experiment, not a general hotplug contract.
 * No RF execution or runtime acquisition is admitted by this patch.
 */
static int s31_owner_pm_event(struct notifier_block *nb, unsigned long event,
			      void *unused)
{
	switch (event) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
		return NOTIFY_BAD;
	default:
		return NOTIFY_DONE;
	}
}

static struct notifier_block s31_owner_pm_nb = {
	.notifier_call = s31_owner_pm_event,
};

/*
 * Registration alone cannot stop a sleep transition whose PREPARE
 * notifiers already ran. Refuse rather than wait under the probe lock.
 * The direct mutex reference is confined to the built-in experiment.
 */
static int s31_owner_register_pm(void)
{
#if defined(CONFIG_PM_SLEEP) && IS_BUILTIN(CONFIG_ESP32S31_WIFI_IRQ)
	int ret;

	if (!mutex_trylock(&system_transition_mutex))
		return -EBUSY;
	ret = register_pm_notifier(&s31_owner_pm_nb);
	mutex_unlock(&system_transition_mutex);
	return ret;
#else
	return register_pm_notifier(&s31_owner_pm_nb);
#endif
}

static struct miscdevice s31_worker_misc;

static void s31_owner_detach(struct platform_device *pdev)
{
	struct device *claims = s31_owner_dev;
	struct s31_prepared_bench *p;

	lockdep_assert_held(&s31_owner_lock);
	if (!claims || s31_owner_bound != pdev)
		return;
	s31_owner_bound = NULL;
	mutex_lock(&s31_icg_bench_lock);
	p = dev_get_drvdata(claims);
	s31_worker_backend = NULL;
	if (p && (p->worker_master_stores || p->worker_pbus_pending ||
		  p->worker_sw_timing_pending || p->worker_powered_reg4_pending ||
		  p->worker_adc_digital_pending)) {
		s31_runtime_latch(p);
	} else if (p && p->runtime) {
		if (s31_runtime_detach(p->runtime))
			s31_icg_bench_fault = true;
	} else if (p && !s31_prepared_session_disposable(&p->session, &p->journal,
							 p->backend.granted)) {
		s31_cal_fault(&p->session.lease);
		s31_icg_bench_fault = true;
	}
	if (p && p->handoff_stage && !s31_icg_bench_fault)
		s31_handoff_restore(p);
	if (s31_icg_bench_fault) {
		mutex_unlock(&s31_icg_bench_lock);
		if (s31_worker_registered) {
			misc_deregister(&s31_worker_misc);
			s31_worker_registered = false;
		}
		if (p && p->runtime_enabled)
			cancel_delayed_work_sync(&p->expiry);
		dev_err(claims, "prepared owner quarantined; resources pinned until reboot\n");
		return;
	}
	/* Only the verified IDLE or pre-write refusal paths get here. */
	dev_set_drvdata(claims, NULL);
	mutex_unlock(&s31_icg_bench_lock);
	if (s31_worker_registered) {
		misc_deregister(&s31_worker_misc);
		s31_worker_registered = false;
	}
	if (p && p->runtime_enabled)
		cancel_delayed_work_sync(&p->expiry);
	devres_release_group(claims, claims);
	root_device_unregister(claims);
	s31_owner_dev = NULL;
	unregister_pm_notifier(&s31_owner_pm_nb);
}

static bool s31_owner_disposable(struct s31_prepared_bench *p)
{
	if (p->worker_master_stores || (p->runtime && p->runtime->closed))
		return false;
	return s31_prepared_session_disposable(p->runtime ? &p->runtime->session : &p->session,
					       &p->journal, p->b->granted);
}

/*
 * A fixed, read-only snapshot of a verified IDLE owner. No user-supplied
 * addresses, no clock changes, no grant or RF-quiescence claim.
 * The devres group removes the attribute before freeing the backend.
 */
static ssize_t runtime_audit_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct s31_prepared_bench *p;
	struct s31_lp_sample sample;
	ssize_t ret = -EAGAIN;

	mutex_lock(&s31_icg_bench_lock);
	p = dev_get_drvdata(dev);
	if (system_state != SYSTEM_RUNNING || !p ||
	    !s31_owner_disposable(p) ||
	    !s31_prepared_check_hw(&p->journal) ||
	    s31_prepared_lp_sample(&p->backend, &sample) ||
	    !s31_prepared_check_hw(&p->journal))
		goto out;

	ret = sysfs_emit(buf,
			 "idle_baseline=1 lp_pwr0=%08x lp_wakeup=%08x lp_ctrl=%08x lp_waiti=%u lp_stall_ready=%u lp_force_stall=%u lp_clk_force=%u devmem=%u\n",
			 sample.pwr0, sample.wakeup, sample.cpu_ctrl,
			 !!(sample.pwr0 & S31_LP_CPU_WAITI_RDY),
			 !!(sample.pwr0 & S31_LP_CPU_STALL_RDY),
			 !!(sample.pwr0 & S31_LP_CPU_FORCE_STALL),
			 !!(sample.cpu_ctrl & S31_LP_CPU_CLK_FORCE),
			 IS_ENABLED(CONFIG_DEVMEM));
out:
	mutex_unlock(&s31_icg_bench_lock);
	return ret;
}
static DEVICE_ATTR_ADMIN_RO(runtime_audit);

/*
 * IDLE telemetry only. Never dereference b->ana here. In particular,
 * root enable alone does not establish a safe analog MMIO aperture.
 */
static ssize_t analog_clock_audit_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct s31_prepared_bench *p;
	struct s31_ana_clock_sample v;
	ssize_t ret = -EAGAIN;

	mutex_lock(&s31_icg_bench_lock);
	p = dev_get_drvdata(dev);
	if (system_state != SYSTEM_RUNNING || !p ||
	    !s31_owner_disposable(p) ||
	    s31_ana_clock_observe(p, &v))
		goto out;
	ret = sysfs_emit(buf,
			 "idle_baseline=1 hp_ctrl=%08x hp=%08x sys=%08x sys_map=%08x lp=%08x lp_force=%08x lp_map=%08x lp_reset=%08x ana_power=%08x state=%08x pll_state=%08x analog_mmio=not_qualified\n",
			 v.hp_ctrl, v.hp, v.sys, v.sys_map, v.lp, v.lp_force,
			 v.lp_map, v.lp_reset, v.ana_power, v.state, v.pll_state);
out:
	mutex_unlock(&s31_icg_bench_lock);
	return ret;
}
static DEVICE_ATTR_ADMIN_RO(analog_clock_audit);

/* Control-plane telemetry; no PAU or LP_SYS MMIO access is permitted. */
static ssize_t pau_audit_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct s31_prepared_bench *p;
	struct s31_pau_sample v;
	ssize_t ret = -EAGAIN;

	mutex_lock(&s31_icg_bench_lock);
	p = dev_get_drvdata(dev);
	if (system_state != SYSTEM_RUNNING || !p ||
	    !s31_owner_disposable(p) ||
	    s31_pau_observe(p, &v))
		goto out;
	ret = sysfs_emit(buf,
			 "idle_baseline=1 ctrl=%08x active=%08x modem=%08x sleep=%08x state=%08x clock_en=%u reset_en=%u transition_en=%u backup_state=%u pau_exclusion=not_established link_head=not_observed\n",
			 v.ctrl, v.active, v.modem, v.sleep, v.state,
			 !!(v.ctrl & S31_REGDMA_CLK_EN), !!(v.ctrl & S31_REGDMA_RST_EN),
			 s31_pau_transition_enabled(&v),
			 (unsigned int)FIELD_GET(S31_PMU_BACKUP_STATE, v.state));
out:
	mutex_unlock(&s31_icg_bench_lock);
	return ret;
}
static DEVICE_ATTR_ADMIN_RO(pau_audit);

/*
 * Isolated comparison, no worker or BIAS operations. Only the documented
 * BBPLL route bit may change. CTRL0/1 are read-result latches, never replay
 * an old word to "restore" them. Pin the owner on any uncertain transition.
 */
static bool s31_bbpll_compare_time(struct s31_prepared_bench *p, u64 margin)
{
	u64 now = s31_runtime_now_ms(p);

	return now < p->runtime->deadline_ms &&
	       p->runtime->deadline_ms - now > margin;
}

static bool s31_bbpll_compare_check(struct s31_prepared_bench *p,
				    const u32 *expected, u64 margin)
{
	u32 sample[S31_ANA_OBS_COUNT];
	unsigned int i;

	if (!s31_bbpll_compare_time(p, margin) ||
	    s31_prepared_ana_sample(p, sample) ||
	    !s31_bbpll_compare_time(p, margin)) {
		dev_err(p->dev, "modem-bbpll-compare grant/sample/deadline refused route=%08x cfg=%08x margin=%llu\n",
			expected[S31_ANA_OBS_ROUTE], expected[S31_ANA_OBS_CFG],
			margin);
		return false;
	}

	/* The selector changes this RO status bit on either BBPLL route. */
	if (expected[S31_ANA_OBS_CFG] == 0xff7d &&
	    (expected[S31_ANA_OBS_ROUTE] == 4 ||
	     expected[S31_ANA_OBS_ROUTE] == (4 | S31_ANA_BBPLL_ROUTE)))
		sample[S31_ANA_OBS_TIMING1] &= ~BIT(24);

	for (i = 0; i < ARRAY_SIZE(sample); i++) {
		if (sample[i] != expected[i]) {
			dev_err(p->dev, "modem-bbpll-compare mismatch index=%u got=%08x expected=%08x route=%08x cfg=%08x\n",
				i, sample[i], expected[i],
				expected[S31_ANA_OBS_ROUTE], expected[S31_ANA_OBS_CFG]);
			return false;
		}
	}
	return true;
}

static int s31_runtime_bbpll_compare(struct s31_prepared_bench *p)
{
	void __iomem *ana = p->b->ana;
	u32 expected[S31_ANA_OBS_COUNT], baseline[S31_ANA_OBS_COUNT];
	u32 result[2] = { 0, 0 }, status;
	unsigned int i, j, master, latch;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (!p->runtime_bbpll_m0 || p->ana_power_expected != 0xc0000000 ||
	    p->bbpll_route_attempted)
		return -EIO;

	memcpy(expected, p->held_ana, sizeof(expected));
	memcpy(baseline, expected, sizeof(baseline));
	if (baseline[S31_ANA_OBS_CTRL0] != p->bbpll_compare_latch[0] ||
	    baseline[S31_ANA_OBS_CTRL1] != p->bbpll_compare_latch[1])
		return -EIO;
	baseline[S31_ANA_OBS_CTRL0] = 0;
	baseline[S31_ANA_OBS_CTRL1] = 0;
	if (!s31_runtime_ana_reference(baseline))
		return -EIO;

	for (i = 0; i < 2; i++) {
		master = 1 - i;
		latch = master ? S31_ANA_OBS_CTRL1 : S31_ANA_OBS_CTRL0;
		if (!s31_bbpll_compare_check(p, expected, 50))
			return -EIO;

		if (!master) {
			p->bbpll_route_attempted = true;
			expected[S31_ANA_OBS_ROUTE] = 4 | S31_ANA_BBPLL_ROUTE;
			writel(expected[S31_ANA_OBS_ROUTE], ana + S31_ANA_CONF2);
			if (!s31_bbpll_compare_check(p, expected, 30))
				return -EIO;
		}

		expected[S31_ANA_OBS_CFG] = 0xff7d;
		writel(expected[S31_ANA_OBS_CFG], ana + S31_ANA_CONF1);
		for (j = 0; j < 2; j++) {
			if (!s31_bbpll_compare_check(p, expected, 10))
				return -EIO;

			/* Fixed read of BBPLL reg8, WR and reserved bit26 clear. */
			writel(S31_ANA_BBPLL_STATUS, ana + master * 4);
			if (readl_poll_timeout(ana + master * 4, status,
					       !(status & S31_ANA_BUSY), 1, 10000) ||
			    !s31_runtime_bbpll_result(status)) {
				dev_err(p->dev, "modem-bbpll-compare master=%u read=%u invalid completion status=%08x\n",
					master, j, status);
				return -EIO;
			}
			expected[latch] = status;
			if (!s31_bbpll_compare_check(p, expected, 0))
				return -EIO;
			if (j && result[master] != status) {
				dev_err(p->dev, "modem-bbpll-compare master=%u inconsistent reads=%08x/%08x\n",
					master, result[master], status);
				return -EIO;
			}
			result[master] = status;
		}
		if (!s31_bbpll_compare_check(p, expected, 0))
			return -EIO;
		expected[S31_ANA_OBS_CFG] = 0x2d;
		writel(0x2d, ana + S31_ANA_CONF1);
		if (!s31_bbpll_compare_check(p, expected, 0))
			return -EIO;
	}

	/* Restore the route only under the verified live grant and idle state. */
	expected[S31_ANA_OBS_ROUTE] = 4;
	writel(4, ana + S31_ANA_CONF2);
	if (!s31_bbpll_compare_check(p, expected, 0))
		return -EIO;
	p->bbpll_route_attempted = false;
	if (result[0] != result[1]) {
		dev_err(p->dev, "modem-bbpll-compare master mismatch=%08x/%08x\n",
			result[0], result[1]);
		return -EIO;
	}

	/* Only the two qualified read-result latches differ from baseline. */
	memcpy(p->held_ana, expected, sizeof(expected));
	p->bbpll_compare_latch[0] = result[0];
	p->bbpll_compare_latch[1] = result[1];
	dev_info(p->dev, "modem-runtime-bbpll-compare generation=%llu master0=%08x master1=%08x route=00000004 cfg=0000002d\n",
		 p->runtime->session.lease.live.generation, result[0], result[1]);
	return 0;
}

static int s31_start_hold_locked(struct s31_prepared_bench *p)
{
	int ret = -ENODEV;

	lockdep_assert_held(&s31_icg_bench_lock);
	if (system_state == SYSTEM_RUNNING && p && p->runtime && !p->runtime->closed &&
	    !p->worker_master_stores) {
		unsigned int dwell_ms = S31_RUNTIME_DWELL_MS;

		if (p->worker_mac_clock)
			dwell_ms = s31_worker_mac_clock_dwell_ms(p);
		else if (p->worker_mac_response)
			dwell_ms = S31_RUNTIME_MAC_RESPONSE_DWELL_MS;
		else if (p->worker_mac_tx)
			dwell_ms = S31_RUNTIME_MAC_TX_DWELL_MS;
		else if (p->worker_mac_policy)
			dwell_ms = S31_RUNTIME_MAC_POLICY_DWELL_MS;
		else if (p->worker_mac_rx)
			dwell_ms = S31_RUNTIME_MAC_RX_DWELL_MS;
		else if (p->worker_rx_analog)
			dwell_ms = S31_RUNTIME_RX_ANALOG_DWELL_MS;
		else if (p->worker_rx_active)
			dwell_ms = S31_RUNTIME_RX_ACTIVE_DWELL_MS;
		else if (p->worker_rx_bootstrap)
			dwell_ms = S31_RUNTIME_RX_BOOTSTRAP_DWELL_MS;
		else if (p->worker_sar2_xtal)
			dwell_ms = S31_RUNTIME_SAR2_XTAL_DWELL_MS;
		else if (p->worker_post_cap)
			dwell_ms = S31_RUNTIME_POST_CAP_DWELL_MS;
		else if (p->worker_rfpll_freq)
			dwell_ms = S31_RUNTIME_RFPLL_FREQ_DWELL_MS;
		else if (p->worker_rfpll)
			dwell_ms = S31_RUNTIME_RFPLL_DWELL_MS;
		else if (p->worker_filter)
			dwell_ms = S31_RUNTIME_FILTER_DWELL_MS;
		else if (p->worker_rc)
			dwell_ms = S31_RUNTIME_RC_DWELL_MS;
		else if (p->b->tsens)
			dwell_ms = S31_RUNTIME_TSENS_MEASURE_DWELL_MS;
		else if (p->worker_tsens_dac)
			dwell_ms = S31_RUNTIME_TSENS_DAC_DWELL_MS;
		else if (p->worker_pwdet_fe_partial)
			dwell_ms = S31_RUNTIME_PWDET_FE_PARTIAL_DWELL_MS;
		else if (p->worker_sw_timing)
			dwell_ms = S31_RUNTIME_SW_TIMING_DWELL_MS;
		else if (p->worker_pbus_group)
			dwell_ms = S31_RUNTIME_PBUS_GROUP_DWELL_MS;
		else if (p->worker_pbus_inverse)
			dwell_ms = S31_RUNTIME_PBUS_DWELL_MS;

		ret = s31_runtime_start(p->runtime, dwell_ms);
		if (!ret && p->runtime_enabled) {
			if (s31_prepared_ana_sample(p, p->held_ana) ||
			    (p->runtime_ana && (p->runtime_bbpll_m0 ?
					       s31_runtime_bbpll_compare(p) :
					       s31_runtime_bbpll(p))) ||
			    (p->b->fe && s31_runtime_fe_sample(p, p->held_fe))) {
				s31_runtime_latch(p);
				ret = -EIO;
			} else {
				if (p->b->fe)
					s31_runtime_fe_log(p, "held", p->held_fe);
				dev_info(p->dev, "modem-runtime held generation=%llu dwell=%ums calls=0\n",
					 p->runtime->session.lease.live.generation, dwell_ms);
			}
		}
		if (p->runtime_enabled && p->runtime->session.lease.phase == S31_CAL_QUARANTINED)
			s31_runtime_latch(p);
		p->last_start = ret;
	}
	return ret;
}

static ssize_t hold_once_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	int ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if ((count != 1 && count != 2) || buf[0] != '1' || (count == 2 && buf[1] != '\n'))
		return -EINVAL;

	mutex_lock(&s31_icg_bench_lock);
	ret = s31_worker_owner ? -EBUSY : s31_start_hold_locked(dev_get_drvdata(dev));
	mutex_unlock(&s31_icg_bench_lock);
	if (ret)
		return ret;
	return count;
}
static DEVICE_ATTR_WO(hold_once);

/*
 * A single file owner, bound to its opening thread group and one
 * PREPARED generation. No mmap, arbitrary register offset,
 * vendor ticket or ability to extend the expiry. The kernel alone
 * performs the previously qualified clock/analog operations.
 */
static int s31_worker_open(struct inode *inode, struct file *file)
{
	struct s31_phy_worker *w;
	struct s31_prepared_bench *p;
	int ret = -ENODEV;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	w = kzalloc(sizeof(*w), GFP_KERNEL);
	if (!w)
		return -ENOMEM;
	w->tgid = get_task_pid(current, PIDTYPE_TGID);
	mutex_lock(&s31_icg_bench_lock);
	p = s31_worker_backend;
	if (system_state == SYSTEM_RUNNING && p && !p->runtime->closed) {
		if (s31_icg_bench_fault) {
			ret = -EIO;
		} else if (s31_worker_owner || !s31_runtime_idle(p->runtime)) {
			ret = -EBUSY;
		} else {
			s31_worker_owner = w;
			file->private_data = w;
			ret = 0;
		}
	}
	mutex_unlock(&s31_icg_bench_lock);
	if (ret) {
		put_pid(w->tgid);
		kfree(w);
	}
	return ret ?: nonseekable_open(inode, file);
}

static int s31_worker_release(struct inode *inode, struct file *file)
{
	struct s31_phy_worker *w = file->private_data;

	mutex_lock(&s31_icg_bench_lock);
	if (s31_worker_owner == w)
		s31_worker_owner = NULL;
	mutex_unlock(&s31_icg_bench_lock);
	/* The fixed zero store cannot leave vendor work in flight.
	 * The independent owner services the original expiry as usual.
	 */
	put_pid(w->tgid);
	kfree(w);
	return 0;
}

static long s31_worker_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct s31_phy_worker *w = file->private_data;
	struct s31_prepared_bench *p;
	struct s31_runtime *r;
	u32 value = 0, requested = 0;
	long ret = -ENODEV;

	if (!capable(CAP_SYS_RAWIO) || task_tgid(current) != w->tgid)
		return -EPERM;
	if ((cmd == S31_PHY_WORKER_CLEAR_BB || cmd == S31_PHY_WORKER_FORCE_FE ||
	     cmd == S31_PHY_WORKER_SET_XTAL || cmd == S31_PHY_WORKER_SET_RF) &&
	    copy_from_user(&requested, (void __user *)arg, sizeof(requested)))
		return -EFAULT;
	mutex_lock(&s31_icg_bench_lock);
	p = s31_worker_backend;
	if (!p || s31_worker_owner != w || system_state != SYSTEM_RUNNING)
		goto out;
	r = p->runtime;
	if (r->closed)
		goto out;
	if (s31_icg_bench_fault) {
		ret = -EIO;
		goto out;
	}
	switch (cmd) {
	case S31_PHY_WORKER_START:
		if (w->started) {
			ret = -EALREADY;
			break;
		}
		ret = s31_start_hold_locked(p);
		if (!ret) {
			w->started = true;
			w->generation = r->session.lease.live.generation;
		}
		break;
	case S31_PHY_WORKER_READ_BB:
		ret = -ESTALE;
		if (!w->started || r->session.lease.phase != S31_CAL_PREPARED ||
		    r->session.lease.live.generation != w->generation ||
		    s31_runtime_now_ms(p) >= r->deadline_ms)
			break;
		ret = -EIO;
		if (s31_runtime_verify(r))
			goto fault;
		value = readl(p->sys + 0x18);
		if (value == U32_MAX || value != readl(p->sys + 0x18) ||
		    s31_runtime_verify(r))
			goto fault;
		if (s31_runtime_now_ms(p) >= r->deadline_ms) {
			ret = -ESTALE;
			break;
		}
		w->bb_read = true;
		w->bb_value = value;
		dev_info(p->dev, "modem-worker read generation=%llu bb_cfg=%08x writes=0\n",
			 w->generation, value);
		ret = 0;
		break;
	case S31_PHY_WORKER_CLEAR_BB:
	case S31_PHY_WORKER_READ_FE:
	case S31_PHY_WORKER_FORCE_FE:
		ret = -ENOTTY;
		if (!p->worker_write)
			break;
		ret = -ESTALE;
		if (!w->started || r->session.lease.phase != S31_CAL_PREPARED ||
		    r->session.lease.live.generation != w->generation ||
		    s31_runtime_now_ms(p) >= r->deadline_ms)
			break;
		if (cmd == S31_PHY_WORKER_CLEAR_BB) {
			ret = -EALREADY;
			if (w->bb_written)
				break;
			/* Bit1 semantics are undocumented: qualify only an
			 * idempotent write of the observed reset value.
			 */
			ret = -EINVAL;
			if (!w->bb_read || w->bb_value || requested)
				break;
			ret = -EIO;
			if (s31_runtime_verify(r) || readl(p->sys + 0x18) ||
			    readl(p->sys + 0x18) || s31_runtime_verify(r))
				goto fault;
			if (s31_runtime_now_ms(p) >= r->deadline_ms) {
				ret = -ESTALE;
				break;
			}
			p->worker_bb_checked = true;
			writel(0, p->sys + 0x18);
			if (readl(p->sys + 0x18) || readl(p->sys + 0x18) ||
			    s31_runtime_verify(r))
				goto fault;
			w->bb_written = true;
			dev_info(p->dev, "modem-worker write generation=%llu bb_cfg=00000000 readback=00000000 idempotent=1\n",
				 w->generation);
		} else if (cmd == S31_PHY_WORKER_FORCE_FE) {
			unsigned int next = p->worker_fe_stage + 1;

			ret = -ENOTTY;
			if (!p->worker_fe_off)
				break;
			ret = -EINVAL;
			if (!w->bb_written || !w->fe_read || next > 2 ||
			    requested != s31_fe_states[next])
				break;
			ret = s31_worker_fe_step(p, next, false);
			if (ret == -EIO)
				goto fault;
			if (ret)
				break;
			/* The next stage requires a fresh mediated read. */
			w->fe_read = false;
		} else {
			ret = -EINVAL;
			if (!w->bb_written)
				break;
			ret = -EALREADY;
			if (w->fe_read)
				break;
			ret = -EIO;
			if (s31_runtime_verify(r))
				goto fault;
			value = readl(p->b->fe + 0x890);
			if (value != (p->worker_fe_stage ?
				      s31_fe_states[p->worker_fe_stage] : p->held_fe[2]) ||
			    value != readl(p->b->fe + 0x890) || s31_runtime_verify(r))
				goto fault;
			if (s31_runtime_now_ms(p) >= r->deadline_ms) {
				ret = -ESTALE;
				break;
			}
			w->fe_read = true;
			dev_info(p->dev, "modem-worker fe-read generation=%llu txrx_ctrl=%08x writes=0\n",
				 w->generation, value);
		}
		ret = 0;
		break;
	case S31_PHY_WORKER_FREQ_RESET:
	case S31_PHY_WORKER_FREQ_DISABLE:
	case S31_PHY_WORKER_ANA_IDLE:
		ret = -ENOTTY;
		if (!p->worker_freq)
			break;
		ret = -ESTALE;
		if (!w->started || r->session.lease.phase != S31_CAL_PREPARED ||
		    r->session.lease.live.generation != w->generation ||
		    s31_runtime_now_ms(p) >= r->deadline_ms)
			break;
		ret = -EINVAL;
		if (p->worker_fe_stage != 2)
			break;
		if (cmd == S31_PHY_WORKER_FREQ_RESET) {
			if (p->worker_freq_stage)
				break;
			ret = s31_worker_freq_step(p, 1, false);
			if (!ret)
				ret = s31_worker_freq_step(p, 2, false);
		} else if (cmd == S31_PHY_WORKER_FREQ_DISABLE) {
			if (p->worker_freq_stage != 2)
				break;
			ret = s31_worker_freq_step(p, 3, false);
		} else {
			if (p->worker_freq_stage != 3 || w->ana_idle)
				break;
			/* ROM reset writes only on BUSY. Never reset a busy
			 * master in this experiment; quarantine instead.
			 */
			ret = s31_worker_freq_check(p, 3, NULL);
			if (!ret && s31_runtime_now_ms(p) >= r->deadline_ms)
				ret = -ESTALE;
			if (!ret) {
				w->ana_idle = true;
				dev_info(p->dev, "modem-worker ana-idle generation=%llu busy=0 reset-writes=0\n",
					 w->generation);
			}
		}
		if (ret == -EIO)
			goto fault;
		break;
	case S31_PHY_WORKER_READ_XTAL:
	case S31_PHY_WORKER_SET_XTAL:
		ret = -ENOTTY;
		if (!p->worker_xtal)
			break;
		ret = -ESTALE;
		if (!w->started || r->session.lease.phase != S31_CAL_PREPARED ||
		    r->session.lease.live.generation != w->generation ||
		    s31_runtime_now_ms(p) >= r->deadline_ms)
			break;
		ret = -EINVAL;
		if (!w->ana_idle || p->worker_freq_stage != 3)
			break;
		if (cmd == S31_PHY_WORKER_SET_XTAL &&
		    (!w->xtal_read || requested != 39))
			break;
		ret = -EALREADY;
		if ((cmd == S31_PHY_WORKER_READ_XTAL && w->xtal_read) ||
		    (cmd == S31_PHY_WORKER_SET_XTAL && w->xtal_written))
			break;
		ret = -EIO;
		if (s31_worker_xtal_check(p, NULL))
			goto fault;
		if (s31_runtime_now_ms(p) >= r->deadline_ms) {
			ret = -ESTALE;
			break;
		}
		if (cmd == S31_PHY_WORKER_READ_XTAL) {
			value = 39;
			w->xtal_read = true;
		} else {
			p->worker_xtal_checked = true;
			writel(39, p->lp + 0x28);
			if (s31_worker_xtal_check(p, NULL))
				goto fault;
			w->xtal_written = true;
		}
		dev_info(p->dev, "modem-worker xtal generation=%llu mhz=40 tick=39 write=%u\n",
			 w->generation, cmd == S31_PHY_WORKER_SET_XTAL);
		ret = 0;
		break;
	case S31_PHY_WORKER_READ_RF:
	case S31_PHY_WORKER_SET_RF:
		ret = -ENOTTY;
		if (!p->worker_rf)
			break;
		ret = -ESTALE;
		if (!w->started || r->session.lease.phase != S31_CAL_PREPARED ||
		    r->session.lease.live.generation != w->generation ||
		    s31_runtime_now_ms(p) >= r->deadline_ms)
			break;
		ret = -EINVAL;
		if (!w->xtal_written || p->worker_freq_stage != 3)
			break;
		if (cmd == S31_PHY_WORKER_SET_RF &&
		    (!w->rf_read || requested != (p->worker_rf_saved | BIT(2))))
			break;
		ret = -EALREADY;
		if ((cmd == S31_PHY_WORKER_READ_RF && w->rf_read) ||
		    (cmd == S31_PHY_WORKER_SET_RF && w->rf_written))
			break;
		ret = -EIO;
		if (s31_worker_xtal_check(p, NULL))
			goto fault;
		if (cmd == S31_PHY_WORKER_READ_RF) {
			value = readl(p->b->fe + 0x800);
			if (value == U32_MAX || (value & BIT(2)) ||
			    s31_worker_rf_check(p, value, NULL))
				goto fault;
			if (s31_runtime_now_ms(p) >= r->deadline_ms) {
				ret = -ESTALE;
				break;
			}
			p->worker_rf_saved = value;
			w->rf_read = true;
		} else {
			if (s31_worker_rf_check(p, p->worker_rf_saved, NULL))
				goto fault;
			if (s31_runtime_now_ms(p) >= r->deadline_ms) {
				ret = -ESTALE;
				break;
			}
			p->worker_rf_attempted = true;
			writel(requested, p->b->fe + 0x800);
			if (s31_worker_rf_check(p, requested, NULL))
				goto fault;
			w->rf_written = true;
			dev_info(p->dev, "modem-worker rf-prefix generation=%llu word=%08x restore=0\n",
				 w->generation, requested);
		}
		ret = 0;
		break;
	case S31_PHY_WORKER_CLOCK_PREFLIGHT:
		ret = -ENOTTY;
		if (!p->worker_clock)
			break;
		ret = -ESTALE;
		if (!w->started || r->session.lease.phase != S31_CAL_PREPARED ||
		    r->session.lease.live.generation != w->generation ||
		    s31_runtime_now_ms(p) >= r->deadline_ms)
			break;
		ret = -EINVAL;
		if (!w->rf_written || !p->worker_rf_attempted)
			break;
		ret = -EALREADY;
		if (w->clock_seen)
			break;
		ret = -EIO;
		if (s31_worker_clock_sample(p, p->worker_clock_saved, NULL))
			goto fault;
		if (s31_runtime_now_ms(p) >= r->deadline_ms) {
			ret = -ESTALE;
			break;
		}
		p->worker_clock_seen = true;
		w->clock_seen = true;
		dev_info(p->dev, "modem-worker clock-preflight generation=%llu fe400=%08x fe800=%08x pmu1c=%08x ana18=%08x pmu208=%08x writes=0\n",
			 w->generation, p->worker_clock_saved[0], p->worker_clock_saved[1],
			 p->worker_clock_saved[2], p->worker_clock_saved[3],
			 p->worker_clock_saved[4]);
		ret = 0;
		break;
	case S31_PHY_WORKER_FE_CLOCK:
		ret = -ENOTTY;
		if (!p->worker_fe_clock)
			break;
		ret = -ESTALE;
		if (!w->started || r->session.lease.phase != S31_CAL_PREPARED ||
		    r->session.lease.live.generation != w->generation ||
		    s31_runtime_now_ms(p) >= r->deadline_ms)
			break;
		ret = -EINVAL;
		if (!w->clock_seen || !p->worker_clock_seen)
			break;
		ret = -EALREADY;
		if (w->fe_clock_seen || p->worker_fe_clock_attempted)
			break;
		ret = s31_worker_fe_clock_start(p);
		if (ret == -EIO)
			goto fault;
		if (!ret)
			w->fe_clock_seen = true;
		break;
	case S31_PHY_WORKER_CLOCK_PAIR:
		ret = -ENOTTY;
		if (!p->worker_clock_pair)
			break;
		ret = -ESTALE;
		if (!w->started || r->session.lease.phase != S31_CAL_PREPARED ||
		    r->session.lease.live.generation != w->generation ||
		    s31_runtime_now_ms(p) >= r->deadline_ms)
			break;
		ret = -EINVAL;
		if (!w->fe_clock_seen || !p->worker_fe_clock_attempted)
			break;
		ret = -EALREADY;
		if (w->clock_pair_seen || p->worker_data_attempted ||
		    p->worker_bb80_attempted)
			break;
		ret = s31_worker_clock_pair_start(p);
		if (ret == -EIO)
			goto fault;
		if (!ret)
			w->clock_pair_seen = true;
		break;
	case S31_PHY_WORKER_BIAS_VENDOR:
	case S31_PHY_WORKER_BIAS_CTRL:
	case S31_PHY_WORKER_BIAS_BIT1:
	case S31_PHY_WORKER_BIAS_TEST:
	case S31_PHY_WORKER_BIAS_READ: {
		bool vendor = cmd == S31_PHY_WORKER_BIAS_VENDOR;
		bool control = cmd == S31_PHY_WORKER_BIAS_CTRL;
		bool bit1 = cmd == S31_PHY_WORKER_BIAS_BIT1 || control;
		bool trial = cmd == S31_PHY_WORKER_BIAS_TEST;
		bool *seen = vendor ? &w->bias_vendor_seen :
			     bit1 ? &w->bias_bit1_seen :
			     trial ? &w->bias_test_seen : &w->bias_read_seen;

		ret = -ENOTTY;
		if (!(vendor ? p->worker_bias_vendor :
		      control ? p->worker_bias_ctrl : bit1 ? p->worker_bias_bit1 :
		      trial ? p->worker_bias_test : p->worker_bias_read))
			break;
		ret = -ESTALE;
		if (!w->started || r->session.lease.phase != S31_CAL_PREPARED ||
		    r->session.lease.live.generation != w->generation ||
		    s31_runtime_now_ms(p) >= r->deadline_ms)
			break;
		ret = -EINVAL;
		if (!w->clock_pair_seen || !p->worker_data_attempted ||
		    !p->worker_bb80_attempted || !p->worker_fe_clock_attempted ||
		    ((trial || vendor) && !w->bias_read_seen) ||
		    (bit1 && !w->bias_test_seen))
			break;
		ret = -EALREADY;
		if (*seen)
			break;
		ret = s31_worker_bias_run(p, cmd);
		if (ret == S31_PHY_WORKER_MASTER_TERMINAL) {
			s31_cal_fault(&r->session.lease);
			s31_icg_bench_fault = true;
			if (p->worker_rfpll_freq)
				dev_info(p->dev,
					 "S31_MASTER_TERMINAL_RESET_REQUIRED generation=%llu stores=2 ana18=%08x\n",
					 w->generation, p->freq_ana_verified);
			else
				dev_info(p->dev, "S31_MASTER_TERMINAL_RESET_REQUIRED generation=%llu stores=2 ana18=2900e448\n",
					 w->generation);
			break;
		}
		if (ret == -EIO)
			goto fault;
		if (!ret || (vendor && p->worker_rf_pwr &&
			     (ret == S31_PHY_WORKER_RF_PWR_READY || ret == -ENODATA)))
			*seen = true;
		break;
	}
	default:
		ret = -ENOTTY;
	}
	goto out;
fault:
	s31_runtime_latch(p);
	if (p->worker_pwdet_fe_partial && p->worker_master_stores == 2)
		dev_err(p->dev, "S31_PWDET_FE_PARTIAL_FAULT_RESET_REQUIRED attempted=%u\n",
			p->worker_pwdet_fe_stores);
	if (p->worker_master_stores)
		dev_err(p->dev, "S31_MASTER_TERMINAL_FAULT_RESET_REQUIRED attempted=%u\n",
			p->worker_master_stores);
out:
	mutex_unlock(&s31_icg_bench_lock);
	if (!ret && (cmd == S31_PHY_WORKER_READ_BB || cmd == S31_PHY_WORKER_READ_FE ||
		     cmd == S31_PHY_WORKER_READ_XTAL || cmd == S31_PHY_WORKER_READ_RF) &&
	    copy_to_user((void __user *)arg, &value, sizeof(value)))
		ret = -EFAULT;
	return ret;
}

static const struct file_operations s31_worker_fops = {
	.owner = THIS_MODULE,
	.open = s31_worker_open,
	.release = s31_worker_release,
	.unlocked_ioctl = s31_worker_ioctl,
};

static struct miscdevice s31_worker_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "s31-phy-worker",
	.fops = &s31_worker_fops,
	.mode = 0600,
};

static int s31_worker_register(struct device *claims, struct device_node *np)
{
	struct s31_prepared_bench *p = dev_get_drvdata(claims);
	bool bias_read = of_property_present(np, S31_RUNTIME_BIAS_READ_DT);
	bool bias_rel = of_property_present(np, S31_RUNTIME_BIAS_REL_DT);
	bool bias_m0 = of_property_present(np, S31_RUNTIME_BIAS_M0_DT);
	bool bias_m0_test = of_property_present(np, S31_RUNTIME_BIAS_M0_TEST_DT);
	bool bias_m0_bit = of_property_present(np, S31_RUNTIME_BIAS_M0_BIT_DT);
	bool bias_test = of_property_present(np, S31_RUNTIME_BIAS_TEST_DT);
	bool bias_bit1 = of_property_present(np, S31_RUNTIME_BIAS_BIT1_DT);
	bool bias_ctrl = of_property_present(np, S31_RUNTIME_BIAS_CTRL_DT);
	bool bias_vendor = of_property_present(np, S31_RUNTIME_BIAS_VENDOR_DT);
	bool rf_pwr = of_property_present(np, S31_RUNTIME_RF_PWR_DT);
	bool combined = bias_m0 || bias_m0_test || bias_m0_bit || bias_vendor || rf_pwr;
	int ret;

	lockdep_assert_held(&s31_owner_lock);
	if (bias_read + bias_rel + bias_m0 + bias_m0_test + bias_m0_bit +
	    bias_test + bias_bit1 + bias_ctrl + bias_vendor + rf_pwr > 1)
		return -EINVAL;
	if ((bias_rel || combined || bias_test || bias_bit1 || bias_ctrl) &&
	    !of_property_present(np, S31_RUNTIME_CLOCK_PAIR_DT))
		return -EINVAL;
	if (!p || !p->runtime_enabled || !p->b->fe ||
	    p->runtime_bbpll_m0 != combined ||
	    p->ana_power_expected != ((bias_rel || combined) ?
				     0xc0000000 : 0x40000000))
		return -EINVAL;
	ret = misc_register(&s31_worker_misc);
	if (ret)
		return ret;
	mutex_lock(&s31_icg_bench_lock);
	p->worker_rf = of_property_present(np, S31_RUNTIME_PREFIX_DT);
	p->worker_clock = of_property_present(np, S31_RUNTIME_CLOCK_DT);
	p->worker_fe_clock = of_property_present(np, S31_RUNTIME_FE_CLOCK_DT);
	p->worker_clock_pair = of_property_present(np, S31_RUNTIME_CLOCK_PAIR_DT);
	p->worker_bias_vendor = bias_vendor || rf_pwr;
	p->worker_bias_read = bias_read || bias_rel || bias_m0 || bias_m0_test ||
			      bias_m0_bit || bias_test || bias_bit1 || bias_ctrl ||
			      p->worker_bias_vendor;
	p->worker_bias_test = bias_m0_test || bias_m0_bit || bias_test || bias_bit1 || bias_ctrl;
	/* Both writable combined profiles use the stricter store contract. */
	p->worker_bias_m0_test = bias_m0_test || bias_m0_bit;
	p->worker_bias_bit1 = bias_bit1 || bias_m0_bit;
	p->worker_bias_ctrl = bias_ctrl;
	p->worker_rf_pwr = rf_pwr;
	p->worker_rf_observe = of_property_present(np, S31_RUNTIME_RF_OBSERVE_DT);
	p->worker_pbus_read = of_property_present(np, S31_RUNTIME_PBUS_READ_DT);
	p->worker_pbus_inverse = of_property_present(np, S31_RUNTIME_PBUS_INVERSE_DT);
	p->worker_pbus_group = of_property_present(np, S31_RUNTIME_PBUS_GROUP_DT);
	p->worker_sw_timing = of_property_present(np, S31_RUNTIME_SW_TIMING_DT);
	p->worker_bbpll_reg4 = of_property_present(np, S31_RUNTIME_BBPLL_REG4_DT);
	p->worker_powered_reg4 = of_property_present(np, S31_RUNTIME_POWERED_REG4_DT);
	p->worker_adc_digital = of_property_present(np, S31_RUNTIME_ADC_DIGITAL_DT);
	p->worker_master_trial = of_property_present(np, S31_RUNTIME_MASTER_TERMINAL_DT);
	p->worker_pwdet_fe_inventory = of_property_present(np, S31_RUNTIME_PWDET_FE_INVENTORY_DT);
	p->worker_pwdet_fe_partial = of_property_present(np, S31_RUNTIME_PWDET_FE_PARTIAL_DT);
	p->worker_tsens_dac = of_property_present(np, S31_RUNTIME_TSENS_DAC_DT);
	p->worker_rc = of_property_present(np, S31_RUNTIME_RC_DT);
	p->worker_rfpll = of_property_present(np, S31_RUNTIME_RFPLL_DT);
	p->worker_rfpll_freq = of_property_present(np, S31_RUNTIME_RFPLL_FREQ_DT);
	p->worker_rfpll_ch7 = of_property_present(np, S31_RUNTIME_RFPLL_CH7_DT);
	p->worker_post_cap = of_property_present(np, S31_RUNTIME_POST_CAP_DT);
	p->worker_sar2_xtal = of_property_present(np, S31_RUNTIME_SAR2_XTAL_DT);
	p->worker_d70b2_xtal_diag = of_property_present(np, S31_RUNTIME_D70B2_XTAL_DIAG_DT);
	p->worker_rx_bootstrap = of_property_present(np, S31_RUNTIME_RX_BOOTSTRAP_DT);
	p->worker_rx_active = of_property_present(np, S31_RUNTIME_RX_ACTIVE_DT);
	p->worker_rx_analog = of_property_present(np, S31_RUNTIME_RX_ANALOG_DT);
	p->worker_rx_dma = of_property_present(np, S31_RUNTIME_RX_DMA_DT);
	p->rx_dma_capacity = of_property_present(np, S31_RUNTIME_RX_DMA_CAPACITY_DT) ?
			     S31_RX_DMA_CAPACITY_1700 : S31_RX_DMA_BUF_SIZE;
	p->worker_mac_rx = of_property_present(np, S31_RUNTIME_MAC_RX_DT);
	p->worker_mac_policy = of_property_present(np, S31_RUNTIME_MAC_POLICY_DT);
	p->worker_mac_tx = of_property_present(np, S31_RUNTIME_MAC_TX_DT);
	p->worker_mac_response = of_property_present(np, S31_RUNTIME_MAC_RESPONSE_DT);
	p->worker_mac_clock = of_property_present(np, S31_RUNTIME_MAC_CLOCK_DT);
	p->worker_mac_rx_survey = of_property_present(np, S31_RUNTIME_MAC_RX_SURVEY_DT);
	p->worker_mac_on_base = of_property_present(np, S31_RUNTIME_MAC_ON_BASE_DT);
	p->worker_mac_on_rx_analog = of_property_present(np, S31_RUNTIME_MAC_ON_RX_ANALOG_DT);
	p->worker_mac_on_rx_state = of_property_present(np, S31_RUNTIME_MAC_ON_RX_STATE_DT);
	p->worker_mac_on_rx_reload = of_property_present(np, S31_RUNTIME_MAC_ON_RX_RELOAD_DT);
	p->worker_mac_on_rx_format = of_property_present(np, S31_RUNTIME_MAC_ON_RX_FORMAT_DT);
	p->worker_mac_on_rx_enable = of_property_present(np, S31_RUNTIME_MAC_ON_RX_ENABLE_DT);
	p->worker_mac_on_rx_window = of_property_present(np, S31_RUNTIME_MAC_ON_RX_WINDOW_DT);
	p->worker_mac_rx_format_d92 = of_property_present(np, S31_RUNTIME_MAC_RX_FORMAT_D92_DT) ||
				      of_property_present(np, S31_RUNTIME_MAC_RX_COMBINED_D94_DT);
	p->worker_mac_rx_beacon_reload_d93 =
		of_property_present(np, S31_RUNTIME_MAC_RX_BEACON_RELOAD_D93_DT) ||
		of_property_present(np, S31_RUNTIME_MAC_RX_COMBINED_D94_DT);
	p->worker_mac_on_rx_sniffer = of_property_present(np, S31_RUNTIME_MAC_ON_RX_SNIFFER_DT);
	p->worker_mac_on_rx_coex = of_property_present(np, S31_RUNTIME_MAC_ON_RX_COEX_DT);
	p->worker_mac_on_rx_d71 = of_property_present(np, S31_RUNTIME_MAC_ON_RX_D71_DT);
	p->worker_mac_on_rx_d72 = of_property_present(np, S31_RUNTIME_MAC_ON_RX_D72_DT);
	p->worker_mac_on_rx_d74 = of_property_present(np, S31_RUNTIME_MAC_ON_RX_D74_DT);
	p->worker_mac_on_rx_d78 = of_property_present(np, S31_RUNTIME_MAC_ON_RX_D78_DT);
	p->worker_mac_on_rx_d75 = of_property_present(np, S31_RUNTIME_MAC_ON_RX_D75_DT);
	p->worker_mac_on_rx_d73 = of_property_present(np, S31_RUNTIME_MAC_ON_RX_D73_DT);
	p->worker_mac_on_rx_lp_route = of_property_present(np, S31_RUNTIME_MAC_ON_RX_LP_ROUTE_DT);
	p->worker_mac_on_rx_lp_root = of_property_present(np, S31_RUNTIME_MAC_ON_RX_LP_ROOT_DT);
	p->worker_mac_on_rx_phy_snapshot =
		of_property_present(np, S31_RUNTIME_MAC_ON_RX_PHY_SNAPSHOT_DT);
	p->worker_mac_on_rx_release = of_property_present(np, S31_RUNTIME_MAC_ON_RX_RELEASE_DT);
	p->worker_mac_on_tx_isolation = of_property_present(np, S31_RUNTIME_MAC_ON_TX_ISOLATION_DT);
	p->worker_rx_noise = of_property_present(np, S31_RUNTIME_RX_NOISE_DT);
	p->worker_rfpll_cap = of_property_present(np, S31_RUNTIME_RFPLL_CAP_DT);
	p->worker_filter = of_property_present(np, S31_RUNTIME_FILTER_DT);
	p->worker_analog_inventory = of_property_present(np, S31_RUNTIME_ANALOG_INVENTORY_DT);
	p->worker_write = p->worker_rf || of_property_present(np, S31_RUNTIME_WORKER_WRITE_DT);
	p->worker_fe_off = p->worker_rf || of_property_present(np, S31_RUNTIME_WORKER_FE_DT);
	p->worker_freq = p->worker_rf || of_property_present(np, S31_RUNTIME_WORKER_FREQ_DT);
	p->worker_xtal = p->worker_rf || of_property_present(np, S31_RUNTIME_WORKER_XTAL_DT);
	s31_worker_backend = p;
	mutex_unlock(&s31_icg_bench_lock);
	s31_worker_registered = true;
	return 0;
}

static ssize_t hold_status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct s31_prepared_bench *p;
	struct s31_runtime *r;
	ssize_t ret = -ENODEV;

	mutex_lock(&s31_icg_bench_lock);
	p = dev_get_drvdata(dev);
	if (system_state != SYSTEM_RUNNING || !p || !p->runtime || p->runtime->closed)
		goto out;
	r = p->runtime;
	ret = sysfs_emit(buf,
			 "refused=%u last_start=%d phase=%u generation=%llu attempted=%u verified=%u idle_baseline=%u\n",
			 p->last_start == -EAGAIN, p->last_start, r->session.lease.phase,
			 r->session.lease.live.generation, p->journal.attempted,
			 p->journal.verified, s31_runtime_idle(r));
out:
	mutex_unlock(&s31_icg_bench_lock);
	return ret;
}
static DEVICE_ATTR_ADMIN_RO(hold_status);

/* Observe the live inhibit, not a permission to execute vendor code. */
static ssize_t handoff_status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct s31_prepared_bench *p;
	ssize_t ret = -EAGAIN;

	mutex_lock(&s31_icg_bench_lock);
	p = dev_get_drvdata(dev);
	if (system_state == SYSTEM_RUNNING && p && p->runtime &&
	    !p->runtime->closed && s31_handoff_inhibited(p))
		ret = sysfs_emit(buf,
				 "lp_disable=1 lp_power_on=0 pau_clock=0 pau_reset=1 grant=0\n");
	mutex_unlock(&s31_icg_bench_lock);
	return ret;
}
static DEVICE_ATTR_ADMIN_RO(handoff_status);

static struct attribute *s31_handoff_attrs[] = {
	&dev_attr_handoff_status.attr,
	NULL,
};

static const struct attribute_group s31_handoff_group = {
	.attrs = s31_handoff_attrs,
};

static struct attribute *s31_negative_attrs[] = {
	&dev_attr_hold_once.attr,
	&dev_attr_hold_status.attr,
	NULL,
};

static const struct attribute_group s31_negative_group = {
	.attrs = s31_negative_attrs,
};

static struct attribute *s31_owner_analog_clock_attrs[] = {
	&dev_attr_analog_clock_audit.attr,
	NULL,
};

static const struct attribute_group s31_owner_analog_clock_group = {
	.attrs = s31_owner_analog_clock_attrs,
};

static struct attribute *s31_owner_pau_attrs[] = {
	&dev_attr_pau_audit.attr,
	NULL,
};

static const struct attribute_group s31_owner_pau_group = {
	.attrs = s31_owner_pau_attrs,
};

static struct attribute *s31_owner_audit_attrs[] = {
	&dev_attr_runtime_audit.attr,
	NULL,
};

static const struct attribute_group s31_owner_audit_group = {
	.attrs = s31_owner_audit_attrs,
};

static int esp32s31_wifi_irq_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev, *claims;
	bool owner = dev->of_node &&
		of_property_present(dev->of_node, "esp,modem-prepared-owner-bench");
	int ret;

	mutex_lock(&s31_owner_lock);
	if (s31_icg_bench_fault || s31_owner_dev) {
		ret = -EBUSY;
		goto out;
	}
	if (!owner) {
		ret = esp32s31_wifi_irq_probe_inner(pdev, dev);
		goto out;
	}

	if (!IS_BUILTIN(CONFIG_ESP32S31_WIFI_IRQ) || IS_ENABLED(CONFIG_MODULES) ||
	    IS_ENABLED(CONFIG_OF_DYNAMIC) || system_state != SYSTEM_SCHEDULING ||
	    !of_property_present(dev->of_node, "esp,modem-persistent-prepared-bench") ||
	    !of_property_present(dev->of_node, "esp,modem-icg-bench") ||
	    !of_property_present(dev->of_node, "esp,modem-pmu-snapshot")) {
		ret = -EINVAL;
		goto out;
	}
	ret = s31_owner_register_pm();
	if (ret)
		goto out;
	claims = root_device_register("esp32s31-wifi-irq-owner");
	if (IS_ERR(claims)) {
		ret = PTR_ERR(claims);
		goto unregister_pm;
	}
	if (!devres_open_group(claims, claims, GFP_KERNEL)) {
		ret = -ENOMEM;
		root_device_unregister(claims);
		goto unregister_pm;
	}
	s31_owner_dev = claims;
	s31_owner_bound = pdev;
	ret = esp32s31_wifi_irq_probe_inner(pdev, claims);
	if (!ret && !dev_get_drvdata(claims))
		ret = -EINVAL;
	if (!ret)
		ret = devm_device_add_group(claims, &s31_owner_audit_group);
	if (!ret && ((struct s31_prepared_bench *)dev_get_drvdata(claims))->b->ana)
		ret = devm_device_add_group(claims, &s31_owner_analog_clock_group);
	if (!ret && ((struct s31_prepared_bench *)dev_get_drvdata(claims))->b->pau_snapshot)
		ret = devm_device_add_group(claims, &s31_owner_pau_group);
	if (!ret && of_property_present(dev->of_node, S31_RUNTIME_NEGATIVE_DT))
		ret = devm_device_add_group(claims, &s31_negative_group);
	if (!ret && of_property_present(dev->of_node, S31_HANDOFF_INHIBIT_DT))
		ret = devm_device_add_group(claims, &s31_handoff_group);
	if (!ret && of_property_present(dev->of_node, S31_RUNTIME_WORKER_DT))
		ret = s31_worker_register(claims, dev->of_node);
	devres_close_group(claims, claims);
	if (ret)
		s31_owner_detach(pdev);
	else
		dev_info(claims, "prepared owner bound; suspend blocked until clean detach\n");
	goto out;

unregister_pm:
	unregister_pm_notifier(&s31_owner_pm_nb);
out:
	mutex_unlock(&s31_owner_lock);
	return ret;
}

static void esp32s31_wifi_irq_remove(struct platform_device *pdev)
{
	mutex_lock(&s31_owner_lock);
	s31_owner_detach(pdev);
	mutex_unlock(&s31_owner_lock);
}

static const struct of_device_id esp32s31_wifi_irq_match[] = {
	{ .compatible = "esp,esp32s31-wifi-irq" },
	{ }
};
MODULE_DEVICE_TABLE(of, esp32s31_wifi_irq_match);

static struct platform_driver esp32s31_wifi_irq_driver = {
	.probe = esp32s31_wifi_irq_probe,
	.remove = esp32s31_wifi_irq_remove,
	.driver = {
		.name = "esp32s31-wifi-irq",
		.of_match_table = esp32s31_wifi_irq_match,
	},
};
module_platform_driver(esp32s31_wifi_irq_driver);

MODULE_DESCRIPTION("ESP32-S31 masked Wi-Fi IRQ reservation");
MODULE_LICENSE("GPL");
