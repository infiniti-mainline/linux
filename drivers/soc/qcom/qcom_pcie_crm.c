// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PCIe CESTA Resource Manager (CRM)
 *
 * Each PCIe controller votes a perf level for two power states: link idle in
 * L1 PM substates (0) and link active (1). A state manager switches between
 * them on CLKREQ# and the L1 substates timeout, without the CPU.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/soc/qcom/pcie-crm.h>

#include <soc/qcom/tcs.h>

/* Hardware DRV registers */
#define CRM_DRV_SIZE			0x1000
#define CRM_PERF_OL_VOTE(res, ch, ps)	((res) * 0x2c + (ch) * 0x14 + (ps) * 4)
#define CRM_BW_PT_VOTE(nd, ch, ps)	(0xb0 + (nd) * 0x2c + (ch) * 0x14 + (ps) * 4)
#define CRM_CHN_BUSY			0x370
#define CRM_CHN_UPDATE			0x374
#define CRM_PWR_IDX_STATUS		0x37c

#define CRM_NUM_PWR_STATES		5
#define CRM_CHN_SWITCH_TIMEOUT_US	10000

/* Status registers */
#define CRMC_CURR_PERF_OL(res)		(0x24 + (res) * 0x2b0)
#define CRMC_CURR_PERF_OL_LEVEL		GENMASK(2, 0)
#define CRMC_SEQ_STATUS(res)		(0x4c + (res) * 0x2b0)

#define CRM_LEVEL_TIMEOUT_US		20000

/* State manager registers */
#define SM_SIZE				0x3000
#define SM_SEQ(i)			((i) * 4)
#define SM_BRANCH(i)			(0x1000 + (i) * 4)
#define SM_PWR_CTRL			0x1040
#define SM_PWR_CTRL_MASK		0x1048
#define SM_START			0x1090
#define SM_START_EN			BIT(0)

/* PCIe PDC: CLKREQ# routing to the state manager, not to the CPU */
#define PDC_IRQ_CFG(irq)			(0x110 + (irq) * 4)
#define PDC_IRQ_CFG_ENABLE		BIT(3)
#define PDC_IRQ_CFG_FALLING		2

struct qcom_pcie_crm_pdc_map {
	u32 select;
	u32 mux;
	u32 irq;
};

struct qcom_pcie_crm_bw_vote {
	u16 x;
	u16 y;
};

struct qcom_pcie_crm_data {
	unsigned int num_drvs;
	unsigned int num_perf_res;
	unsigned int num_bw_pt;
	const struct qcom_pcie_crm_bw_vote *sleep_bw;
	const struct qcom_pcie_crm_pdc_map *pdc_map;
	const u32 *sm_seq;
	unsigned int sm_seq_len;
	const u32 *sm_branch;
	unsigned int sm_branch_len;
};

struct qcom_pcie_crm_drv {
	struct mutex lock;		/* serializes channel switches */
	u32 perf[CRM_NUM_PWR_STATES];
	bool sleep;
	bool sm_started;
};

struct qcom_pcie_crm_provider {
	struct device *dev;
	void __iomem *drv_base;
	void __iomem *crmc_base;
	void __iomem *sm_base;
	void __iomem *pdc_base;
	const struct qcom_pcie_crm_data *data;
	struct qcom_pcie_crm_drv *drvs;
};

struct qcom_pcie_crm {
	struct qcom_pcie_crm_provider *prov;
	unsigned int id;
};

static void qcom_pcie_crm_start_sm(struct qcom_pcie_crm *crm)
{
	const struct qcom_pcie_crm_data *data = crm->prov->data;
	void __iomem *sm = crm->prov->sm_base + crm->id * SM_SIZE;
	unsigned int i;

	writel(0, sm + SM_PWR_CTRL);
	writel(0, sm + SM_PWR_CTRL_MASK);

	for (i = 0; i < data->sm_seq_len; i++)
		writel(data->sm_seq[i], sm + SM_SEQ(i));
	for (i = 0; i < data->sm_branch_len; i++)
		writel(data->sm_branch[i], sm + SM_BRANCH(i));

	writel(readl(sm + SM_START) | SM_START_EN, sm + SM_START);
}

static void qcom_pcie_crm_config_pdc(struct qcom_pcie_crm *crm, bool enable)
{
	struct qcom_pcie_crm_provider *prov = crm->prov;
	const struct qcom_pcie_crm_pdc_map *map = &prov->data->pdc_map[crm->id];
	u32 cfg = PDC_IRQ_CFG_FALLING;

	if (enable)
		cfg |= PDC_IRQ_CFG_ENABLE;

	writel(enable ? map->mux : 0, prov->pdc_base + map->select);
	writel(cfg, prov->pdc_base + PDC_IRQ_CFG(map->irq));
}

/*
 * Votes are written to the unused channel, which then becomes the active one.
 * All votes of the DRV have to be written to it, not only the changed ones.
 */
static int qcom_pcie_crm_switch_channel(struct qcom_pcie_crm *crm)
{
	struct qcom_pcie_crm_provider *prov = crm->prov;
	struct qcom_pcie_crm_drv *drv = &prov->drvs[crm->id];
	void __iomem *base = prov->drv_base + crm->id * CRM_DRV_SIZE;
	unsigned int ch, res, nd, ps;
	u32 val;

	ch = readl(base + CRM_CHN_UPDATE) & BIT(0) ? 1 : 0;

	for (res = 0; res < prov->data->num_perf_res; res++) {
		for (ps = 0; ps < CRM_NUM_PWR_STATES; ps++)
			writel(res == crm->id ? drv->perf[ps] : 0,
			       base + CRM_PERF_OL_VOTE(res, ch, ps));
	}

	for (nd = 0; nd < prov->data->num_bw_pt; nd++) {
		const struct qcom_pcie_crm_bw_vote *bw = &prov->data->sleep_bw[nd];
		u32 vote = 0;

		if (drv->sleep && (bw->x || bw->y))
			vote = BCM_TCS_CMD(true, true, bw->x, bw->y);

		for (ps = 0; ps < CRM_NUM_PWR_STATES; ps++)
			writel(ps == 1 ? vote : 0,
			       base + CRM_BW_PT_VOTE(nd, ch, ps));
	}

	writel(BIT(ch), base + CRM_CHN_UPDATE);

	return readl_poll_timeout(base + CRM_CHN_BUSY, val, val & BIT(ch), 10,
				  CRM_CHN_SWITCH_TIMEOUT_US);
}

static int qcom_pcie_crm_set_vote(struct qcom_pcie_crm *crm, unsigned int idle,
				  unsigned int active, bool sleep)
{
	struct qcom_pcie_crm_drv *drv;
	int ret;

	if (!crm)
		return 0;

	drv = &crm->prov->drvs[crm->id];

	mutex_lock(&drv->lock);

	/* CLKREQ# must reach the state manager before it can lower the level. */
	if (sleep)
		qcom_pcie_crm_config_pdc(crm, true);

	drv->perf[0] = idle;
	drv->perf[1] = active;
	drv->sleep = sleep;

	ret = qcom_pcie_crm_switch_channel(crm);
	if (ret) {
		void __iomem *base = crm->prov->drv_base + crm->id * CRM_DRV_SIZE;
		void __iomem *crmc = crm->prov->crmc_base;

		dev_err(crm->prov->dev,
			"DRV%u channel switch timed out: update %#x busy %#x power state %#x perf %#x seq %#x\n",
			crm->id, readl(base + CRM_CHN_UPDATE),
			readl(base + CRM_CHN_BUSY),
			readl(base + CRM_PWR_IDX_STATUS),
			readl(crmc + CRMC_CURR_PERF_OL(crm->id)),
			readl(crmc + CRMC_SEQ_STATUS(crm->id)));
		goto out_unlock;
	}

	if (!drv->sm_started && idle && active) {
		qcom_pcie_crm_start_sm(crm);
		drv->sm_started = true;
	}

	/* Keep the route until the replacement vote has been accepted. */
	if (!sleep)
		qcom_pcie_crm_config_pdc(crm, false);

out_unlock:
	mutex_unlock(&drv->lock);

	return ret;
}

/**
 * qcom_pcie_crm_vote() - Vote the perf levels of a PCIe controller
 * @crm: CRM handle of the controller
 * @idle: level while the link is idle in L1 PM substates
 * @active: level while the link is active
 *
 * The host has to vote for the memory bandwidth.
 *
 * Return: 0 on success, negative errno otherwise.
 */
int qcom_pcie_crm_vote(struct qcom_pcie_crm *crm, unsigned int idle,
		       unsigned int active)
{
	return qcom_pcie_crm_set_vote(crm, idle, active, false);
}
EXPORT_SYMBOL_GPL(qcom_pcie_crm_vote);

/**
 * qcom_pcie_crm_vote_sleep() - Hand a retained link to CESTA for system sleep
 * @crm: CRM handle of the controller
 * @active: perf level while the link is active
 *
 * The CRM also votes for the memory bandwidth while the link is active. The
 * host must not access the controller until it has restored a normal vote.
 *
 * Return: 0 on success, negative errno otherwise.
 */
int qcom_pcie_crm_vote_sleep(struct qcom_pcie_crm *crm, unsigned int active)
{
	return qcom_pcie_crm_set_vote(crm, QCOM_PCIE_CRM_LEVEL_L1SS, active, true);
}
EXPORT_SYMBOL_GPL(qcom_pcie_crm_vote_sleep);

/**
 * qcom_pcie_crm_wait_level() - Wait for the controller to run at a perf level
 * @crm: CRM handle of the controller
 * @level: perf level to wait for
 *
 * Return: 0 on success, negative errno otherwise.
 */
int qcom_pcie_crm_wait_level(struct qcom_pcie_crm *crm, unsigned int level)
{
	u32 val;
	int ret;

	if (!crm)
		return 0;

	ret = readl_poll_timeout(crm->prov->crmc_base + CRMC_CURR_PERF_OL(crm->id),
				 val, FIELD_GET(CRMC_CURR_PERF_OL_LEVEL, val) == level,
				 10, CRM_LEVEL_TIMEOUT_US);
	if (ret)
		dev_err(crm->prov->dev, "DRV%u stuck at perf level %lu, expected %u\n",
			crm->id, FIELD_GET(CRMC_CURR_PERF_OL_LEVEL, val), level);

	return ret;
}
EXPORT_SYMBOL_GPL(qcom_pcie_crm_wait_level);

/**
 * devm_qcom_pcie_crm_get() - Get the CRM handle of a PCIe controller
 * @dev: PCIe controller device
 *
 * Return: the handle, NULL if the controller has no "qcom,crm" property, or
 * an ERR_PTR() on failure.
 */
struct qcom_pcie_crm *devm_qcom_pcie_crm_get(struct device *dev)
{
	struct qcom_pcie_crm_provider *prov;
	struct of_phandle_args args;
	struct platform_device *pdev;
	struct qcom_pcie_crm *crm;
	int ret;

	ret = of_parse_phandle_with_fixed_args(dev->of_node, "qcom,crm", 1, 0,
					       &args);
	if (ret == -ENOENT)
		return NULL;
	if (ret)
		return ERR_PTR(ret);

	pdev = of_find_device_by_node(args.np);
	of_node_put(args.np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	prov = platform_get_drvdata(pdev);
	if (!prov) {
		crm = ERR_PTR(-EPROBE_DEFER);
		goto out_put;
	}

	if (args.args[0] >= prov->data->num_drvs) {
		crm = ERR_PTR(-EINVAL);
		goto out_put;
	}

	if (!device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		crm = ERR_PTR(-EINVAL);
		goto out_put;
	}

	crm = devm_kzalloc(dev, sizeof(*crm), GFP_KERNEL);
	if (!crm) {
		crm = ERR_PTR(-ENOMEM);
		goto out_put;
	}

	crm->prov = prov;
	crm->id = args.args[0];

out_put:
	put_device(&pdev->dev);

	return crm;
}
EXPORT_SYMBOL_GPL(devm_qcom_pcie_crm_get);

static int qcom_pcie_crm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct qcom_pcie_crm_provider *prov;
	unsigned int i;
	int ret;

	prov = devm_kzalloc(dev, sizeof(*prov), GFP_KERNEL);
	if (!prov)
		return -ENOMEM;

	prov->dev = dev;
	prov->data = of_device_get_match_data(dev);

	prov->drv_base = devm_platform_ioremap_resource_byname(pdev, "drv");
	if (IS_ERR(prov->drv_base))
		return PTR_ERR(prov->drv_base);

	prov->crmc_base = devm_platform_ioremap_resource_byname(pdev, "crmc");
	if (IS_ERR(prov->crmc_base))
		return PTR_ERR(prov->crmc_base);

	prov->sm_base = devm_platform_ioremap_resource_byname(pdev, "sm");
	if (IS_ERR(prov->sm_base))
		return PTR_ERR(prov->sm_base);

	prov->pdc_base = devm_platform_ioremap_resource_byname(pdev, "pdc");
	if (IS_ERR(prov->pdc_base))
		return PTR_ERR(prov->pdc_base);

	prov->drvs = devm_kcalloc(dev, prov->data->num_drvs, sizeof(*prov->drvs),
				  GFP_KERNEL);
	if (!prov->drvs)
		return -ENOMEM;

	for (i = 0; i < prov->data->num_drvs; i++) {
		ret = devm_mutex_init(dev, &prov->drvs[i].lock);
		if (ret)
			return ret;
	}

	platform_set_drvdata(pdev, prov);

	return 0;
}

static const u32 kaanapali_sm_seq[] = {
	0x1c018081, 0x70074002, 0x50028000, 0x28007003, 0x80804002,
	0x70021c01, 0x18002802, 0x70005000, 0x10004000, 0x80814002,
	0x18001c01, 0x1c018080, 0x00001000,
};

static const u32 kaanapali_sm_branch[] = {
	0x04, 0x1c, 0x24, 0x2c, 0x00, 0x00, 0x00,
};

/* Minimum nonzero memory-path votes, only in the link-active power state. */
static const struct qcom_pcie_crm_bw_vote kaanapali_sleep_bw[16] = {
	[0] = { .x = 1, .y = 1 }, /* MC0 */
	[1] = { .x = 1, .y = 1 }, /* SH0 */
	[2] = { .x = 0, .y = 1 }, /* SH1: enable-mask BCM */
	[3] = { .x = 1, .y = 1 }, /* SN4 */
};

static const struct qcom_pcie_crm_pdc_map kaanapali_pdc_map[] = {
	/* PCIe0 CLKREQ# (GPIO103) */
	{ .select = 0x4800, .mux = 63, .irq = 10 },
};

static const struct qcom_pcie_crm_data kaanapali_pcie_crm_data = {
	.num_drvs = 1,
	.num_perf_res = 2,
	.num_bw_pt = 16,
	.sleep_bw = kaanapali_sleep_bw,
	.pdc_map = kaanapali_pdc_map,
	.sm_seq = kaanapali_sm_seq,
	.sm_seq_len = ARRAY_SIZE(kaanapali_sm_seq),
	.sm_branch = kaanapali_sm_branch,
	.sm_branch_len = ARRAY_SIZE(kaanapali_sm_branch),
};

static const struct of_device_id qcom_pcie_crm_of_match[] = {
	{ .compatible = "qcom,kaanapali-pcie-crm", .data = &kaanapali_pcie_crm_data },
	{ }
};

static struct platform_driver qcom_pcie_crm_driver = {
	.probe = qcom_pcie_crm_probe,
	.driver = {
		.name = "qcom-pcie-crm",
		.of_match_table = qcom_pcie_crm_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(qcom_pcie_crm_driver);
