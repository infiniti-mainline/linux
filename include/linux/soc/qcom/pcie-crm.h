/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __QCOM_PCIE_CRM_H__
#define __QCOM_PCIE_CRM_H__

#include <linux/err.h>

struct device;
struct qcom_pcie_crm;

/* Perf levels of a PCIe controller */
#define QCOM_PCIE_CRM_LEVEL_OFF		0
#define QCOM_PCIE_CRM_LEVEL_L1SS	1
#define QCOM_PCIE_CRM_LEVEL_GEN(gen)	((gen) + 1)

#if IS_ENABLED(CONFIG_QCOM_PCIE_CRM)
struct qcom_pcie_crm *devm_qcom_pcie_crm_get(struct device *dev);
int qcom_pcie_crm_vote(struct qcom_pcie_crm *crm, unsigned int idle,
		       unsigned int active);
int qcom_pcie_crm_vote_sleep(struct qcom_pcie_crm *crm, unsigned int active);
int qcom_pcie_crm_wait_level(struct qcom_pcie_crm *crm, unsigned int level);
#else
static inline struct qcom_pcie_crm *devm_qcom_pcie_crm_get(struct device *dev)
{
	return NULL;
}

static inline int qcom_pcie_crm_vote(struct qcom_pcie_crm *crm,
				     unsigned int idle, unsigned int active)
{
	return 0;
}

static inline int qcom_pcie_crm_wait_level(struct qcom_pcie_crm *crm,
					   unsigned int level)
{
	return 0;
}

static inline int qcom_pcie_crm_vote_sleep(struct qcom_pcie_crm *crm,
					   unsigned int active)
{
	return 0;
}
#endif

#endif /* __QCOM_PCIE_CRM_H__ */
