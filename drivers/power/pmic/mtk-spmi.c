// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * MediaTek generic PMIC driver
 *
 * (C) Copyright 2015 Mateusz Kulikowski <mateusz.kulikowski@gmail.com>
 * (C) Copyright 2026 Collabora Ltd
 * Author: Arnaud Ferraris <arnaud.ferraris@collabora.com>
 */
#include <dm.h>
#include <dm/device_compat.h>
#include <power/pmic.h>
#include <spmi/spmi.h>

#define PMIC_PID	0
#define REG_MASK	0xFFFF

struct pmic_mtk_spmi {
	u32 usid; /* Slave ID on SPMI bus */
};

static int pmic_mtk_spmi_reg_count(struct udevice *dev)
{
	return 0x1FFF;
}

static int pmic_mtk_spmi_write(struct udevice *dev, uint reg, const u8 *buff, int len)
{
	struct pmic_mtk_spmi *priv = dev_get_priv(dev);

	if (len != 1)
		return -EINVAL;

	return spmi_reg_write(dev->parent, priv->usid, PMIC_PID, reg & REG_MASK, *buff);
}

static int pmic_mtk_spmi_read(struct udevice *dev, uint reg, u8 *buff, int len)
{
	struct pmic_mtk_spmi *priv = dev_get_priv(dev);
	int val;

	if (len != 1)
		return -EINVAL;

	val = spmi_reg_read(dev->parent, priv->usid, PMIC_PID, reg & REG_MASK);
	if (val < 0)
		return val;

	*buff = val;

	return 0;
}

static const struct dm_pmic_ops pmic_mtk_spmi_ops = {
	.reg_count = pmic_mtk_spmi_reg_count,
	.read = pmic_mtk_spmi_read,
	.write = pmic_mtk_spmi_write,
};

static const struct udevice_id pmic_mtk_spmi_ids[] = {
	{ .compatible = "mediatek,mt6363" },
	{ .compatible = "mediatek,mt6373" },
	{ }
};

static int pmic_mtk_spmi_probe(struct udevice *dev)
{
	struct pmic_mtk_spmi *priv = dev_get_priv(dev);
	int ret;

	/*
	 * dev_read_addr() can't be used here because the reg property actually
	 * contains two discrete values, not a single 64-bit address.
	 * The address is the first value.
	 */
	ret = ofnode_read_u32_index(dev_ofnode(dev), "reg", 0, &priv->usid);
	if (ret < 0)
		return ret;

	dev_dbg(dev, "usid: %d\n", priv->usid);

	return 0;
}

U_BOOT_DRIVER(pmic_mtk_spmi) = {
	.name = "pmic-mtk-spmi",
	.id = UCLASS_PMIC,
	.of_match = pmic_mtk_spmi_ids,
	.bind = dm_scan_fdt_dev,
	.probe = pmic_mtk_spmi_probe,
	.ops = &pmic_mtk_spmi_ops,
	.priv_auto = sizeof(struct pmic_mtk_spmi),
};
