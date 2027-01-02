// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021 MediaTek Inc.
 * Copyright (c) 2025-2026 Collabora Ltd
 * Authors: AngeloGioacchino Del Regno <angelogioacchino.delregno@collabora.com>
 *          Arnaud Ferraris <arnaud.ferraris@collabora.com>
 */

#include <asm/io.h>
#include <clk.h>
#include <dm.h>
#include <dm/device_compat.h>
#include <dm/device-internal.h>
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/iopoll.h>
#include <spmi/spmi.h>

#define SWINF_IDLE		0x00
#define SWINF_WFVLDCLR		0x06
#define GET_SWINF(x)		(((x) >> 1) & 0x7)
#define GET_SWINFERR(x)		(((x) >> 18) & 0x1)

#define PMIF_CMD_EXT_REG_LONG	3

#define PMIF_DELAY_US		2
#define PMIF_TIMEOUT_US		(10 * 1000)

#define PMIF_CHAN_OFFSET	0x5

struct ch_reg {
	u32 ch_sta;
	u32 wdata;
	u32 rdata;
	u32 ch_send;
	u32 ch_rdy;
};

struct pmif_data {
	const u32 *regs;
	u32 soc_chan;
};

struct pmif_bus {
	void __iomem *base;
	struct ch_reg chan;
	const struct pmif_data *data;
	struct clk_bulk clks;
};

enum pmif_regs {
	PMIF_SWINF_0_STA,
	PMIF_SWINF_0_WDATA_31_0,
	PMIF_SWINF_0_RDATA_31_0,
	PMIF_SWINF_0_ACC,
	PMIF_SWINF_0_VLD_CLR,
	PMIF_SWINF_1_STA,
	PMIF_SWINF_1_WDATA_31_0,
	PMIF_SWINF_1_RDATA_31_0,
	PMIF_SWINF_1_ACC,
	PMIF_SWINF_1_VLD_CLR,
	PMIF_SWINF_2_STA,
	PMIF_SWINF_2_WDATA_31_0,
	PMIF_SWINF_2_RDATA_31_0,
	PMIF_SWINF_2_ACC,
	PMIF_SWINF_2_VLD_CLR,
	PMIF_SWINF_3_STA,
	PMIF_SWINF_3_WDATA_31_0,
	PMIF_SWINF_3_RDATA_31_0,
	PMIF_SWINF_3_ACC,
	PMIF_SWINF_3_VLD_CLR,
};

static const u32 mt8195_regs[] = {
	[PMIF_SWINF_0_ACC] = 0x0800,
	[PMIF_SWINF_0_WDATA_31_0] = 0x0804,
	[PMIF_SWINF_0_RDATA_31_0] = 0x0814,
	[PMIF_SWINF_0_VLD_CLR] = 0x0824,
	[PMIF_SWINF_0_STA] = 0x0828,
	[PMIF_SWINF_1_ACC] = 0x0840,
	[PMIF_SWINF_1_WDATA_31_0] = 0x0844,
	[PMIF_SWINF_1_RDATA_31_0] = 0x0854,
	[PMIF_SWINF_1_VLD_CLR] = 0x0864,
	[PMIF_SWINF_1_STA] = 0x0868,
	[PMIF_SWINF_2_ACC] = 0x0880,
	[PMIF_SWINF_2_WDATA_31_0] = 0x0884,
	[PMIF_SWINF_2_RDATA_31_0] = 0x0894,
	[PMIF_SWINF_2_VLD_CLR] = 0x08A4,
	[PMIF_SWINF_2_STA] = 0x08A8,
	[PMIF_SWINF_3_ACC] = 0x08C0,
	[PMIF_SWINF_3_WDATA_31_0] = 0x08C4,
	[PMIF_SWINF_3_RDATA_31_0] = 0x08D4,
	[PMIF_SWINF_3_VLD_CLR] = 0x08E4,
	[PMIF_SWINF_3_STA] = 0x08E8,
};

static u32 pmif_readl(struct pmif_bus *pbus, enum pmif_regs reg)
{
	return readl(pbus->base + pbus->data->regs[reg]);
}

static void pmif_writel(struct pmif_bus *pbus, u32 val, enum pmif_regs reg)
{
	writel(val, pbus->base + pbus->data->regs[reg]);
}

static bool pmif_is_fsm_vldclr(struct pmif_bus *pbus)
{
	u32 reg_rdata = pmif_readl(pbus, pbus->chan.ch_sta);

	return GET_SWINF(reg_rdata) == SWINF_WFVLDCLR;
}

static int pmif_wait_idle(struct udevice *dev, int sid, int reg)
{
	struct pmif_bus *pbus = dev_get_priv(dev);
	struct ch_reg *inf_reg = &pbus->chan;
	int ret, data;

	if (sid > 0xf) {
		dev_err(dev, "Invalid slave id 0x%x\n", sid);
		return -EINVAL;
	}

	if (reg > 0xffff) {
		dev_err(dev, "Invalid register address 0x%x\n", reg);
		return -EINVAL;
	}

	/* Wait for Software Interface FSM state to be IDLE. */
	ret = readl_poll_sleep_timeout(pbus->base + pbus->data->regs[inf_reg->ch_sta],
				       data, GET_SWINF(data) == SWINF_IDLE,
				       PMIF_DELAY_US, PMIF_TIMEOUT_US);
	if (ret < 0) {
		/* set channel ready if the data has transferred */
		if (pmif_is_fsm_vldclr(pbus))
			pmif_writel(pbus, 1, inf_reg->ch_rdy);
		dev_err(dev, "Failed to wait for SWINF_IDLE\n");
		return ret;
	}

	return 0;
}

static int mtk_spmi_bus_read(struct udevice *dev, int sid, int pid, int reg)
{
	struct pmif_bus *pbus = dev_get_priv(dev);
	struct ch_reg *inf_reg = &pbus->chan;
	int ret, data;
	u8 retry = 0;
	u32 cmd;

	ret = pmif_wait_idle(dev, sid, reg);
	if (ret < 0)
		return ret;

	cmd = (PMIF_CMD_EXT_REG_LONG << 30) | (sid << 24) | reg;
	do {
		/* Send the command. */
		pmif_writel(pbus, cmd, inf_reg->ch_send);

		/*
		 * Wait for Software Interface FSM state to be WFVLDCLR or to
		 * return an error.
		 *
		 * If this is WFVLDCLR, read the data and clear the valid flag;
		 * If error or timeout, retry for a maximum of 3 times as a
		 * workaround for an hardware issue.
		 */
		ret = readl_poll_sleep_timeout(pbus->base + pbus->data->regs[inf_reg->ch_sta],
					       data,
					       GET_SWINF(data) == SWINF_WFVLDCLR ||
					       GET_SWINFERR(data),
					       PMIF_DELAY_US, PMIF_TIMEOUT_US / 2);
		if (ret < 0)
			continue;

		if (GET_SWINFERR(data)) {
			ret = -EIO;
			continue;
		}

		break;
	} while (++retry < 3);

	if (ret < 0) {
		dev_err(dev, "Failed to wait for SWINF_WFVLDCLR\n");
		return ret;
	}

	data = (int)(pmif_readl(pbus, inf_reg->rdata) & 0xff);
	pmif_writel(pbus, 1, inf_reg->ch_rdy);

	return data;
}

static int mtk_spmi_bus_write(struct udevice *dev, int sid, int pid, int reg, u8 val)
{
	struct pmif_bus *pbus = dev_get_priv(dev);
	struct ch_reg *inf_reg = &pbus->chan;
	int ret;
	u32 cmd;

	ret = pmif_wait_idle(dev, sid, reg);
	if (ret < 0)
		return ret;

	pmif_writel(pbus, (u32)val, inf_reg->wdata);

	/* Send the command. */
	cmd = (PMIF_CMD_EXT_REG_LONG << 30) | BIT(29) | (sid << 24) | reg;
	pmif_writel(pbus, cmd, inf_reg->ch_send);

	return 0;
}

static const struct pmif_data mt8195_pmif_data = {
	.regs = mt8195_regs,
	.soc_chan = 2,
};

static int mtk_spmi_bus_probe(struct udevice *dev)
{
	struct pmif_data *drv_data = (struct pmif_data *)dev_get_driver_data(dev);
	struct pmif_bus *pbus = dev_get_priv(dev);
	u32 chan_offset;
	int ret;

	pbus->data = drv_data;
	chan_offset = PMIF_CHAN_OFFSET * pbus->data->soc_chan;
	pbus->chan.ch_sta = PMIF_SWINF_0_STA + chan_offset;
	pbus->chan.wdata = PMIF_SWINF_0_WDATA_31_0 + chan_offset;
	pbus->chan.rdata = PMIF_SWINF_0_RDATA_31_0 + chan_offset;
	pbus->chan.ch_send = PMIF_SWINF_0_ACC + chan_offset;
	pbus->chan.ch_rdy = PMIF_SWINF_0_VLD_CLR + chan_offset;

	pbus->base = dev_remap_addr_name(dev, "pmif");
	if (!pbus->base) {
		dev_err(dev, "Failed to map PMIF address\n");
		return -EINVAL;
	}

	ret = clk_get_bulk(dev, &pbus->clks);
	if (ret < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return ret;
	}

	ret = clk_enable_bulk(&pbus->clks);
	if (ret) {
		dev_err(dev, "Failed to enable clocks\n");
		return ret;
	}

	return 0;
}

static const struct udevice_id mtk_spmi_bus_match_table[] = {
	{
		.compatible = "mediatek,mt8195-spmi",
		.data = (unsigned long)&mt8195_pmif_data,
	}, {
		/* sentinel */
	},
};

static const struct dm_spmi_ops mtk_spmi_bus_ops = {
	.read = mtk_spmi_bus_read,
	.write = mtk_spmi_bus_write,
};

U_BOOT_DRIVER(mtk_spmi_bus) = {
	.name = "mtk-spmi-bus",
	.id = UCLASS_SPMI,
	.ops = &mtk_spmi_bus_ops,
	.probe = mtk_spmi_bus_probe,
	.of_match = mtk_spmi_bus_match_table,
	.priv_auto = sizeof(struct pmif_bus),
};

/*
 * Note: This driver doesn't implement nor make use of any feature of the SPMI
 * arbiter. Instead it only processes the arbiter node in order to bind the
 * child busses to the relevant driver.
 */
static int mtk_spmi_arb_bind(struct udevice *dev)
{
	struct pmif_data *drv_data = (struct pmif_data *)dev_get_driver_data(dev);
	struct driver *drv = DM_DRIVER_GET(mtk_spmi_bus);
	ofnode child, node = dev_ofnode(dev);
	int ret;

	ofnode_for_each_subnode(child, node) {
		if (!ofnode_is_enabled(child) || !ofnode_name_eq(child, "spmi"))
			continue;

		/* Bind the subnode to the mtk-spmi-bus driver */
		ret = device_bind_with_driver_data(dev, drv, ofnode_get_name(child),
						   (ulong)drv_data, child, NULL);
		if (ret) {
			dev_err(dev, "Error binding '%s' to driver '%s': %d\n",
				ofnode_get_name(child), drv->name, ret);
			return ret;
		}
	}

	return 0;
}

static const struct udevice_id mtk_spmi_arb_match_table[] = {
	{
		.compatible = "mediatek,mt8196-spmi",
		.data = (unsigned long)&mt8195_pmif_data,
	}, {
		/* sentinel */
	},
};

U_BOOT_DRIVER(mtk_spmi_arb) = {
	.name = "mtk-spmi-arb",
	.id = UCLASS_NOP,
	.bind = mtk_spmi_arb_bind,
	.of_match = mtk_spmi_arb_match_table,
};
