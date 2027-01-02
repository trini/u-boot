// SPDX-License-Identifier: GPL-2.0+
/*
 * Layerscape pad muxes: fields of the RCW, changed at runtime.
 *
 * Same binding and same tables as the Linux driver,
 * drivers/pinctrl/freescale/pinctrl-layerscape-rcw.c. There the RCW is
 * overridden through fsl-guts: U-Boot has no such driver, so the override
 * is done here, in the same way.
 *
 * Copyright 2026 Free Mobile - Vincent Jardin
 */

#include <dm.h>
#include <dm/device_compat.h>
#include <dm/pinctrl.h>
#include <mapmem.h>
#include <asm/io.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/iopoll.h>
#include <linux/string.h>

/* RCWSRn and RCWCRn are at the same offset of the two views of DCFG */
#define RCW_PMUX_RCWSR1		0x100
#define RCW_PMUX_RCW_WORDS	32
#define RCW_PMUX_TIMEOUT_US	20
#define RCW_PMUX_MAX_FUNCS	32

struct rcw_pmux_func {
	const char *name;
	u8 val;
};

struct rcw_pmux_group {
	const char *name;
	u8 rcwsr; /* one-based, as in RCWSR12 */
	u8 shift;
	u8 width;
	const struct rcw_pmux_func *funcs;
	u8 nfuncs;
};

/* The pad-mux groups of a SoC, one per field of its RCW */
struct rcw_pmux_soc {
	const struct rcw_pmux_group *groups;
	unsigned int ngroups;
};

#define RCW_PMUX_FUNC(_name, _val)	{ .name = _name, .val = _val }
#define RCW_PMUX_GROUP(_name, _rcwsr, _shift, _width, _funcs)		\
	{								\
		.name = _name, .rcwsr = _rcwsr,				\
		.shift = _shift, .width = _width,			\
		.funcs = _funcs, .nfuncs = ARRAY_SIZE(_funcs),		\
	}

/* LX2160A: RCWSR12..14 and RCWSR27 */
static const struct rcw_pmux_func lx2160a_iic2_funcs[] = {
	RCW_PMUX_FUNC("i2c", 0), RCW_PMUX_FUNC("gpio", 1),
	RCW_PMUX_FUNC("flextimer", 2), RCW_PMUX_FUNC("sdhc", 6),
};

static const struct rcw_pmux_func lx2160a_iic3_funcs[] = {
	RCW_PMUX_FUNC("i2c", 0), RCW_PMUX_FUNC("gpio", 1),
	RCW_PMUX_FUNC("can", 2), RCW_PMUX_FUNC("evt", 6),
};

static const struct rcw_pmux_func lx2160a_iic5_funcs[] = {
	RCW_PMUX_FUNC("i2c", 0), RCW_PMUX_FUNC("gpio", 1),
	RCW_PMUX_FUNC("sdhc-clk", 2), RCW_PMUX_FUNC("spi", 3),
};

static const struct rcw_pmux_func lx2160a_iic6_funcs[] = {
	RCW_PMUX_FUNC("i2c", 0), RCW_PMUX_FUNC("gpio", 1),
	RCW_PMUX_FUNC("sdhc-clk", 2),
};

static const struct rcw_pmux_func lx2160a_xspi1_funcs[] = {
	RCW_PMUX_FUNC("flexspi", 0), RCW_PMUX_FUNC("gpio", 1),
};

static const struct rcw_pmux_func lx2160a_sdhc1_base_funcs[] = {
	RCW_PMUX_FUNC("sdhc", 0), RCW_PMUX_FUNC("gpio", 1),
	RCW_PMUX_FUNC("spi", 2), RCW_PMUX_FUNC("sdhc-spi", 3),
	RCW_PMUX_FUNC("sdhc-data4", 4),
};

static const struct rcw_pmux_func lx2160a_sdhc1_dir_funcs[] = {
	RCW_PMUX_FUNC("sdhc", 0), RCW_PMUX_FUNC("gpio", 1),
	RCW_PMUX_FUNC("spi", 3), RCW_PMUX_FUNC("sdhc-data", 4),
};

static const struct rcw_pmux_func lx2160a_sdhc2_data74_funcs[] = {
	RCW_PMUX_FUNC("sdhc", 0), RCW_PMUX_FUNC("gpio", 1),
	RCW_PMUX_FUNC("i2c", 2), RCW_PMUX_FUNC("flexspi", 6),
};

static const struct rcw_pmux_func lx2160a_sdhc2_base_funcs[] = {
	RCW_PMUX_FUNC("sdhc", 0), RCW_PMUX_FUNC("gpio", 1),
	RCW_PMUX_FUNC("spi", 2), RCW_PMUX_FUNC("flexspi", 6),
};

static const struct rcw_pmux_func lx2160a_uart_funcs[] = {
	RCW_PMUX_FUNC("uart", 0), RCW_PMUX_FUNC("gpio", 1),
};

static const struct rcw_pmux_func lx2160a_uart1_rtscts_funcs[] = {
	RCW_PMUX_FUNC("uart", 0), RCW_PMUX_FUNC("gpio", 1),
	RCW_PMUX_FUNC("uart3", 2),
};

static const struct rcw_pmux_func lx2160a_uart2_rtscts_funcs[] = {
	RCW_PMUX_FUNC("uart", 0), RCW_PMUX_FUNC("gpio", 1),
	RCW_PMUX_FUNC("uart4", 2),
};

static const struct rcw_pmux_func lx2160a_irq_funcs[] = {
	RCW_PMUX_FUNC("irq", 0), RCW_PMUX_FUNC("gpio", 1),
};

static const struct rcw_pmux_func lx2160a_irq_flextimer_funcs[] = {
	RCW_PMUX_FUNC("irq", 0), RCW_PMUX_FUNC("gpio", 1),
	RCW_PMUX_FUNC("flextimer", 2),
};

static const struct rcw_pmux_func lx2160a_evt_funcs[] = {
	RCW_PMUX_FUNC("evt", 0), RCW_PMUX_FUNC("gpio", 1),
	RCW_PMUX_FUNC("flextimer", 2),
};

static const struct rcw_pmux_func lx2160a_clk_out_funcs[] = {
	RCW_PMUX_FUNC("clk-out", 0), RCW_PMUX_FUNC("gpio", 1),
	RCW_PMUX_FUNC("flextimer", 2),
};

static const struct rcw_pmux_func lx2160a_asleep_funcs[] = {
	RCW_PMUX_FUNC("asleep", 0), RCW_PMUX_FUNC("gpio", 1),
	RCW_PMUX_FUNC("evt", 2),
};

static const struct rcw_pmux_func lx2160a_reset_req_funcs[] = {
	RCW_PMUX_FUNC("reset-req", 0), RCW_PMUX_FUNC("gpio", 1),
};

static const struct rcw_pmux_func lx2160a_iic1_funcs[] = {
	RCW_PMUX_FUNC("i2c", 0), RCW_PMUX_FUNC("gpio", 1),
};

static const struct rcw_pmux_func lx2160a_ec1_funcs[] = {
	RCW_PMUX_FUNC("rgmii", 0), RCW_PMUX_FUNC("gpio", 1),
};

static const struct rcw_pmux_func lx2160a_ec2_funcs[] = {
	RCW_PMUX_FUNC("rgmii", 0), RCW_PMUX_FUNC("gpio", 1),
	RCW_PMUX_FUNC("tsec-1588", 2),
};

static const struct rcw_pmux_func lx2160a_usb_ext_funcs[] = {
	RCW_PMUX_FUNC("usb", 0), RCW_PMUX_FUNC("gpio", 1),
};

static const struct rcw_pmux_func lx2160a_gtx_clk_funcs[] = {
	RCW_PMUX_FUNC("gtx-clk", 0), RCW_PMUX_FUNC("gpio", 1),
};

static const struct rcw_pmux_func lx2160a_sdhc1_ds_funcs[] = {
	RCW_PMUX_FUNC("sdhc", 0), RCW_PMUX_FUNC("gpio", 1),
	RCW_PMUX_FUNC("spi", 2),
};

static const struct rcw_pmux_group lx2160a_groups[] = {
	/* RCWSR12 */
	RCW_PMUX_GROUP("iic2", 12, 0, 3, lx2160a_iic2_funcs),
	RCW_PMUX_GROUP("iic3", 12, 3, 3, lx2160a_iic3_funcs),
	RCW_PMUX_GROUP("iic4", 12, 6, 3, lx2160a_iic3_funcs),
	RCW_PMUX_GROUP("iic5", 12, 9, 3, lx2160a_iic5_funcs),
	RCW_PMUX_GROUP("iic6", 12, 12, 3, lx2160a_iic6_funcs),
	RCW_PMUX_GROUP("xspi1-data74", 12, 15, 3, lx2160a_xspi1_funcs),
	RCW_PMUX_GROUP("xspi1-data30", 12, 18, 3, lx2160a_xspi1_funcs),
	RCW_PMUX_GROUP("xspi1-base", 12, 21, 3, lx2160a_xspi1_funcs),
	RCW_PMUX_GROUP("sdhc1-base", 12, 24, 3, lx2160a_sdhc1_base_funcs),
	RCW_PMUX_GROUP("sdhc1-dir", 12, 27, 3, lx2160a_sdhc1_dir_funcs),
	/* RCWSR13 */
	RCW_PMUX_GROUP("sdhc2-data74", 13, 0, 3, lx2160a_sdhc2_data74_funcs),
	RCW_PMUX_GROUP("sdhc2-base", 13, 3, 3, lx2160a_sdhc2_base_funcs),
	RCW_PMUX_GROUP("uart1-soutsin", 13, 6, 3, lx2160a_uart_funcs),
	RCW_PMUX_GROUP("uart1-rtscts", 13, 9, 3, lx2160a_uart1_rtscts_funcs),
	RCW_PMUX_GROUP("uart2-soutsin", 13, 12, 3, lx2160a_uart_funcs),
	RCW_PMUX_GROUP("uart2-rtscts", 13, 15, 3, lx2160a_uart2_rtscts_funcs),
	RCW_PMUX_GROUP("irq11-8", 13, 18, 3, lx2160a_irq_funcs),
	RCW_PMUX_GROUP("irq7-4", 13, 21, 3, lx2160a_irq_flextimer_funcs),
	RCW_PMUX_GROUP("irq3-0", 13, 24, 3, lx2160a_irq_flextimer_funcs),
	RCW_PMUX_GROUP("evt4-3", 13, 27, 3, lx2160a_evt_funcs),
	/* RCWSR14 */
	RCW_PMUX_GROUP("evt2-0", 14, 0, 3, lx2160a_evt_funcs),
	RCW_PMUX_GROUP("clk-out", 14, 3, 3, lx2160a_clk_out_funcs),
	RCW_PMUX_GROUP("asleep", 14, 6, 3, lx2160a_asleep_funcs),
	RCW_PMUX_GROUP("reset-req", 14, 9, 1, lx2160a_reset_req_funcs),
	RCW_PMUX_GROUP("iic1", 14, 10, 1, lx2160a_iic1_funcs),
	/* RCWSR27 */
	RCW_PMUX_GROUP("ec1", 27, 0, 2, lx2160a_ec1_funcs),
	RCW_PMUX_GROUP("ec2", 27, 2, 2, lx2160a_ec2_funcs),
	RCW_PMUX_GROUP("usb-ext", 27, 4, 1, lx2160a_usb_ext_funcs),
	RCW_PMUX_GROUP("gtx-clk", 27, 5, 1, lx2160a_gtx_clk_funcs),
	RCW_PMUX_GROUP("sdhc1-ds", 27, 6, 2, lx2160a_sdhc1_ds_funcs),
};

static const struct rcw_pmux_soc lx2160a_soc = {
	.groups = lx2160a_groups,
	.ngroups = ARRAY_SIZE(lx2160a_groups),
};

struct rcw_pmux {
	const struct rcw_pmux_soc *soc;
	void __iomem *rcwsr; /* CCSR view of DCFG: the status registers */
	void __iomem *rcwcr; /* DCSR view of DCFG: the override registers */
	const char *funcs[RCW_PMUX_MAX_FUNCS];
	unsigned int nfuncs;
};

static u32 rcw_pmux_group_mask(const struct rcw_pmux_group *group)
{
	return GENMASK(group->shift + group->width - 1, group->shift);
}

static const struct rcw_pmux_func *
rcw_pmux_find_func(const struct rcw_pmux_group *group, const char *name)
{
	unsigned int i;

	for (i = 0; i < group->nfuncs; i++) {
		if (!strcmp(group->funcs[i].name, name))
			return &group->funcs[i];
	}

	return NULL;
}

static u32 rcw_pmux_offset(unsigned int rcwsr)
{
	return RCW_PMUX_RCWSR1 + (rcwsr - 1) * 4;
}

/*
 * Override fields of the RCW, as fsl_guts_pmux_override() does in Linux.
 * The fields outside @mask keep the value the status register shows: the
 * override register reads 0 until written. It is written and the status
 * register polled until it shows the result.
 */
static int rcw_pmux_override(struct udevice *dev, unsigned int rcwsr, u32 val,
			     u32 mask)
{
	struct rcw_pmux *pmux = dev_get_priv(dev);
	u32 off = rcw_pmux_offset(rcwsr);
	u32 rcwcr, cur;
	int ret;

	rcwcr = readl(pmux->rcwsr + off) & ~mask;
	rcwcr |= val & mask;
	writel(rcwcr, pmux->rcwcr + off);

	ret = readl_poll_timeout(pmux->rcwsr + off, cur, cur == rcwcr,
				 RCW_PMUX_TIMEOUT_US);
	if (ret)
		dev_err(dev, "RCWSR%u reads 0x%08x after the override 0x%08x\n",
			rcwsr, cur, rcwcr);

	return ret;
}

/* A group is one field of the RCW: it is the pin of the pinctrl uclass */
static int rcw_pmux_get_pins_count(struct udevice *dev)
{
	struct rcw_pmux *pmux = dev_get_priv(dev);

	return pmux->soc->ngroups;
}

static const char *rcw_pmux_get_pin_name(struct udevice *dev,
					 unsigned int selector)
{
	struct rcw_pmux *pmux = dev_get_priv(dev);

	return pmux->soc->groups[selector].name;
}

static int rcw_pmux_get_functions_count(struct udevice *dev)
{
	struct rcw_pmux *pmux = dev_get_priv(dev);

	return pmux->nfuncs;
}

static const char *rcw_pmux_get_function_name(struct udevice *dev,
					      unsigned int selector)
{
	struct rcw_pmux *pmux = dev_get_priv(dev);

	return pmux->funcs[selector];
}

static int rcw_pmux_group_set(struct udevice *dev, unsigned int gsel,
			      unsigned int fsel)
{
	struct rcw_pmux *pmux = dev_get_priv(dev);
	const struct rcw_pmux_group *group = &pmux->soc->groups[gsel];
	const char *name = pmux->funcs[fsel];
	const struct rcw_pmux_func *mux;
	u32 mask;

	mux = rcw_pmux_find_func(group, name);
	if (!mux) {
		dev_err(dev, "%s has no %s function\n", group->name, name);
		return -EINVAL;
	}

	mask = rcw_pmux_group_mask(group);

	return rcw_pmux_override(dev, group->rcwsr, field_prep(mask, mux->val),
				 mask);
}

static int rcw_pmux_get_pin_muxing(struct udevice *dev, unsigned int selector,
				   char *buf, int size)
{
	struct rcw_pmux *pmux = dev_get_priv(dev);
	const struct rcw_pmux_group *group = &pmux->soc->groups[selector];
	unsigned int i;
	u32 val;

	val = field_get(rcw_pmux_group_mask(group),
			readl(pmux->rcwsr + rcw_pmux_offset(group->rcwsr)));
	for (i = 0; i < group->nfuncs; i++) {
		if (group->funcs[i].val == val) {
			snprintf(buf, size, "%s", group->funcs[i].name);
			return 0;
		}
	}
	snprintf(buf, size, "0x%x", val);

	return 0;
}

static const struct pinctrl_ops rcw_pmux_ops = {
	.get_pins_count = rcw_pmux_get_pins_count,
	.get_pin_name = rcw_pmux_get_pin_name,
	.get_groups_count = rcw_pmux_get_pins_count,
	.get_group_name = rcw_pmux_get_pin_name,
	.get_functions_count = rcw_pmux_get_functions_count,
	.get_function_name = rcw_pmux_get_function_name,
	.pinmux_group_set = rcw_pmux_group_set,
	.get_pin_muxing = rcw_pmux_get_pin_muxing,
	.set_state = pinctrl_generic_set_state,
};

/* The functions of the SoC, each one once, in the order of its groups */
static int rcw_pmux_add_functions(struct rcw_pmux *pmux)
{
	const struct rcw_pmux_soc *soc = pmux->soc;
	const struct rcw_pmux_group *group;
	unsigned int i, j, k;

	for (i = 0; i < soc->ngroups; i++) {
		group = &soc->groups[i];
		for (j = 0; j < group->nfuncs; j++) {
			const char *name = group->funcs[j].name;

			/* already added from an earlier group? */
			for (k = 0; k < i; k++) {
				if (rcw_pmux_find_func(&soc->groups[k], name))
					break;
			}
			if (k < i)
				continue;

			if (pmux->nfuncs == RCW_PMUX_MAX_FUNCS)
				return -ENOSPC;
			pmux->funcs[pmux->nfuncs++] = name;
		}
	}

	return 0;
}

static int rcw_pmux_probe(struct udevice *dev)
{
	struct rcw_pmux *pmux = dev_get_priv(dev);
	struct udevice *dcfg = dev_get_parent(dev);
	fdt_size_t len = RCW_PMUX_RCWSR1 + RCW_PMUX_RCW_WORDS * 4;
	fdt_addr_t ccsr, dcsr;

	pmux->soc = (const struct rcw_pmux_soc *)dev_get_driver_data(dev);
	if (!pmux->soc)
		return -ENODEV;

	/* As for fsl-guts in Linux: the CCSR, then the DCSR view of DCFG */
	ccsr = dev_read_addr_index(dcfg, 0);
	dcsr = dev_read_addr_index(dcfg, 1);
	if (ccsr == FDT_ADDR_T_NONE || dcsr == FDT_ADDR_T_NONE) {
		dev_err(dev, "the dcfg node needs its DCSR reg\n");
		return -ENODEV;
	}

	pmux->rcwsr = map_physmem(ccsr, len, MAP_NOCACHE);
	pmux->rcwcr = map_physmem(dcsr, len, MAP_NOCACHE);
	if (!pmux->rcwsr || !pmux->rcwcr)
		return -ENOMEM;

	return rcw_pmux_add_functions(pmux);
}

static const struct udevice_id rcw_pmux_ids[] = {
	{ .compatible = "fsl,lx2160a-rcw-pinmux", .data = (ulong)&lx2160a_soc },
	{ }
};

U_BOOT_DRIVER(layerscape_rcw_pinmux) = {
	.name = "layerscape-rcw-pinmux",
	.id = UCLASS_PINCTRL,
	.of_match = rcw_pmux_ids,
	.priv_auto = sizeof(struct rcw_pmux),
	.ops = &rcw_pmux_ops,
	.probe = rcw_pmux_probe,
};
