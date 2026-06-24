// SPDX-License-Identifier: GPL-2.0
/*
 * PCIe host controller driver for Samsung Exynos SoCs
 *
 * Copyright (C) 2013-2020 Samsung Electronics Co., Ltd.
 *		https://www.samsung.com
 *
 * Author: Jingoo Han <jg1.han@samsung.com>
 *	   Jaehoon Chung <jh80.chung@samsung.com>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/phy/phy.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>

#include "pcie-designware.h"

#define to_exynos_pcie(x)	dev_get_drvdata((x)->dev)

/* PCIe ELBI registers */
#define PCIE_IRQ_PULSE			0x000
#define IRQ_INTA_ASSERT			BIT(0)
#define IRQ_INTB_ASSERT			BIT(2)
#define IRQ_INTC_ASSERT			BIT(4)
#define IRQ_INTD_ASSERT			BIT(6)
#define PCIE_IRQ_LEVEL			0x004
#define PCIE_IRQ_SPECIAL		0x008
#define PCIE_IRQ_EN_PULSE		0x00c
#define PCIE_IRQ_EN_LEVEL		0x010
#define PCIE_IRQ_EN_SPECIAL		0x014
#define PCIE_SW_WAKE			0x018
#define PCIE_BUS_EN			BIT(1)
#define PCIE_CORE_RESET			0x01c
#define PCIE_CORE_RESET_ENABLE		BIT(0)
#define PCIE_STICKY_RESET		0x020
#define PCIE_NONSTICKY_RESET		0x024
#define PCIE_APP_INIT_RESET		0x028
#define PCIE_APP_LTSSM_ENABLE		0x02c
#define ZUMA_PCIE_APP_LTSSM_ENABLE	0x054
#define PCIE_APP_XFER_PENDING		0x074
#define PCIE_ELBI_RDLH_LINKUP		0x074
#define ZUMA_PCIE_ELBI_RDLH_LINKUP	0x2c8
#define PCIE_ELBI_LTSSM_STATE_MASK	GENMASK(5, 0)
#define PCIE_ELBI_XMLH_LINKUP		BIT(4)
#define PCIE_ELBI_LTSSM_ENABLE		0x1
#define PCIE_ELBI_SLV_AWMISC		0x11c
#define PCIE_ELBI_SLV_ARMISC		0x120
#define PCIE_ELBI_SLV_DBI_ENABLE	BIT(21)
#define PCIE_LINKDOWN_RST_CTRL_SEL	0x3a0
#define PCIE_LINKDOWN_RST_MANUAL	BIT(1)
#define PCIE_QCH_SEL			0x3a8
#define CLOCK_GATING_PMU_MASK		GENMASK(11, 8)
#define CLOCK_GATING_APB_MASK		GENMASK(7, 4)
#define CLOCK_GATING_AXI_MASK		GENMASK(3, 0)
#define PCIE_APP_REQ_EXIT_L1_MODE	0x3bc
#define APP_REQ_EXIT_L1_MODE		BIT(0)
#define L1_REQ_NAK_CONTROL_MASTER	BIT(4)
#define PCIE_MSTR_PEND_SEL_NAK		0x474
#define NACK_ENABLE			BIT(0)
#define PCIE_DBI_L1_EXIT_DISABLE	0x1078
#define DBI_L1_EXIT_DISABLE		BIT(0)
#define ZUMA_PCIE_SW_WAKE		0x3d4

#define ZUMA_WLAN_PWR_DELAY_US		100000
#define ZUMA_WLAN_OFF_DELAY_US		20000
#define ZUMA_LINKUP_POLL_MAX		5000
#define ZUMA_LINKUP_RETRY_MAX		3
#define ZUMA_PMU_LINKUP_REQ_MASK	BIT(10)
#define ZUMA_PMU_PCIE_PHY_OFFSET	0x3ec8
#define ZUMA_UDBG_LINK_CTRL		0xc800

struct exynos_pcie {
	struct dw_pcie			pci;
	struct clk_bulk_data		*clks;
	struct phy			*phy;
	struct regulator_bulk_data	supplies[2];
	struct regmap			*pmureg;
	void __iomem			*soc_base;
	void __iomem			*udbg_base;
	void __iomem			*phy_base;
	void __iomem			*phy_pcs_base;
	struct gpio_desc		*perst_gpio;
	struct gpio_desc		*wlan_gpio;
	u32				perst_delay_us;
	bool				is_zuma;
};

static void exynos_pcie_writel(void __iomem *base, u32 val, u32 reg)
{
	writel(val, base + reg);
}

static u32 exynos_pcie_readl(void __iomem *base, u32 reg)
{
	return readl(base + reg);
}

static int exynos_pcie_zuma_pre_ltssm(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;
	int ret;
	u32 val;

	ret = regmap_update_bits(ep->pmureg, ZUMA_PMU_PCIE_PHY_OFFSET,
				 ZUMA_PMU_LINKUP_REQ_MASK,
				 ZUMA_PMU_LINKUP_REQ_MASK);
	if (ret)
		return ret;

	writel(0x421, ep->udbg_base + ZUMA_UDBG_LINK_CTRL);

	val = exynos_pcie_readl(pci->elbi_base, PCIE_APP_REQ_EXIT_L1_MODE);
	val |= APP_REQ_EXIT_L1_MODE | L1_REQ_NAK_CONTROL_MASTER;
	exynos_pcie_writel(pci->elbi_base, val, PCIE_APP_REQ_EXIT_L1_MODE);

	exynos_pcie_writel(pci->elbi_base, PCIE_LINKDOWN_RST_MANUAL,
			   PCIE_LINKDOWN_RST_CTRL_SEL);
	exynos_pcie_writel(pci->elbi_base, 1, PCIE_APP_XFER_PENDING);

	val = exynos_pcie_readl(pci->elbi_base, PCIE_QCH_SEL);
	val &= ~(CLOCK_GATING_PMU_MASK | CLOCK_GATING_APB_MASK |
		 CLOCK_GATING_AXI_MASK);
	exynos_pcie_writel(pci->elbi_base, val, PCIE_QCH_SEL);

	exynos_pcie_writel(pci->elbi_base, NACK_ENABLE,
			   PCIE_MSTR_PEND_SEL_NAK);
	exynos_pcie_writel(pci->elbi_base, DBI_L1_EXIT_DISABLE,
			   PCIE_DBI_L1_EXIT_DISABLE);

	return 0;
}

static void exynos_pcie_zuma_post_link(struct exynos_pcie *ep)
{
	exynos_pcie_writel(ep->pci.elbi_base, 0, PCIE_APP_XFER_PENDING);
}

static bool exynos_pcie_zuma_wait_bit(void __iomem *base, u32 reg, u32 bit)
{
	int count;

	for (count = 0; count < 10000; count++) {
		if (readl(base + reg) & BIT(bit))
			return true;
		udelay(10);
	}

	return false;
}

static int exynos_pcie_zuma_phy_config(struct exynos_pcie *ep)
{
	struct device *dev = ep->pci.dev;
	void __iomem *elbi = ep->pci.elbi_base;
	void __iomem *phy = ep->phy_base;
	void __iomem *pcs = ep->phy_pcs_base;
	u32 val;

	if (!phy || !pcs || !ep->soc_base || !ep->udbg_base)
		return -ENODEV;

	writel(0x15, ep->soc_base + 0x4000);

	/* Release and select the channel-1 external PLL. */
	writel(0x3, phy + 0x32c);

	val = readl(ep->udbg_base + 0xc700) | BIT(0);
	writel(val, ep->udbg_base + 0xc700);
	val = readl(ep->udbg_base + 0xc700) & ~BIT(1);
	writel(val, ep->udbg_base + 0xc700);

	if (!exynos_pcie_zuma_wait_bit(ep->udbg_base, 0xc734, 2)) {
		dev_err(dev, "external PCIe PLL did not lock\n");
		writel(0, phy + 0x32c);
		return -ETIMEDOUT;
	}

	val = readl(ep->soc_base + 0x4004);
	val &= ~BIT(2);
	val |= GENMASK(5, 4);
	writel(val, ep->soc_base + 0x4004);

	/* Root-complex mode and Zuma PMA reset sequence. */
	writel(0x4, elbi + 0x80);
	writel(0xf, elbi + 0x3a4);
	writel(0xd, elbi + 0x3a4);
	udelay(10);
	writel(0xf, elbi + 0x3a4);
	udelay(10);

	writel(1, elbi + 0x1404);
	writel(1, elbi + 0x1408);
	writel(1, elbi + 0x1400);
	writel(0, elbi + 0x1404);
	writel(0, elbi + 0x1408);
	writel(0, elbi + 0x1400);
	writel(1, elbi + 0x3d8);

	/* Zuma GEN3A one-lane PMA calibration. */
	writel(0x88, phy + 0x0000);
	writel(0x01, phy + 0x0018);
	writel(0x66, phy + 0x001c);
	writel(0x3c, phy + 0x002c);
	writel(0x04, phy + 0x0040);
	writel(0x00, phy + 0x01f4);
	writel(0x03, phy + 0x0204);
	writel(0x1f, phy + 0x02d4);
	writel(0xc0, phy + 0x0344);
	writel(0x10, phy + 0x0358);
	writel(0x80, phy + 0x0510);
	writel(0x5b, phy + 0x0514);
	writel(0x11, phy + 0x051c);
	writel(0x02, phy + 0x0590);
	writel(0x0c, phy + 0x0608);
	writel(0x0f, phy + 0x060c);
	writel(0x0f, phy + 0x0610);
	writel(0x0f, phy + 0x0614);
	writel(0x0f, phy + 0x0618);
	writel(0x11, phy + 0x0624);
	writel(0x0e, phy + 0x062c);
	writel(0x0f, phy + 0x0630);
	writel(0x23, phy + 0x0644);
	writel(0x03, phy + 0x0688);
	writel(0x53, phy + 0x06d0);
	writel(0x28, phy + 0x06d4);
	writel(0x08, phy + 0x0730);
	writel(0x64, phy + 0x0788);
	writel(0x64, phy + 0x078c);
	writel(0x50, phy + 0x0790);
	writel(0x50, phy + 0x0794);
	writel(0xb0, phy + 0x07f8);
	writel(0x05, phy + 0x0944);
	writel(0x05, phy + 0x0948);
	writel(0x05, phy + 0x094c);
	writel(0x05, phy + 0x0950);

	writel(0x04, phy + 0x1140);
	writel(0x04, phy + 0x1144);
	writel(0x04, phy + 0x1148);
	writel(0x02, phy + 0x114c);
	writel(0x00, phy + 0x1150);
	writel(0x00, phy + 0x1154);
	writel(0x00, phy + 0x1158);
	writel(0x00, phy + 0x115c);
	writel(0x1c, phy + 0x12cc);
	writel(0x6c, phy + 0x12dc);
	writel(0x29, phy + 0x130c);
	writel(0x23, phy + 0x1340);
	writel(0x2f, phy + 0x13b4);
	writel(0x05, phy + 0x1a64);
	writel(0x05, phy + 0x1a68);
	writel(0x05, phy + 0x1a84);
	writel(0x05, phy + 0x1a88);
	writel(0x00, phy + 0x1a98);
	writel(0x00, phy + 0x1a9c);
	writel(0x07, phy + 0x1aa8);
	writel(0x00, phy + 0x1ab8);
	writel(0x00, phy + 0x1abc);
	writel(0x90, phy + 0x1af8);
	writel(0x02, phy + 0x1b20);
	writel(0x03, phy + 0x1b34);
	writel(0x03, phy + 0x1bb0);
	writel(0x03, phy + 0x1bb4);
	writel(0x06, phy + 0x1bc0);
	writel(0x06, phy + 0x1bc4);
	writel(0x01, phy + 0x1be8);
	writel(0x04, phy + 0x1bf8);
	writel(0x00, phy + 0x1c98);
	writel(0x81, phy + 0x1ca4);

	val = readl(phy + 0x1350) | BIT(0);
	writel(val, phy + 0x1350);

	/* PCS timers and BCM4390-specific settings. */
	writel(0x100b0604, pcs + 0x190);
	writel(0x000700d5, pcs + 0x154);
	writel(0x16400000, pcs + 0x100);
	writel(0x08600000, pcs + 0x104);
	writel(0x01600202, pcs + 0x110);
	writel(0x18500000, pcs + 0x114);
	writel(0x60700000, pcs + 0x124);
	writel(0x00000007, pcs + 0x174);
	writel(0x00000100, pcs + 0x178);
	writel(0x00000700, pcs + 0x17c);

	/* Release PMA reset. */
	writel(1, elbi + 0x1404);
	udelay(10);
	writel(1, elbi + 0x1408);
	writel(1, elbi + 0x1400);

	writel(0, phy + 0x32c);

	return 0;
}

static void exynos_pcie_sideband_dbi_w_mode(struct exynos_pcie *ep, bool on)
{
	struct dw_pcie *pci = &ep->pci;
	u32 val;

	val = exynos_pcie_readl(pci->elbi_base, PCIE_ELBI_SLV_AWMISC);
	if (on)
		val |= PCIE_ELBI_SLV_DBI_ENABLE;
	else
		val &= ~PCIE_ELBI_SLV_DBI_ENABLE;
	exynos_pcie_writel(pci->elbi_base, val, PCIE_ELBI_SLV_AWMISC);
}

static void exynos_pcie_sideband_dbi_r_mode(struct exynos_pcie *ep, bool on)
{
	struct dw_pcie *pci = &ep->pci;
	u32 val;

	val = exynos_pcie_readl(pci->elbi_base, PCIE_ELBI_SLV_ARMISC);
	if (on)
		val |= PCIE_ELBI_SLV_DBI_ENABLE;
	else
		val &= ~PCIE_ELBI_SLV_DBI_ENABLE;
	exynos_pcie_writel(pci->elbi_base, val, PCIE_ELBI_SLV_ARMISC);
}

static void exynos_pcie_assert_core_reset(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;
	u32 val;

	val = exynos_pcie_readl(pci->elbi_base, PCIE_CORE_RESET);
	val &= ~PCIE_CORE_RESET_ENABLE;
	exynos_pcie_writel(pci->elbi_base, val, PCIE_CORE_RESET);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_STICKY_RESET);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_NONSTICKY_RESET);
}

static void exynos_pcie_deassert_core_reset(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;
	u32 val;

	val = exynos_pcie_readl(pci->elbi_base, PCIE_CORE_RESET);
	val |= PCIE_CORE_RESET_ENABLE;

	exynos_pcie_writel(pci->elbi_base, val, PCIE_CORE_RESET);
	exynos_pcie_writel(pci->elbi_base, 1, PCIE_STICKY_RESET);
	exynos_pcie_writel(pci->elbi_base, 1, PCIE_NONSTICKY_RESET);
	exynos_pcie_writel(pci->elbi_base, 1, PCIE_APP_INIT_RESET);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_APP_INIT_RESET);
}

static int exynos_pcie_zuma_prog_mem_atu(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct resource_entry *entry;
	struct dw_pcie_ob_atu_cfg atu = {
		.index = 1,
		.type = PCIE_ATU_TYPE_MEM,
	};

	entry = resource_list_first_type(&pp->bridge->windows, IORESOURCE_MEM);
	if (!entry)
		return -ENODEV;

	atu.parent_bus_addr = entry->res->start;
	atu.pci_addr = entry->res->start - entry->offset;
	atu.size = resource_size(entry->res);

	return dw_pcie_prog_outbound_atu(pci, &atu);
}

static int exynos_pcie_start_link(struct dw_pcie *pci)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);
	u32 val;
	int attempt;
	int poll;
	int ret;

	if (!ep->is_zuma)
		goto enable_ltssm;

	if (ep->wlan_gpio) {
		gpiod_set_value_cansleep(ep->wlan_gpio, 0);
		usleep_range(ZUMA_WLAN_OFF_DELAY_US,
			     ZUMA_WLAN_OFF_DELAY_US + 5000);
		gpiod_set_value_cansleep(ep->wlan_gpio, 1);
		usleep_range(ZUMA_WLAN_PWR_DELAY_US,
			     ZUMA_WLAN_PWR_DELAY_US + 10000);
		dev_info(pci->dev, "BCM4390 power enabled\n");
	}

	for (attempt = 0; attempt < ZUMA_LINKUP_RETRY_MAX; attempt++) {
		exynos_pcie_writel(pci->elbi_base, 0,
				   ZUMA_PCIE_APP_LTSSM_ENABLE);

		if (ep->perst_gpio)
			gpiod_set_value_cansleep(ep->perst_gpio, 1);
		usleep_range(2000, 3000);

		ret = exynos_pcie_zuma_pre_ltssm(ep);
		if (ret)
			return ret;

		ret = exynos_pcie_zuma_phy_config(ep);
		if (ret)
			return ret;

		/*
		 * Zuma PHY calibration includes a soft power reset which clears
		 * the DWC DBI configuration installed by dw_pcie_host_init().
		 * Restore the Root Complex class, bus numbers, command register
		 * and outbound windows before releasing the endpoint from PERST#.
		 */
		ret = dw_pcie_setup_rc(&pci->pp);
		if (ret)
			return ret;

		ret = exynos_pcie_zuma_prog_mem_atu(&pci->pp);
		if (ret)
			return ret;

		if (ep->perst_gpio) {
			gpiod_set_value_cansleep(ep->perst_gpio, 0);
			usleep_range(ep->perst_delay_us,
				     ep->perst_delay_us + 2000);
		}

		val = exynos_pcie_readl(pci->elbi_base, ZUMA_PCIE_SW_WAKE);
		val &= ~PCIE_BUS_EN;
		exynos_pcie_writel(pci->elbi_base, val, ZUMA_PCIE_SW_WAKE);
		exynos_pcie_writel(pci->elbi_base, PCIE_ELBI_LTSSM_ENABLE,
				   ZUMA_PCIE_APP_LTSSM_ENABLE);

		for (poll = 0; poll < ZUMA_LINKUP_POLL_MAX; poll++) {
			val = exynos_pcie_readl(pci->elbi_base,
						ZUMA_PCIE_ELBI_RDLH_LINKUP);
			if ((val & PCIE_ELBI_LTSSM_STATE_MASK) == 0x11) {
				dev_info(pci->dev,
					 "PCIe link up after attempt %d\n",
					 attempt + 1);
				return 0;
			}
			usleep_range(10, 12);
		}

		dev_warn(pci->dev,
			 "PCIe link attempt %d failed, LTSSM=0x%x\n",
			 attempt + 1,
			 (u32)(val & PCIE_ELBI_LTSSM_STATE_MASK));
	}

	return -ETIMEDOUT;

enable_ltssm:
	val = exynos_pcie_readl(pci->elbi_base, PCIE_SW_WAKE);
	val &= ~PCIE_BUS_EN;
	exynos_pcie_writel(pci->elbi_base, val, PCIE_SW_WAKE);

	/* assert LTSSM enable */
	exynos_pcie_writel(pci->elbi_base, PCIE_ELBI_LTSSM_ENABLE,
			  PCIE_APP_LTSSM_ENABLE);
	return 0;
}

static void exynos_pcie_clear_irq_pulse(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;

	u32 val = exynos_pcie_readl(pci->elbi_base, PCIE_IRQ_PULSE);

	exynos_pcie_writel(pci->elbi_base, val, PCIE_IRQ_PULSE);
}

static irqreturn_t exynos_pcie_irq_handler(int irq, void *arg)
{
	struct exynos_pcie *ep = arg;

	exynos_pcie_clear_irq_pulse(ep);
	return IRQ_HANDLED;
}

static void exynos_pcie_enable_irq_pulse(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;

	u32 val = IRQ_INTA_ASSERT | IRQ_INTB_ASSERT |
		  IRQ_INTC_ASSERT | IRQ_INTD_ASSERT;

	exynos_pcie_writel(pci->elbi_base, val, PCIE_IRQ_EN_PULSE);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_IRQ_EN_LEVEL);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_IRQ_EN_SPECIAL);
}

static u32 exynos_pcie_read_dbi(struct dw_pcie *pci, void __iomem *base,
				u32 reg, size_t size)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);
	u32 val;

	exynos_pcie_sideband_dbi_r_mode(ep, true);
	dw_pcie_read(base + reg, size, &val);
	exynos_pcie_sideband_dbi_r_mode(ep, false);
	return val;
}

static void exynos_pcie_write_dbi(struct dw_pcie *pci, void __iomem *base,
				  u32 reg, size_t size, u32 val)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	exynos_pcie_sideband_dbi_w_mode(ep, true);
	dw_pcie_write(base + reg, size, val);
	exynos_pcie_sideband_dbi_w_mode(ep, false);
}

static int exynos_pcie_rd_own_conf(struct pci_bus *bus, unsigned int devfn,
				   int where, int size, u32 *val)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(bus->sysdata);

	if (PCI_SLOT(devfn))
		return PCIBIOS_DEVICE_NOT_FOUND;

	*val = dw_pcie_read_dbi(pci, where, size);
	return PCIBIOS_SUCCESSFUL;
}

static int exynos_pcie_wr_own_conf(struct pci_bus *bus, unsigned int devfn,
				   int where, int size, u32 val)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(bus->sysdata);

	if (PCI_SLOT(devfn))
		return PCIBIOS_DEVICE_NOT_FOUND;

	dw_pcie_write_dbi(pci, where, size, val);
	return PCIBIOS_SUCCESSFUL;
}

static int exynos_pcie_zuma_prog_cfg_atu(struct pci_bus *bus,
					 unsigned int devfn)
{
	struct dw_pcie_rp *pp = bus->sysdata;
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct dw_pcie_ob_atu_cfg atu = {
		.index = 0,
		.parent_bus_addr = pp->cfg0_base,
		.pci_addr = PCIE_ATU_BUS(bus->number) |
			    PCIE_ATU_DEV(PCI_SLOT(devfn)) |
			    PCIE_ATU_FUNC(PCI_FUNC(devfn)),
		.size = pp->cfg0_size,
	};

	if (pci_is_root_bus(bus->parent))
		atu.type = PCIE_ATU_TYPE_CFG0;
	else
		atu.type = PCIE_ATU_TYPE_CFG1;

	return dw_pcie_prog_outbound_atu(pci, &atu);
}

static int exynos_pcie_zuma_rd_other_conf(struct pci_bus *bus,
					  unsigned int devfn, int where,
					  int size, u32 *val)
{
	struct dw_pcie_rp *pp = bus->sysdata;
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	int ret;

	if (!dw_pcie_link_up(pci))
		return PCIBIOS_DEVICE_NOT_FOUND;

	exynos_pcie_writel(pci->elbi_base, 1, PCIE_APP_XFER_PENDING);

	ret = exynos_pcie_zuma_prog_cfg_atu(bus, devfn);
	if (!ret)
		ret = dw_pcie_read(pp->va_cfg0_base + where, size, val);

	exynos_pcie_writel(pci->elbi_base, 0, PCIE_APP_XFER_PENDING);

	return ret ? PCIBIOS_DEVICE_NOT_FOUND : PCIBIOS_SUCCESSFUL;
}

static int exynos_pcie_zuma_wr_other_conf(struct pci_bus *bus,
					  unsigned int devfn, int where,
					  int size, u32 val)
{
	struct dw_pcie_rp *pp = bus->sysdata;
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	int ret;

	if (!dw_pcie_link_up(pci))
		return PCIBIOS_DEVICE_NOT_FOUND;

	exynos_pcie_writel(pci->elbi_base, 1, PCIE_APP_XFER_PENDING);

	ret = exynos_pcie_zuma_prog_cfg_atu(bus, devfn);
	if (!ret)
		ret = dw_pcie_write(pp->va_cfg0_base + where, size, val);

	exynos_pcie_writel(pci->elbi_base, 0, PCIE_APP_XFER_PENDING);

	return ret ? PCIBIOS_SET_FAILED : PCIBIOS_SUCCESSFUL;
}

static struct pci_ops exynos_pci_ops = {
	.read = exynos_pcie_rd_own_conf,
	.write = exynos_pcie_wr_own_conf,
};

static struct pci_ops exynos_pcie_zuma_child_ops = {
	.read = exynos_pcie_zuma_rd_other_conf,
	.write = exynos_pcie_zuma_wr_other_conf,
};

static bool exynos_pcie_link_up(struct dw_pcie *pci)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);
	u32 val;

	if (ep->is_zuma) {
		val = exynos_pcie_readl(pci->elbi_base,
					ZUMA_PCIE_ELBI_RDLH_LINKUP);
		val &= PCIE_ELBI_LTSSM_STATE_MASK;
		return val >= DW_PCIE_LTSSM_RCVRY_LOCK &&
		       val <= DW_PCIE_LTSSM_L1_IDLE;
	}

	val = exynos_pcie_readl(pci->elbi_base, PCIE_ELBI_RDLH_LINKUP);
	return val & PCIE_ELBI_XMLH_LINKUP;
}

static int exynos_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct exynos_pcie *ep = to_exynos_pcie(pci);
	int ret;

	pp->bridge->ops = &exynos_pci_ops;
	if (ep->is_zuma)
		pp->bridge->child_ops = &exynos_pcie_zuma_child_ops;

	exynos_pcie_assert_core_reset(ep);

	ret = phy_init(ep->phy);
	if (ret)
		return ret;

	ret = phy_power_on(ep->phy);
	if (ret) {
		phy_exit(ep->phy);
		return ret;
	}

	exynos_pcie_deassert_core_reset(ep);
	exynos_pcie_enable_irq_pulse(ep);

	return 0;
}

static void exynos_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	exynos_pcie_assert_core_reset(ep);
	phy_power_off(ep->phy);
	phy_exit(ep->phy);
}

static const struct dw_pcie_host_ops exynos_pcie_host_ops = {
	.init = exynos_pcie_host_init,
	.deinit = exynos_pcie_host_deinit,
};

static int exynos_add_pcie_port(struct exynos_pcie *ep,
				       struct platform_device *pdev)
{
	struct dw_pcie *pci = &ep->pci;
	struct dw_pcie_rp *pp = &pci->pp;
	struct device *dev = &pdev->dev;
	int ret;

	pp->irq = platform_get_irq(pdev, 0);
	if (pp->irq < 0)
		return pp->irq;

	ret = devm_request_irq(dev, pp->irq, exynos_pcie_irq_handler,
			       IRQF_SHARED, "exynos-pcie", ep);
	if (ret) {
		dev_err(dev, "failed to request irq\n");
		return ret;
	}

	pp->ops = &exynos_pcie_host_ops;
	pp->msi_irq[0] = -ENODEV;

	ret = dw_pcie_host_init(pp);
	if (ret) {
		dev_err(dev, "failed to initialize host\n");
		return ret;
	}

	if (ep->is_zuma)
		exynos_pcie_zuma_post_link(ep);

	return 0;
}

static const struct dw_pcie_ops dw_pcie_ops = {
	.read_dbi = exynos_pcie_read_dbi,
	.write_dbi = exynos_pcie_write_dbi,
	.link_up = exynos_pcie_link_up,
	.start_link = exynos_pcie_start_link,
};

static int exynos_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos_pcie *ep;
	struct device_node *np = dev->of_node;
	struct resource *res;
	int ret;

	ep = devm_kzalloc(dev, sizeof(*ep), GFP_KERNEL);
	if (!ep)
		return -ENOMEM;

	ep->pci.dev = dev;
	ep->pci.ops = &dw_pcie_ops;
	ep->is_zuma = of_device_is_compatible(np, "google,zumapro-pcie");
	ep->perst_delay_us = 20000;

	of_property_read_u32(np, "google,perst-delay-us",
			     &ep->perst_delay_us);

	if (ep->is_zuma) {
		ep->perst_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
		if (IS_ERR(ep->perst_gpio))
			return dev_err_probe(dev, PTR_ERR(ep->perst_gpio),
					     "failed to get PERST GPIO\n");

		ep->pmureg = syscon_regmap_lookup_by_phandle(np, "samsung,pmu-syscon");
		if (IS_ERR(ep->pmureg))
			return dev_err_probe(dev, PTR_ERR(ep->pmureg),
					     "failed to get PMU syscon\n");

		ep->udbg_base =
			devm_platform_ioremap_resource_byname(pdev, "udbg");
		if (IS_ERR(ep->udbg_base))
			return PTR_ERR(ep->udbg_base);

		ep->soc_base = devm_platform_ioremap_resource_byname(pdev, "soc");
		if (IS_ERR(ep->soc_base))
			return PTR_ERR(ep->soc_base);

		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "phy");
		if (!res)
			return dev_err_probe(dev, -EINVAL,
					     "missing PHY register resource\n");

		/*
		 * The generic PHY provider owns the same PMA aperture.  Map it
		 * without requesting the resource a second time.
		 */
		ep->phy_base = devm_ioremap(dev, res->start, resource_size(res));
		if (!ep->phy_base)
			return -ENOMEM;

		ep->phy_pcs_base =
			devm_platform_ioremap_resource_byname(pdev, "pcs");
		if (IS_ERR(ep->phy_pcs_base))
			return PTR_ERR(ep->phy_pcs_base);

		ep->wlan_gpio = devm_gpiod_get(dev, "wlan-en",
					       GPIOD_OUT_LOW);
		if (IS_ERR(ep->wlan_gpio))
			return dev_err_probe(dev, PTR_ERR(ep->wlan_gpio),
					     "failed to request WLAN power GPIO\n");

		dev_info(dev,
			 "ZumaPro PCIe Wi-Fi port, PERST delay=%u us\n",
			 ep->perst_delay_us);
	}

	ep->phy = devm_of_phy_get(dev, np, NULL);
	if (IS_ERR(ep->phy))
		return PTR_ERR(ep->phy);

	ret = devm_clk_bulk_get_all_enabled(dev, &ep->clks);
	if (ret < 0)
		return ret;

	if (!ep->is_zuma) {
		ep->supplies[0].supply = "vdd18";
		ep->supplies[1].supply = "vdd10";
		ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ep->supplies),
					      ep->supplies);
		if (ret)
			return ret;

		ret = regulator_bulk_enable(ARRAY_SIZE(ep->supplies),
					    ep->supplies);
		if (ret)
			return ret;
	}

	platform_set_drvdata(pdev, ep);

	ret = exynos_add_pcie_port(ep, pdev);
	if (ret < 0) {
		if (!ep->is_zuma)
			regulator_bulk_disable(ARRAY_SIZE(ep->supplies),
					       ep->supplies);
		return ret;
	}

	return 0;
}

static void exynos_pcie_remove(struct platform_device *pdev)
{
	struct exynos_pcie *ep = platform_get_drvdata(pdev);

	dw_pcie_host_deinit(&ep->pci.pp);
	if (!ep->is_zuma)
		regulator_bulk_disable(ARRAY_SIZE(ep->supplies), ep->supplies);
}

static int exynos_pcie_suspend_noirq(struct device *dev)
{
	struct exynos_pcie *ep = dev_get_drvdata(dev);

	exynos_pcie_host_deinit(&ep->pci.pp);
	if (!ep->is_zuma)
		regulator_bulk_disable(ARRAY_SIZE(ep->supplies), ep->supplies);

	return 0;
}

static int exynos_pcie_resume_noirq(struct device *dev)
{
	struct exynos_pcie *ep = dev_get_drvdata(dev);
	struct dw_pcie *pci = &ep->pci;
	struct dw_pcie_rp *pp = &pci->pp;
	int ret;

	if (!ep->is_zuma) {
		ret = regulator_bulk_enable(ARRAY_SIZE(ep->supplies),
					    ep->supplies);
		if (ret)
			return ret;
	}

	ret = exynos_pcie_host_init(pp);
	if (ret)
		goto disable_regulators;

	ret = dw_pcie_setup_rc(pp);
	if (ret)
		goto deinit_host;

	ret = exynos_pcie_start_link(pci);
	if (ret)
		goto deinit_host;

	ret = dw_pcie_wait_for_link(pci);
	if (ret)
		goto deinit_host;

	return 0;

deinit_host:
	exynos_pcie_host_deinit(pp);
disable_regulators:
	if (!ep->is_zuma)
		regulator_bulk_disable(ARRAY_SIZE(ep->supplies), ep->supplies);

	return ret;
}

static const struct dev_pm_ops exynos_pcie_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(exynos_pcie_suspend_noirq,
				  exynos_pcie_resume_noirq)
};

static const struct of_device_id exynos_pcie_of_match[] = {
	{ .compatible = "google,zumapro-pcie", },
	{ .compatible = "samsung,exynos5433-pcie", },
	{ },
};

static struct platform_driver exynos_pcie_driver = {
	.probe		= exynos_pcie_probe,
	.remove		= exynos_pcie_remove,
	.driver = {
		.name	= "exynos-pcie",
		.of_match_table = exynos_pcie_of_match,
		.pm		= &exynos_pcie_pm_ops,
	},
};
module_platform_driver(exynos_pcie_driver);
MODULE_DESCRIPTION("Samsung Exynos PCIe host controller driver");
MODULE_LICENSE("GPL v2");
MODULE_DEVICE_TABLE(of, exynos_pcie_of_match);
