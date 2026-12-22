/*
 * Copyright (c) 2026 Bojan Novković <bnovkov@FreeBSD.org>
 *
 * SPDX-License-Identifier: BSD-2-Clause
 */

/*
 * Driver for the SpacemiT K1 SoC APMU clock control unit.
 *
 * Written using SpacemiT's K1 Chip Product Documentation,
 * Section 9., "Top System (1/2)" and the accompanying clock
 * tree schematic, available at https://www.spacemit.com/community/document/
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/resource.h>
#include <sys/rman.h>

#include <machine/bus.h>

#include <dev/fdt/simplebus.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>

#include <dt-bindings/clock/spacemit,k1-syscon.h>

#include "k1_clk.h"

#define K1_SDH0_CLK_RES_CTRL 0x54
#define K1_SDH1_CLK_RES_CTRL 0x58
#define K1_SDH2_CLK_RES_CTRL 0xE0
#define K1_CPU_C0_CTRL       0x38c
#define K1_CPU_C1_CTRL       0x390
#define K1_CPU_FC            (1U << 12)
#define K1_CPU_HI_MUX        13
#define K1_PMUA_ACLK_CTRL    0x388

#define K1_USB_CTRL	0x05c
#define K1_QSPI_CTRL	0x060
#define K1_PCIE0_CTRL	0x3cc
#define K1_PCIE1_CTRL	0x3d4
#define K1_PCIE2_CTRL	0x3dc
#define K1_EMAC0_CTRL	0x3e4
#define K1_EMAC1_CTRL	0x3ec

#define PCIE_CLKS(n)							\
	K1_CLK_GATE(pcie##n##_master, CLK_PCIE##n##_MASTER,		\
	    K1_PCIE##n##_CTRL, 2, "pmua_aclk"),			\
	K1_CLK_GATE(pcie##n##_slave, CLK_PCIE##n##_SLAVE,		\
	    K1_PCIE##n##_CTRL, 1, "pmua_aclk"),			\
	K1_CLK_GATE(pcie##n##_dbi, CLK_PCIE##n##_DBI,			\
	    K1_PCIE##n##_CTRL, 0, "pmua_aclk")

#define PCIE_RESETS(n)							\
	K1_RESET(RESET_PCIE##n##_DBI, K1_PCIE##n##_CTRL, 3),		\
	K1_RESET(RESET_PCIE##n##_SLAVE, K1_PCIE##n##_CTRL, 4),		\
	K1_RESET(RESET_PCIE##n##_MASTER, K1_PCIE##n##_CTRL, 5),		\
	[RESET_PCIE##n##_GLOBAL] = { .reg = K1_PCIE##n##_CTRL,		\
	    .mask = 1U << 8, .active_high = true }

#define CPU_CLUSTER(n)							\
	{ K1_CLK_COMMON(cpu_c##n##_hi, CLK_CPU_C##n##_HI,		\
	      "pll3_d2", "pll3"),					\
	  .reg = K1_CPU_C##n##_CTRL, .mux_shift = K1_CPU_HI_MUX,	\
	  .mux_nbits = 1, .read_only = true },				\
	{ K1_CLK_COMMON(cpu_c##n##_core, CLK_CPU_C##n##_CORE,		\
	      "pll1_614p4", "pll1_819p2", "pll1_409p6", "pll1_491p52", \
	      "pll1_1228p8", "pll3_d3", "pll2_d3", "cpu_c" #n "_hi"),	\
	  .reg = K1_CPU_C##n##_CTRL, .mux_nbits = 3,			\
	  .fc_mask = K1_CPU_FC, .cpu = true }

static const struct k1_clk_def apmu_clks[] = {
CPU_CLUSTER(0),
CPU_CLUSTER(1),

K1_CLK_DIV_MUX(pmua_aclk, CLK_PMUA_ACLK, K1_PMUA_ACLK_CTRL,
	2, 1, 1, 0, 4,
	"pll1_245p76", "pll1_307p2"),

K1_CLK_GATE(sdh_axi_aclk, CLK_SDH_AXI, K1_SDH0_CLK_RES_CTRL, 3,
	"pmua_aclk"),

K1_CLK_DIV_MUX_GATE(sdh0_clk, CLK_SDH0, K1_SDH0_CLK_RES_CTRL,
	3, 8, 3, 5, 4, 11,
	"pll1_409p6", "pll1_614p4", "pll2_d8", "pll2_d5",
	"pll1_d11", "pll1_d13", "pll1_d23"),

K1_CLK_DIV_MUX_GATE(sdh1_clk, CLK_SDH1, K1_SDH1_CLK_RES_CTRL,
	3, 8, 3, 5, 4, 11,
	"pll1_409p6", "pll1_614p4", "pll2_d8", "pll2_d5",
	"pll1_d11", "pll1_d13", "pll1_d23"),

K1_CLK_DIV_MUX_GATE(sdh2_clk, CLK_SDH2, K1_SDH2_CLK_RES_CTRL,
	3, 8, 3, 5, 4, 11,
	"pll1_409p6", "pll1_614p4", "pll2_d8", "pll1_819p2",
	"pll1_d11", "pll1_d13", "pll1_d23"),

K1_CLK_GATE(usb_axi, CLK_USB_AXI, K1_USB_CTRL, 1, "pmua_aclk"),
K1_CLK_GATE(usb_p1, CLK_USB_P1, K1_USB_CTRL, 5, "pmua_aclk"),
K1_CLK_GATE(usb30, CLK_USB30, K1_USB_CTRL, 8, "pmua_aclk"),
K1_CLK_GATE(qspi_bus, CLK_QSPI_BUS, K1_QSPI_CTRL, 3, "pmua_aclk"),
K1_CLK_DIV_MUX_GATE(qspi, CLK_QSPI, K1_QSPI_CTRL, 3, 9, 3, 6, 4, 12,
	"pll1_409p6", "pll2_d8", "pll1_307p2", "pll1_245p76",
	"pll1_d11", "pll1_d23", "pll1_491p52", "pll1_d13"),
PCIE_CLKS(0),
PCIE_CLKS(1),
PCIE_CLKS(2),
K1_CLK_GATE(emac0_bus, CLK_EMAC0_BUS, K1_EMAC0_CTRL, 0, "pmua_aclk"),
K1_CLK_GATE(emac1_bus, CLK_EMAC1_BUS, K1_EMAC1_CTRL, 0, "pmua_aclk"),
K1_CLK_GATE(emac0_ptp, CLK_EMAC0_PTP, K1_EMAC0_CTRL, 15, "pll2_d6"),
K1_CLK_GATE(emac1_ptp, CLK_EMAC1_PTP, K1_EMAC1_CTRL, 15, "pll2_d6"),
};

static const struct k1_reset_def apmu_resets[] = {
K1_RESET(RESET_USB_AXI, K1_USB_CTRL, 0),
K1_RESET(RESET_USBP1_AXI, K1_USB_CTRL, 4),
K1_RESET(RESET_USB30_AHB, K1_USB_CTRL, 9),
K1_RESET(RESET_USB30_VCC, K1_USB_CTRL, 10),
K1_RESET(RESET_USB30_PHY, K1_USB_CTRL, 11),
K1_RESET(RESET_QSPI_BUS, K1_QSPI_CTRL, 0),
K1_RESET(RESET_QSPI, K1_QSPI_CTRL, 1),
PCIE_RESETS(0),
PCIE_RESETS(1),
PCIE_RESETS(2),
K1_RESET(RESET_EMAC0, K1_EMAC0_CTRL, 1),
K1_RESET(RESET_EMAC1, K1_EMAC1_CTRL, 1),
K1_RESET(RESET_SDH_AXI, K1_SDH0_CLK_RES_CTRL, 0),
K1_RESET(RESET_SDH0, K1_SDH0_CLK_RES_CTRL, 1),
K1_RESET(RESET_SDH1, K1_SDH1_CLK_RES_CTRL, 1),
K1_RESET(RESET_SDH2, K1_SDH2_CLK_RES_CTRL, 1),
};

static int
k1_apmu_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (!ofw_bus_is_compatible(dev, "spacemit,k1-syscon-apmu"))
		return (ENXIO);
	device_set_desc(dev, "SpacemiT K1 APMU Clock Controller");

	return (BUS_PROBE_DEFAULT);
}

static int
k1_apmu_attach(device_t dev)
{
	struct k1_clkdev_softc *sc;
	clk_t parent;

	if (clk_get_by_name(dev, "pll1_307p2", &parent) != 0)
		return (ENXIO);
	clk_release(parent);
	sc = device_get_softc(dev);
	sc->clks = apmu_clks;
	sc->nclks = nitems(apmu_clks);

	sc->resets = apmu_resets;
	sc->nresets = nitems(apmu_resets);

	return (k1_clk_attach(dev));
}

static device_method_t k1_apmu_clkdev_methods[] = {
	/* device_if */
	DEVMETHOD(device_probe, 	k1_apmu_probe),
	DEVMETHOD(device_attach, 	k1_apmu_attach),

	DEVMETHOD_END
};

DEFINE_CLASS_1(k1_apmu, k1_apmu_driver, k1_apmu_clkdev_methods,
    sizeof(struct k1_clkdev_softc), k1_clkdev_driver);
EARLY_DRIVER_MODULE(k1_apmu, simplebus, k1_apmu_driver, 0, 0,
    BUS_PASS_RESOURCE + BUS_PASS_ORDER_MIDDLE);
