/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>

#include <machine/bus.h>

#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dt-bindings/clock/spacemit,k1-syscon.h>

#include "k1_clk.h"

#define	MPMU_SUCCR	0x014
#define	MPMU_ACGR	0x1024
#define	MPMU_APBCSCR	0x1050
#define	MPMU_SUCCR1	0x10b0
#define	UART_DIV_SHIFT	16
#define	UART_DIV_MASK	0x1fff
#define	UART_PREDIV	2

#define	FACTOR(name, id, parent, div, gate)				\
	{ K1_CLK_COMMON(name, id, parent), .fixed_div = (div),		\
	  .reg = MPMU_ACGR, .gate_mask = (gate) }

static const struct k1_clk_def mpmu_clks[] = {
	K1_CLK_GATE(pll1_307p2, CLK_PLL1_307P2, MPMU_ACGR, 13, "pll1_d8"),
	FACTOR(pll1_61p44, CLK_PLL1_61P44, "pll1_307p2", 5, 0),
	FACTOR(pll1_153p6, CLK_PLL1_153P6, "pll1_d8", 2, 0),
	FACTOR(pll1_102p4, CLK_PLL1_102P4, "pll1_d8", 3, 1U << 12),
	FACTOR(pll1_51p2, CLK_PLL1_51P2, "pll1_d8", 6, 1U << 7),
	FACTOR(pll1_25p6, CLK_PLL1_25P6, "pll1_d8", 12, 1U << 4),
	FACTOR(pll1_12p8, CLK_PLL1_12P8, "pll1_d8", 24, 1U << 3),
	FACTOR(pll1_6p4, CLK_PLL1_6P4, "pll1_d8", 48, 1U << 2),
	FACTOR(pll1_3p2, CLK_PLL1_3P2, "pll1_6p4", 2, 0),
	FACTOR(pll1_1p6, CLK_PLL1_1P6, "pll1_6p4", 4, 0),
	FACTOR(pll1_0p8, CLK_PLL1_0P8, "pll1_6p4", 8, 0),
	K1_CLK_GATE(pll1_409p6, CLK_PLL1_409P6, MPMU_ACGR, 0, "pll1_d6"),
	K1_CLK_GATE(pll1_491p52, CLK_PLL1_491, MPMU_ACGR, 21, "pll1_d5"),
	FACTOR(pll1_245p76, CLK_PLL1_245P76, "pll1_d5", 2, 1U << 18),
	K1_CLK_GATE(pll1_614p4, CLK_PLL1_614, MPMU_ACGR, 15, "pll1_d4"),
	K1_CLK_GATE(pll1_819p2, CLK_PLL1_819, MPMU_ACGR, 14, "pll1_d3"),
	K1_CLK_GATE(pll1_1228p8, CLK_PLL1_1228, MPMU_ACGR, 16, "pll1_d2"),
	FACTOR(pll1_31p5, CLK_PLL1_31P5, "pll1_d4", 39, 1U << 6),
	FACTOR(pll1_57p6, CLK_PLL1_57P6, "pll1_d8", 16, 1U << 8),
	{ K1_CLK_COMMON(slow_uart1, CLK_SLOW_UART1, "pll1_153p6"),
	  .reg = MPMU_SUCCR },
	{ K1_CLK_COMMON(slow_uart2, CLK_SLOW_UART2, "pll1_d4"),
	  .reg = MPMU_SUCCR1 },
	{ K1_CLK_COMMON(apb_clk, CLK_APB, "pll1_25p6", "pll1_51p2",
	      "pll1_25p6", "pll1_102p4"),
	  .reg = MPMU_APBCSCR, .mux_nbits = 2 },
};

static int
k1_mpmu_recalc(struct clknode *clk, uint64_t *freq)
{
	struct k1_clkdev_softc *sc;
	struct k1_clk_def *def = clknode_get_softc(clk);
	uint32_t val, divisor;

	switch (def->reg) {
	case MPMU_SUCCR:
	case MPMU_SUCCR1:
		sc = device_get_softc(clknode_get_device(clk));
		val = bus_read_4(sc->syscon.mem_res, def->reg);
		divisor = (val >> UART_DIV_SHIFT) & UART_DIV_MASK;
		if (divisor == 0)
			return (ENXIO);
		*freq = *freq * (val & UART_DIV_MASK) / UART_PREDIV / divisor;
		break;
	case MPMU_ACGR:
		if (def->clkdef.id == CLK_PLL1_57P6)
			*freq *= 3;
		if (def->clkdef.id == CLK_PLL1_31P5)
			*freq *= 2;
		if (def->fixed_div != 0)
			*freq /= def->fixed_div;
		break;
	}
	return (0);
}

static int
k1_mpmu_set_freq(struct clknode *clk, uint64_t fin, uint64_t *fout,
    int flags, int *stop)
{
	int error;

	*stop = 1;
	error = k1_mpmu_recalc(clk, &fin);
	if (error != 0)
		return (error);
	return (fin == *fout ? 0 : ERANGE);
}

static clknode_method_t k1_mpmu_clk_methods[] = {
	CLKNODEMETHOD(clknode_recalc_freq, k1_mpmu_recalc),
	CLKNODEMETHOD(clknode_set_freq, k1_mpmu_set_freq),
	CLKNODEMETHOD_END
};
DEFINE_CLASS_1(k1_mpmu_clk, k1_mpmu_clk_class, k1_mpmu_clk_methods,
    sizeof(struct k1_clk_def), k1_clknode_class);

static int
k1_mpmu_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "spacemit,k1-syscon-mpmu"))
		return (ENXIO);
	device_set_desc(dev, "SpacemiT K1 main power clock controller");
	return (BUS_PROBE_DEFAULT);
}

static int
k1_mpmu_attach(device_t dev)
{
	struct k1_clkdev_softc *sc = device_get_softc(dev);
	clk_t parent;

	if (clk_get_by_name(dev, "pll1", &parent) != 0)
		return (ENXIO);
	clk_release(parent);
	sc->clks = mpmu_clks;
	sc->nclks = nitems(mpmu_clks);
	sc->clknode_class = &k1_mpmu_clk_class;
	return (k1_clk_attach(dev));
}

static device_method_t k1_mpmu_methods[] = {
	DEVMETHOD(device_probe,		k1_mpmu_probe),
	DEVMETHOD(device_attach,	k1_mpmu_attach),
	DEVMETHOD_END
};

DEFINE_CLASS_1(k1_mpmu, k1_mpmu_driver, k1_mpmu_methods,
    sizeof(struct k1_clkdev_softc), k1_clkdev_driver);
EARLY_DRIVER_MODULE(k1_mpmu, simplebus, k1_mpmu_driver, 0, 0,
    BUS_PASS_RESOURCE + BUS_PASS_ORDER_EARLY);
