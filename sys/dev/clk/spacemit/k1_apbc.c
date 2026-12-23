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

#include <dev/syscon/syscon.h>
#include "syscon_if.h"
#include "hwreset_if.h"
#include "k1_clk.h"

#define	APBC_UART0	0x00
#define	APBC_UART2	0x04
#define	APBC_UART3	0x24
#define	APBC_UART4	0x70
#define	APBC_UART5	0x74
#define	APBC_UART6	0x78
#define	APBC_UART7	0x94
#define	APBC_UART8	0x98
#define	APBC_UART9	0x9c
#define	APBC_GPIO	0x08
#define	APBC_AIB	0x3c
#define	APBC_TWSI0	0x2c
#define	APBC_TWSI1	0x30
#define	APBC_TWSI2	0x38
#define	APBC_TWSI4	0x40
#define	APBC_TWSI5	0x4c
#define	APBC_TWSI6	0x60
#define	APBC_TWSI7	0x68
#define	APBC_TWSI8	0x20
#define	APBC_SSP3	0x7c
#define	APBC_BUS	0
#define	APBC_FUNC	1
#define	APBC_RESET	(1U << 2)
#define	APBC_MUX_SHIFT	4
#define	APBC_MUX_WIDTH	3

#define	BUS_CLK(name, id)						\
	K1_CLK_GATE(name##_bus, CLK_##id##_BUS, APBC_##id, APBC_BUS,	\
	    "apb_clk")
#define	MUX_CLK(name, id, ...)						\
	K1_CLK_MUX_GATE(name, CLK_##id, APBC_##id, APBC_MUX_WIDTH,	\
	    APBC_MUX_SHIFT, APBC_FUNC, __VA_ARGS__),			\
	BUS_CLK(name, id)
#define	UART_CLK(n)							\
	MUX_CLK(uart##n, UART##n, "pll1_57p6", "slow_uart1", "slow_uart2")
#define	TWSI_CLK(n)							\
	MUX_CLK(twsi##n, TWSI##n, "pll1_31p5", "pll1_51p2", "pll1_61p44")

static const struct k1_clk_def apbc_clks[] = {
	UART_CLK(0), UART_CLK(2), UART_CLK(3), UART_CLK(4), UART_CLK(5),
	UART_CLK(6), UART_CLK(7), UART_CLK(8), UART_CLK(9),
	K1_CLK_GATE(gpio, CLK_GPIO, APBC_GPIO, APBC_FUNC, "vctcxo_24m"),
	BUS_CLK(gpio, GPIO),
	K1_CLK_GATE(aib, CLK_AIB, APBC_AIB, APBC_FUNC, "vctcxo_24m"),
	BUS_CLK(aib, AIB),
	TWSI_CLK(0), TWSI_CLK(1), TWSI_CLK(2), TWSI_CLK(4),
	TWSI_CLK(5), TWSI_CLK(6), TWSI_CLK(7),
	/*
	 * Firmware uses TWSI8 to reach the P1 PMIC even when the OS has
	 * no I2C consumer.  Both gates share a write-only register.
	 */
	{ K1_CLK_COMMON(twsi8, CLK_TWSI8, "pll1_31p5"),
	  .clkdef.flags = CLK_NODE_CANNOT_STOP, .reg = APBC_TWSI8,
	  .gate_mask = (1U << APBC_BUS) | (1U << APBC_FUNC) },
	{ K1_CLK_COMMON(twsi8_bus, CLK_TWSI8_BUS, "apb_clk"),
	  .clkdef.flags = CLK_NODE_CANNOT_STOP },
	MUX_CLK(ssp3, SSP3, "pll1_6p4", "pll1_12p8", "pll1_25p6",
	    "pll1_51p2", "pll1_3p2", "pll1_1p6", "pll1_0p8"),
};

#define	RESET_LINE(id)							\
	[RESET_##id] = { .reg = APBC_##id, .mask = APBC_RESET,		\
	    .active_high = true }

static const struct k1_reset_def apbc_resets[] = {
	RESET_LINE(UART0),
	RESET_LINE(UART2),
	RESET_LINE(UART3),
	RESET_LINE(UART4),
	RESET_LINE(UART5),
	RESET_LINE(UART6),
	RESET_LINE(UART7),
	RESET_LINE(UART8),
	RESET_LINE(UART9),
	RESET_LINE(GPIO),
	RESET_LINE(AIB),
	RESET_LINE(TWSI0),
	RESET_LINE(TWSI1),
	RESET_LINE(TWSI2),
	RESET_LINE(TWSI4),
	RESET_LINE(TWSI5),
	RESET_LINE(TWSI6),
	RESET_LINE(TWSI7),
	RESET_LINE(TWSI8),
	RESET_LINE(SSP3),
};

static int
k1_apbc_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "spacemit,k1-syscon-apbc"))
		return (ENXIO);
	device_set_desc(dev, "SpacemiT K1 APB clock controller");
	return (BUS_PROBE_DEFAULT);
}

static int
k1_apbc_attach(device_t dev)
{
	struct k1_clkdev_softc *sc = device_get_softc(dev);
	clk_t parent;

	if (clk_get_by_name(dev, "apb_clk", &parent) != 0)
		return (ENXIO);
	clk_release(parent);
	if (clk_get_by_name(dev, "vctcxo_24m", &parent) != 0)
		return (ENXIO);
	clk_release(parent);
	sc->clks = apbc_clks;
	sc->nclks = nitems(apbc_clks);
	sc->resets = apbc_resets;
	sc->nresets = nitems(apbc_resets);
	return (k1_clk_attach(dev));
}

static int
k1_apbc_reset(device_t dev, intptr_t id, bool assert)
{
	struct k1_clkdev_softc *sc = device_get_softc(dev);
	uint32_t val;

	if (id < 0 || id >= sc->nresets || sc->resets[id].mask == 0)
		return (EINVAL);
	/* The TWSI8 reset must not clear the write-only clock enables. */
	if (id == RESET_TWSI8) {
		val = (1U << APBC_BUS) | (1U << APBC_FUNC);
		if (assert)
			val |= APBC_RESET;
		return (SYSCON_WRITE_4(sc->syscon.syscon, APBC_TWSI8, val));
	}
	return (SYSCON_MODIFY_4(sc->syscon.syscon, sc->resets[id].reg,
	    APBC_RESET, assert ? APBC_RESET : 0));
}

static device_method_t k1_apbc_methods[] = {
	DEVMETHOD(device_probe,		k1_apbc_probe),
	DEVMETHOD(device_attach,	k1_apbc_attach),
	DEVMETHOD(hwreset_assert,	k1_apbc_reset),
	DEVMETHOD_END
};

DEFINE_CLASS_1(k1_apbc, k1_apbc_driver, k1_apbc_methods,
    sizeof(struct k1_clkdev_softc), k1_clkdev_driver);
EARLY_DRIVER_MODULE(k1_apbc, simplebus, k1_apbc_driver, 0, 0,
    BUS_PASS_RESOURCE + BUS_PASS_ORDER_MIDDLE);
