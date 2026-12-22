/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/* K1 port A supplies termination calibration for all PCIe lanes. */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/rman.h>

#include <machine/bus.h>
#include <dev/clk/clk.h>
#include <dev/fdt/fdt_pinctrl.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/phy/phy.h>
#include <dev/syscon/syscon.h>
#include <dt-bindings/phy/phy.h>

#include "phydev_if.h"
#include "syscon_if.h"

#define	APMU_PHY_SEL		0x110
#define	 PHY_SEL_USB		(1U << 3)
#define	APMU_PCIE0		0x3cc
#define	 HOLD_RESET		(1U << 30)
#define	LANE_STRIDE		0x400
#define	LANE_CLK		0x08
#define	 PLL_READY		(1U << 0)
#define	 TIMER_MASK		(0xfU << 7)
#define	 TIMER_USB		(2U << 7)
#define	 TIMER_PCIE		(6U << 7)
#define	 INIT_DONE		(1U << 11)
#define	LANE_STATUS		0x18
#define	 RX_RETRY		(1U << 10)
#define	LANE_CAL		0x20
#define	 CAL_TOGGLE		(1U << 22)
#define	 CLKSEL			(7U << 29)
#define	 CLKSEL_24M		(3U << 29)
#define	PLL1			0x48
#define	 REF_SSC		(1U << 12)
#define	 FREF			(7U << 13)
#define	 FREF_24M		(1U << 13)
#define	 SSC_MASK		(0xfU << 16)
#define	 SSC_5000PPM		(0xaU << 16)
#define	PLL2			0x4c
#define	 GEN_REF100		(1U << 4)
#define	LANE_RX1		0x50
#define	 RX_TERM_EN		(1U << 3)
#define	 RX_TERM		(0xfU << 8)
#define	LANE_RX2		0x54
#define	 RX_SEL			(1U << 5)
#define	LANE_REFCLK		0x5c
#define	 REF_MODE		(3U << 8)
#define	 REF_DRIVER		(1U << 8)
#define	 REF_OVERRIDE		(1U << 10)
#define	LANE_TX			0x64
#define	 TX_TERM		(0xfU << 12)
#define	 TX_SEL			(1U << 25)
#define	USB_TEST		0x68
#define	CAL_RESULT		0x84
#define	 CAL_DONE		(1U << 10)
#define	 CAL_RX			0x0f
#define	 CAL_TX			0xf0
#define	 TERM_SHIFT		8
#define	K1_REFCLK_HZ		24000000
#define	PHY_WAIT_US		500000
#define	PHY_POLL_US		500

struct k1phy_softc {
	struct resource *res;
	struct syscon *apmu;
	clk_t ref;
	hwreset_t reset;
	u_int lanes;
	u_int type;
	bool enabled;
};

static uint32_t k1phy_trim;

static void
k1phy_update(struct resource *r, u_int reg, uint32_t mask, uint32_t set)
{

	bus_write_4(r, reg, (bus_read_4(r, reg) & ~mask) | set);
}

static int
k1phy_wait(struct resource *r, u_int reg, uint32_t bit)
{

	for (int t = 0; t < PHY_WAIT_US; t += PHY_POLL_US) {
		if ((bus_read_4(r, reg) & bit) != 0)
			return (0);
		DELAY(PHY_POLL_US);
	}
	return (ETIMEDOUT);
}

static int
k1phy_calibrate(device_t dev, struct k1phy_softc *sc)
{
	static char * const names[] = { "dbi", "mstr", "slv" };
	clk_t clk[nitems(names)] = {};
	hwreset_t rst[nitems(names)] = {};
	int error, i;

	error = SYSCON_MODIFY_4(sc->apmu, APMU_PCIE0, HOLD_RESET, 0);
	if (error != 0)
		return (error);
	if ((bus_read_4(sc->res, CAL_RESULT) & CAL_DONE) == 0) {
		error = SYSCON_MODIFY_4(sc->apmu, APMU_PHY_SEL, PHY_SEL_USB, 0);
		if (error != 0)
			return (error);
		for (i = 0; i < nitems(names); i++) {
			error = clk_get_by_ofw_name(dev, 0, names[i], &clk[i]);
			if (error != 0 || (error = clk_enable(clk[i])) != 0)
				goto out;
			error = hwreset_get_by_ofw_name(dev, 0, names[i], &rst[i]);
			if (error != 0 || (error = hwreset_deassert(rst[i])) != 0)
				goto out;
		}
		error = k1phy_wait(sc->res, CAL_RESULT, CAL_DONE);
	}
	if (error == 0)
		k1phy_trim = bus_read_4(sc->res, CAL_RESULT);
out:
	for (i = nitems(names) - 1; i >= 0; i--) {
		if (rst[i] != NULL) {
			hwreset_assert(rst[i]);
			hwreset_release(rst[i]);
		}
		if (clk[i] != NULL)
			clk_release(clk[i]);
	}
	return (error);
}

static int
k1phy_enable(struct phynode *node, bool enable)
{
	struct k1phy_softc *sc = device_get_softc(phynode_get_device(node));
	struct resource *r = sc->res;
	u_int off;
	bool usb;
	int error;

	if (enable == sc->enabled)
		return (0);
	if (!enable) {
		error = clk_disable(sc->ref);
		if (error == 0)
			sc->enabled = false;
		return (error);
	}
	if ((k1phy_trim & CAL_DONE) == 0)
		return (ENXIO);
	usb = sc->type == PHY_TYPE_USB3;
	error = clk_enable(sc->ref);
	if (error != 0)
		return (error);
	if (sc->apmu != NULL) {
		error = SYSCON_MODIFY_4(sc->apmu, APMU_PHY_SEL, PHY_SEL_USB,
		    usb ? PHY_SEL_USB : 0);
		if (error != 0)
			goto fail;
	}
	if (usb)
		bus_write_4(r, USB_TEST, 0);
	for (off = 0; off < sc->lanes * LANE_STRIDE; off += LANE_STRIDE) {
		if (!usb) {
			k1phy_update(r, off + LANE_RX1, RX_TERM,
			    RX_TERM_EN | ((k1phy_trim & CAL_RX) << TERM_SHIFT));
			k1phy_update(r, off + LANE_RX2, RX_SEL, 0);
			k1phy_update(r, off + LANE_TX, TX_TERM,
			    TX_SEL | ((k1phy_trim & CAL_TX) << TERM_SHIFT));
			k1phy_update(r, off + LANE_CAL, CLKSEL | CAL_TOGGLE,
			    CLKSEL_24M);
			k1phy_update(r, off + LANE_CAL, 0, CAL_TOGGLE);
			k1phy_update(r, off + LANE_REFCLK, REF_MODE,
			    REF_OVERRIDE | REF_DRIVER);
		}
		k1phy_update(r, off + LANE_CLK, TIMER_MASK,
		    usb ? TIMER_USB : TIMER_PCIE);
	}
	if (!usb) {
		k1phy_update(r, LANE_STATUS, 0, RX_RETRY);
		k1phy_update(r, PLL2, 0, GEN_REF100);
	}
	k1phy_update(r, PLL1, SSC_MASK | FREF | REF_SSC,
	    FREF_24M | (usb ? SSC_5000PPM : 0));
	for (off = 0; off < sc->lanes * LANE_STRIDE; off += LANE_STRIDE)
		k1phy_update(r, off + LANE_CLK, 0, INIT_DONE);
	error = k1phy_wait(r, LANE_CLK, PLL_READY);
	if (error == 0) {
		sc->enabled = true;
		return (0);
	}
fail:
	clk_disable(sc->ref);
	return (error);
}

static int
k1phy_mode(struct phynode *node, phy_mode_t mode, phy_submode_t submode)
{
	struct k1phy_softc *sc = device_get_softc(phynode_get_device(node));

	if (sc->type == PHY_TYPE_USB3)
		return (mode == PHY_MODE_USB_HOST ? 0 : EINVAL);
	return (mode == PHY_MODE_PCIE ? 0 : EINVAL);
}

static phynode_method_t k1phy_node_methods[] = {
	PHYNODEMETHOD(phynode_enable,	k1phy_enable),
	PHYNODEMETHOD(phynode_set_mode,	k1phy_mode),
	PHYNODEMETHOD_END
};
DEFINE_CLASS_1(k1phy_node, k1phy_node_class, k1phy_node_methods, 0,
    phynode_class);

static int
k1phy_map(device_t dev, phandle_t xref, int ncells, pcell_t *cells,
    intptr_t *id)
{
	struct k1phy_softc *sc = device_get_softc(dev);

	if (sc->apmu != NULL) {
		if (ncells != 1 || (cells[0] != PHY_TYPE_PCIE &&
		    cells[0] != PHY_TYPE_USB3))
			return (EINVAL);
		if (sc->enabled && sc->type != cells[0])
			return (EBUSY);
		sc->type = cells[0];
	} else if (ncells != 0)
		return (EINVAL);
	*id = 0;
	return (0);
}

static int
k1phy_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_is_compatible(dev, "spacemit,k1-combo-phy"))
		device_set_desc(dev, "SpacemiT K1 USB3 and PCIe PHY");
	else if (ofw_bus_is_compatible(dev, "spacemit,k1-pcie-phy"))
		device_set_desc(dev, "SpacemiT K1 PCIe PHY");
	else
		return (ENXIO);
	return (BUS_PROBE_DEFAULT);
}

static int
k1phy_attach(device_t dev)
{
	struct k1phy_softc *sc = device_get_softc(dev);
	struct phynode_init_def def = {};
	struct phynode *phy;
	uint64_t rate;
	int error;

	sc->type = PHY_TYPE_PCIE;
	sc->lanes = ofw_bus_is_compatible(dev, "spacemit,k1-combo-phy") ? 1 : 2;
	if (sc->lanes == 1) {
		error = syscon_get_by_ofw_property(dev, 0, "spacemit,apmu",
		    &sc->apmu);
		if (error != 0)
			return (error);
	}
	def.ofw_node = ofw_bus_get_node(dev);
	if (OF_hasprop(def.ofw_node, "num-lanes")) {
		pcell_t n;

		if (OF_getencprop(def.ofw_node, "num-lanes", &n, sizeof(n)) !=
		    sizeof(n) || n < 1 || n > sc->lanes)
			return (EINVAL);
		sc->lanes = n;
	}
	if (OF_hasprop(def.ofw_node, "pinctrl-0")) {
		error = fdt_pinctrl_configure_by_name(dev, "default");
		if (error != 0)
			return (error);
	}
	sc->res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, 0, RF_ACTIVE);
	if (sc->res == NULL)
		return (ENXIO);
	if (rman_get_size(sc->res) < sc->lanes * LANE_STRIDE) {
		error = ENXIO;
		goto fail;
	}
	error = clk_get_by_ofw_name(dev, 0, "refclk", &sc->ref);
	if (error != 0 || (error = clk_get_freq(sc->ref, &rate)) != 0)
		goto fail;
	if (rate != K1_REFCLK_HZ) {
		error = EINVAL;
		goto fail;
	}
	error = hwreset_get_by_ofw_name(dev, 0, "phy", &sc->reset);
	if (error != 0 || (error = hwreset_deassert(sc->reset)) != 0)
		goto fail;
	if (sc->apmu != NULL && (error = k1phy_calibrate(dev, sc)) != 0)
		goto fail;
	phy = phynode_create(dev, &k1phy_node_class, &def);
	if (phy != NULL && phynode_register(phy) != NULL)
		return (0);
	error = ENXIO;
fail:
	if (sc->reset != NULL)
		hwreset_release(sc->reset);
	if (sc->ref != NULL)
		clk_release(sc->ref);
	bus_release_resource(dev, sc->res);
	return (error);
}

static device_method_t k1phy_methods[] = {
	DEVMETHOD(device_probe,		k1phy_probe),
	DEVMETHOD(device_attach,	k1phy_attach),
	DEVMETHOD(phydev_map,		k1phy_map),
	DEVMETHOD_END
};
static driver_t k1phy_driver = {
	"k1phy", k1phy_methods, sizeof(struct k1phy_softc)
};
EARLY_DRIVER_MODULE(k1phy, simplebus, k1phy_driver, 0, 0,
    BUS_PASS_SUPPORTDEV + BUS_PASS_ORDER_LATE);
