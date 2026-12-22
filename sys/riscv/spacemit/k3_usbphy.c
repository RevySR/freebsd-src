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
#include <sys/rman.h>
#include <machine/bus.h>
#include <dev/clk/clk.h>
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/phy/phy.h>
#include <dev/phy/phy_usb.h>
#include <dev/syscon/syscon.h>

#include "k3_phy.h"

#define	USB2_CTRL	0x04
#define	 PLL_READY	(1U << 0)
#define	 CLK_ENABLE	(7U << 1)
#define	 RELEASE_RESET	(7U << 5)
#define	 TX_LINE_MODE	(3U << 13)
#define	USB2_TX_HOST	0x10
#define	 DISC_AUTO_CLR	(1U << 2)
#define	K1_USB2_HS_HOST_DISC	0x40
#define	 K1_HS_HOST_DISC_CLR	(1U << 0)
#define	USB2_HS_HOST_DISC	0x20
#define	 HS_HOST_DISC_CLR	(1U << 8)
#define	USB2_HSTXP	0x34
#define	 TXP_RUN	(7U << 2)
#define	USB2_PLL_DIV	0x98
#define	 PLL_LOCAL_EN	(1U << 15)
#define	 PLL_REF_24M	(1U << 13)
#define	 PLL_FRACTION	0x1ec4
#define	USB2_TX_TUNE	0xa4
#define	 TX_TUNE_MASK	0xf
#define	 TX_TUNE_HOST	0x1c

#define	PIPE_STATUS_VALUE	(1U << 9)
#define	PIPE_STATUS_OVERRIDE	(1U << 10)
#define	K3PHY_PIPE_PARK_US	200

#define	K3PHY_USB2_DELAY_US	200
#define	K3PHY_USB2_READY_POLLS	500
#define	K3PHY_USB2_POLL_US	100
#define	K3PHY_REG_BYTES		sizeof(uint32_t)

struct k3phy_softc {
	struct resource *res;
	struct resource *pipe;
	struct syscon *spare;
	clk_t clk;
	phy_submode_t speed;
	bool enabled;
	bool k1;
};

static void
k3phy_park(struct k3phy_softc *sc)
{
	struct resource *lanes[] = { sc->res, sc->pipe };
	uint32_t v;
	u_int i;

	/* Keep both PIPE status outputs low while the port uses UTMI. */
	for (i = 0; i < nitems(lanes); i++) {
		v = bus_read_4(lanes[i], K3_PHY_POWER);
		bus_write_4(lanes[i], K3_PHY_POWER,
		    (v & ~PIPE_STATUS_VALUE) | PIPE_STATUS_OVERRIDE);
	}
	fence();
	DELAY(K3PHY_PIPE_PARK_US);
}

static int
k3phy_usb3_lane(struct resource *r)
{
	uint32_t v;

	v = bus_read_4(r, K3_PHY_POWER);
	bus_write_4(r, K3_PHY_POWER, v & ~PIPE_STATUS_OVERRIDE);
	k3_phy_init_usb3(r, 0);
	return (k3_phy_wait_pll(r, 0));
}

static int
k3phy_enable(struct phynode *node, bool enable)
{
	struct k3phy_softc *sc = device_get_softc(phynode_get_device(node));
	struct resource *r = sc->res;
	uint32_t v;
	int error, i;

	if (!enable) {
		if (sc->pipe != NULL)
			k3phy_park(sc);
		error = clk_disable(sc->clk);
		if (error == 0)
			sc->enabled = false;
		return (error);
	}
	error = clk_enable(sc->clk);
	if (error != 0)
		return (error);
	if (sc->pipe != NULL) {
		if (sc->speed == PHY_SUBMODE_USB_SS) {
			error = k3_phy_calibrate(phynode_get_device(node),
			    sc->spare);
			if (error == 0)
				error = k3phy_usb3_lane(sc->res);
			if (error == 0)
				error = k3phy_usb3_lane(sc->pipe);
			if (error != 0) {
				k3phy_park(sc);
				(void)clk_disable(sc->clk);
				return (error);
			}
		} else
			k3phy_park(sc);
		sc->enabled = true;
		return (0);
	}
	DELAY(K3PHY_USB2_DELAY_US);
	bus_write_4(r, USB2_PLL_DIV, PLL_LOCAL_EN | PLL_REF_24M | PLL_FRACTION);
	for (i = K3PHY_USB2_READY_POLLS; i > 0; i--) {
		if ((bus_read_4(r, USB2_CTRL) & PLL_READY) != 0)
			break;
		DELAY(K3PHY_USB2_POLL_US);
	}
	if (i == 0) {
		clk_disable(sc->clk);
		return (ETIMEDOUT);
	}
	bus_write_4(r, USB2_CTRL, CLK_ENABLE | RELEASE_RESET | TX_LINE_MODE);
	bus_write_4(r, USB2_HSTXP, TXP_RUN);
	v = bus_read_4(r, USB2_TX_TUNE);
	bus_write_4(r, USB2_TX_TUNE, (v & ~TX_TUNE_MASK) | TX_TUNE_HOST);
	v = bus_read_4(r, USB2_TX_HOST);
	bus_write_4(r, USB2_TX_HOST, v | DISC_AUTO_CLR);
	fence();
	sc->enabled = true;
	return (0);
}

static int
k3phy_set_mode(struct phynode *node, phy_mode_t mode, phy_submode_t speed)
{
	struct k3phy_softc *sc = device_get_softc(phynode_get_device(node));

	if (mode != PHY_MODE_USB_HOST && mode != PHY_MODE_USB_DEVICE &&
	    mode != PHY_MODE_USB_OTG)
		return (EINVAL);
	if (speed != PHY_SUBMODE_USB_FS && speed != PHY_SUBMODE_USB_HS &&
	    speed != PHY_SUBMODE_USB_SS)
		return (EINVAL);
	if (sc->pipe == NULL && speed == PHY_SUBMODE_USB_SS)
		return (EOPNOTSUPP);
	if (sc->enabled && sc->speed != speed)
		return (EBUSY);
	sc->speed = speed;
	return (0);
}

static int
k3phy_disconnect(struct phynode *node, uint8_t portno)
{
	struct k3phy_softc *sc = device_get_softc(phynode_get_device(node));
	uint32_t reg, mask, v;

	if (sc->pipe != NULL)
		return (EOPNOTSUPP);
	reg = sc->k1 ? K1_USB2_HS_HOST_DISC : USB2_HS_HOST_DISC;
	mask = sc->k1 ? K1_HS_HOST_DISC_CLR : HS_HOST_DISC_CLR;
	v = bus_read_4(sc->res, reg);
	if ((v & mask) == 0) {
		bus_write_4(sc->res, reg, v | mask);
		fence();
	}
	return (0);
}

static phynode_method_t k3phy_node_methods[] = {
	PHYNODEMETHOD(phynode_enable,	k3phy_enable),
	PHYNODEMETHOD(phynode_set_mode,	k3phy_set_mode),
	PHYNODEUSBMETHOD(phynode_usb_notify_disconnect, k3phy_disconnect),
	PHYNODEMETHOD_END
};

DEFINE_CLASS_1(k3phy_node, k3phy_node_class, k3phy_node_methods, 0,
    phynode_class);

static int
k3phy_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_is_compatible(dev, "spacemit,k1-usb2-phy"))
		device_set_desc(dev, "SpacemiT K1 USB 2.0 PHY");
	else if (ofw_bus_is_compatible(dev, "spacemit,k3-usb2-phy"))
		device_set_desc(dev, "SpacemiT K3 USB2 PHY");
	else if (ofw_bus_is_compatible(dev, "spacemit,k3-usb3-phy"))
		device_set_desc(dev, "SpacemiT K3 USB3 PHY");
	else
		return (ENXIO);
	return (BUS_PROBE_DEFAULT);
}

static int
k3phy_attach(device_t dev)
{
	struct k3phy_softc *sc = device_get_softc(dev);
	struct phynode_init_def def = {};
	struct phynode *phy;
	int error;

	sc->k1 = ofw_bus_is_compatible(dev, "spacemit,k1-usb2-phy");
	def.ofw_node = ofw_bus_get_node(dev);
	sc->speed = PHY_SUBMODE_USB_HS;
	sc->res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, 0, RF_ACTIVE);
	if (sc->res == NULL)
		return (ENXIO);
	if (ofw_bus_is_compatible(dev, "spacemit,k3-usb3-phy")) {
		sc->speed = PHY_SUBMODE_USB_SS;
		sc->pipe = bus_alloc_resource_any(dev, SYS_RES_MEMORY, 1,
		    RF_ACTIVE);
		if (sc->pipe == NULL ||
		    rman_get_size(sc->res) < K3_PHY_ADAPT + K3PHY_REG_BYTES ||
		    rman_get_size(sc->pipe) < K3_PHY_ADAPT + K3PHY_REG_BYTES) {
			error = ENXIO;
			goto fail;
		}
		error = syscon_get_by_ofw_property(dev, 0,
		    "spacemit,syscon-apb-spare", &sc->spare);
		if (error != 0)
			goto fail;
	} else if (rman_get_size(sc->res) < USB2_TX_TUNE + K3PHY_REG_BYTES) {
		error = ENXIO;
		goto fail;
	}
	error = clk_get_by_ofw_index(dev, 0, 0, &sc->clk);
	if (error != 0)
		goto fail;
	phy = phynode_create(dev, &k3phy_node_class, &def);
	if (phy != NULL && phynode_register(phy) != NULL)
		return (0);
	error = ENXIO;
fail:
	if (sc->clk != NULL)
		clk_release(sc->clk);
	if (sc->pipe != NULL)
		bus_release_resource(dev, sc->pipe);
	bus_release_resource(dev, sc->res);
	return (error);
}

static device_method_t k3phy_methods[] = {
	DEVMETHOD(device_probe,		k3phy_probe),
	DEVMETHOD(device_attach,	k3phy_attach),
	DEVMETHOD_END
};
static driver_t k3phy_driver = {
	"k3usbphy", k3phy_methods, sizeof(struct k3phy_softc)
};
EARLY_DRIVER_MODULE(k3usbphy, simplebus, k3phy_driver, 0, 0,
    BUS_PASS_SUPPORTDEV + BUS_PASS_ORDER_LATE);
