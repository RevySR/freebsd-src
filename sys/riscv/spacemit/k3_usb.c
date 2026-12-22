/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/* SpacemiT K3 DWC3 host and dual-role ports. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/condvar.h>
#include <sys/gpio.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>
#include <machine/bus.h>

#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/ofw/ofw_graph.h>
#include <dev/gpio/gpiobusvar.h>
#include <dev/regulator/regulator.h>
#include <dev/phy/phy.h>
#include <dev/phy/phy_usb.h>
#include <dev/usb/usb.h>
#include <dev/usb/usbdi.h>
#include <dev/usb/usb_core.h>
#include <dev/usb/usb_busdma.h>
#include <dev/usb/usb_process.h>
#include <dev/usb/usb_controller.h>
#include <dev/usb/usb_bus.h>
#include <dev/usb/controller/xhci.h>
#include <dev/usb/controller/xhcireg.h>
#include <dev/usb/controller/generic_xhci.h>
#include <dev/usb/controller/dwc3/dwc3.h>
#include <dev/usb/controller/dwc3/dwc3_device.h>

#include "usb_if.h"
#include "usb_role_if.h"

#define	GUCTL1_DISABLE_SS_PARK	(1U << 17)
#define	USBTRDTIM_MASK		(15U << 10)
#define	USB2_TIMEOUT_CAL	7U
#define	K3_USB_RESET_COUNT	3
#define	K3_USB_REG_BYTES	sizeof(uint32_t)
#define	K3_USB_HOST_MODE	1
#define	K3_USB_XHCI_CAP_MIN	0x20
#define	K3_USB_XHCI_CAP_MASK	UINT8_MAX
#define	K3_USB_XHCI_POLL_COUNT	5000
#define	K3_USB_POLL_US	10
#define	K3_USB_HUB_RESET_US	10
#define	K3_USB_RESET_DELAY_US	2

struct k3usb_softc {
	struct xhci_softc xhci;
	clk_t clk;
	hwreset_t resets[K3_USB_RESET_COUNT];
	phy_t usb2, usb3;
	regulator_t vbus, hub;
	gpio_pin_t hub_reset;
	struct resource *dev_regs;
	struct dwc3_device *peripheral;
	phandle_t endpoint;
	enum usb_port_role default_role;
	u_int resets_deasserted;
	bool clk_on;
	bool usb2_on;
	bool usb3_on;
	bool vbus_on;
	bool hub_on;
	bool host;
	bool stopping;
};

static int
k3usb_max_speed(phandle_t node, phy_submode_t *speed)
{
	char prop[sizeof("super-speed-plus")];
	int len;

	if (!OF_hasprop(node, "maximum-speed")) {
		*speed = PHY_SUBMODE_USB_SS;
		return (0);
	}
	len = OF_getprop(node, "maximum-speed", prop, sizeof(prop));
	if (len <= 0 || len > sizeof(prop) || prop[len - 1] != '\0')
		return (EINVAL);
	if (strcmp(prop, "full-speed") == 0)
		*speed = PHY_SUBMODE_USB_FS;
	else if (strcmp(prop, "high-speed") == 0)
		*speed = PHY_SUBMODE_USB_HS;
	else if (strcmp(prop, "super-speed") == 0 ||
	    strcmp(prop, "super-speed-plus") == 0)
		*speed = PHY_SUBMODE_USB_SS;
	else
		return (EINVAL);
	return (0);
}

static int
k3usb_probe(device_t dev)
{
	phandle_t node = ofw_bus_get_node(dev);
	char mode[sizeof("host")];
	int n;
	bool k1;

	k1 = ofw_bus_is_compatible(dev, "spacemit,k1-dwc3");
	if (!ofw_bus_status_okay(dev) ||
	    (!k1 && !ofw_bus_is_compatible(dev, "spacemit,k3-dwc3")))
		return (ENXIO);
	n = OF_getprop(node, "dr_mode", mode, sizeof(mode));
	if (n == sizeof("host") && memcmp(mode, "host", n) == 0)
		device_set_desc(dev, k1 ? "SpacemiT K1 USB host controller" :
		    "SpacemiT K3 USB host controller");
	else if (!k1 && n == sizeof("otg") && memcmp(mode, "otg", n) == 0 &&
	    OF_hasprop(node, "usb-role-switch"))
		device_set_desc(dev, "SpacemiT K3 USB-C role switch");
	else
		return (ENXIO);
	return (BUS_PROBE_DEFAULT);
}

static int
k3usb_hub(device_t dev)
{
	struct k3usb_softc *sc = device_get_softc(dev);
	phandle_t node, child;
	int error;

	node = ofw_bus_get_node(dev);
	if (OF_hasprop(node, "vbus-supply")) {
		error = regulator_get_by_ofw_property(dev, node, "vbus-supply",
		    &sc->vbus);
		if (error != 0 || (error = regulator_enable(sc->vbus)) != 0)
			return (error);
		sc->vbus_on = true;
	}
	for (child = OF_child(node); child > 0; child = OF_peer(child)) {
		if (!ofw_bus_node_status_okay(child) ||
		    !OF_hasprop(child, "vdd-supply"))
			continue;
		error = regulator_get_by_ofw_property(dev, child, "vdd-supply",
		    &sc->hub);
		if (error != 0 || (error = regulator_enable(sc->hub)) != 0)
			return (error);
		sc->hub_on = true;
		if (!OF_hasprop(child, "reset-gpios"))
			break;
		error = gpio_pin_get_by_ofw_property(dev, child, "reset-gpios",
		    &sc->hub_reset);
		if (error != 0)
			return (error);
		error = gpio_pin_set_active(sc->hub_reset, true);
		if (error != 0)
			return (error);
		error = gpio_pin_setflags(sc->hub_reset, GPIO_PIN_OUTPUT);
		if (error != 0)
			return (error);
		/* The two logical VL817 hubs share a reset line. */
		DELAY(K3_USB_HUB_RESET_US);
		return (gpio_pin_set_active(sc->hub_reset, false));
	}
	return (0);
}

static int
k3usb_configure(device_t dev, struct resource *r, bool host,
    phy_submode_t speed)
{
	phandle_t node = ofw_bus_get_node(dev);
	uint32_t v, rev, op;
	int i;

	rev = bus_read_4(r, DWC3_GSNPSID);
	if (DWC3_VERSION(rev) != DWC3_IP_ID)
		return (ENXIO);
	v = bus_read_4(r, DWC3_GHWPARAMS0) & DWC3_GHWPARAMS0_MODE_MASK;
	if (v != DWC3_GHWPARAMS0_MODE_DUALROLEDEVICE &&
	    (!host || v != K3_USB_HOST_MODE))
		return (ENXIO);

	v = bus_read_4(r, DWC3_GUSB2PHYCFG0);
	v &= ~(DWC3_GUSB2PHYCFG0_PHYSOFTRST | DWC3_GUSB2PHYCFG0_PHYIF |
	    USBTRDTIM_MASK);
	if (OF_hasprop(node, "snps,dis_enblslpm_quirk"))
		v &= ~DWC3_GUSB2PHYCFG0_ENBLSLPM;
	if (OF_hasprop(node, "snps,dis_u2_susphy_quirk"))
		v &= ~DWC3_GUSB2PHYCFG0_SUSPENDUSB20;
	v |= DWC3_GUSB2PHYCFG0_USBTRDTIM(DWC3_GUSB2PHYCFG0_USBTRDTIM_8BITS);
	bus_write_4(r, DWC3_GUSB2PHYCFG0, v | USB2_TIMEOUT_CAL);

	v = bus_read_4(r, DWC3_GUSB3PIPECTL0);
	v &= ~DWC3_GUSB3PIPECTL0_PHYSOFTRST;
	if (OF_hasprop(node, "snps,dis_u3_susphy_quirk"))
		v &= ~DWC3_GUSB3PIPECTL0_SUSPENDUSB3;
	if (OF_hasprop(node, "snps,dis-del-phy-power-chg-quirk"))
		v &= ~DWC3_GUSB3PIPECTL0_DELAYP1TRANS;
	bus_write_4(r, DWC3_GUSB3PIPECTL0, v);

	v = bus_read_4(r, DWC3_GUCTL1);
	v &= ~DWC3_GUCTL1_DEV_FORCE_20_CLK_FOR_30_CLK;
	if (speed != PHY_SUBMODE_USB_SS)
		v |= DWC3_GUCTL1_DEV_FORCE_20_CLK_FOR_30_CLK;
	if (OF_hasprop(node, "snps,dis-tx-ipgap-linecheck-quirk"))
		v |= DWC3_GUCTL1_TX_IPGAP_LINECHECK_DIS;
	if (OF_hasprop(node, "snps,parkmode-disable-ss-quirk"))
		v |= GUCTL1_DISABLE_SS_PARK;
	bus_write_4(r, DWC3_GUCTL1, v);
	v = bus_read_4(r, DWC3_GCTL);
	v &= ~(DWC3_GCTL_CORESOFTRESET | DWC3_GCTL_PRTCAPDIR_MASK);
	v |= host ? DWC3_GCTL_PRTCAPDIR_HOST : DWC3_GCTL_PRTCAPDIR_DEVICE;
	bus_write_4(r, DWC3_GCTL, v);
	fence();
	if (!host)
		return (0);

	op = bus_read_4(r, XHCI_CAPLENGTH) & K3_USB_XHCI_CAP_MASK;
	if (op < K3_USB_XHCI_CAP_MIN ||
	    (op & (K3_USB_REG_BYTES - 1)) != 0 ||
	    !XHCI_HCS0_AC64(bus_read_4(r, XHCI_HCCPARAMS1)))
		return (ENXIO);
	for (i = 0; i < K3_USB_XHCI_POLL_COUNT; i++) {
		v = bus_read_4(r, op + XHCI_USBSTS);
		if ((v & (XHCI_STS_HCH | XHCI_STS_CNR)) == XHCI_STS_HCH)
			return (0);
		DELAY(K3_USB_POLL_US);
	}
	return (ETIMEDOUT);
}

static void
k3usb_release(struct k3usb_softc *sc)
{
	int i;

	if (sc->usb2_on) {
		(void)phy_disable(sc->usb2);
		sc->usb2_on = false;
	}
	if (sc->usb3_on) {
		(void)phy_disable(sc->usb3);
		sc->usb3_on = false;
	}
	for (i = sc->resets_deasserted; i > 0; i--)
		(void)hwreset_assert(sc->resets[i - 1]);
	sc->resets_deasserted = 0;
	if (sc->clk_on) {
		(void)clk_disable(sc->clk);
		sc->clk_on = false;
	}
	if (sc->hub_reset != NULL)
		gpio_pin_release(sc->hub_reset);
	if (sc->hub_on) {
		(void)regulator_disable(sc->hub);
		sc->hub_on = false;
	}
	if (sc->hub != NULL)
		regulator_release(sc->hub);
	if (sc->vbus_on) {
		(void)regulator_disable(sc->vbus);
		sc->vbus_on = false;
	}
	if (sc->vbus != NULL)
		regulator_release(sc->vbus);
	if (sc->usb3 != NULL)
		phy_release(sc->usb3);
	if (sc->usb2 != NULL)
		phy_release(sc->usb2);
	for (i = 0; i < nitems(sc->resets); i++)
		if (sc->resets[i] != NULL)
			hwreset_release(sc->resets[i]);
	if (sc->clk != NULL)
		clk_release(sc->clk);
}

static int
k3usb_start(device_t dev, bool host)
{
	static char *names[] = { "ahb", "vcc", "phy" };
	struct k3usb_softc *sc = device_get_softc(dev);
	phandle_t node = ofw_bus_get_node(dev);
	struct resource *r;
	phy_submode_t speed;
	int i, idx, error;

	if (bus_get_resource_count(dev, SYS_RES_MEMORY, 0) <
	    DWC3_GUSB3PIPECTL0 + K3_USB_REG_BYTES)
		return (ENXIO);
	error = k3usb_max_speed(node, &speed);
	if (error != 0)
		return (error);
	/* The peripheral driver implements USB 2.0. */
	if (!host && speed == PHY_SUBMODE_USB_SS)
		speed = PHY_SUBMODE_USB_HS;
	error = clk_get_by_ofw_name(dev, node, "usbdrd30", &sc->clk);
	if (error != 0)
		return (error);
	for (i = 0; i < nitems(names); i++) {
		error = hwreset_get_by_ofw_name(dev, node, names[i],
		    &sc->resets[i]);
		if (error != 0)
			goto fail;
	}
	error = phy_get_by_ofw_name(dev, node, "usb2-phy", &sc->usb2);
	if (error != 0)
		goto fail;
	if (ofw_bus_find_string_index(node, "phy-names", "usb3-phy", &idx) == 0) {
		error = phy_get_by_ofw_idx(dev, node, idx, &sc->usb3);
		if (error != 0)
			goto fail;
		error = phy_set_mode(sc->usb3,
		    host ? PHY_MODE_USB_HOST : PHY_MODE_USB_DEVICE, speed);
		if (error != 0)
			goto fail;
	} else if (speed == PHY_SUBMODE_USB_SS)
		speed = PHY_SUBMODE_USB_HS;
	error = clk_enable(sc->clk);
	if (error != 0)
		goto fail;
	sc->clk_on = true;
	for (i = 0; i < nitems(names); i++)
		if ((error = hwreset_assert(sc->resets[i])) != 0)
			goto fail;
	DELAY(K3_USB_RESET_DELAY_US);
	for (i = 0; i < nitems(names); i++)
		if ((error = hwreset_deassert(sc->resets[i])) != 0)
			goto fail;
		else
			sc->resets_deasserted++;
	/* Configure the PIPE or its power overrides after port reset. */
	if (sc->usb3 != NULL) {
		error = phy_enable(sc->usb3);
		if (error != 0)
			goto fail;
		sc->usb3_on = true;
	}
	error = phy_enable(sc->usb2);
	if (error != 0)
		goto fail;
	sc->usb2_on = true;

	r = bus_alloc_resource_any(dev, SYS_RES_MEMORY, 0, RF_ACTIVE);
	if (r == NULL) {
		error = ENXIO;
		goto fail;
	}
	error = k3usb_configure(dev, r, host, speed);
	if (error == 0 && !host) {
		error = dwc3_device_attach(dev, r,
		    speed == PHY_SUBMODE_USB_FS ? USB_SPEED_FULL :
		    USB_SPEED_HIGH, &sc->peripheral);
		if (error == 0) {
			sc->dev_regs = r;
			return (0);
		}
		bus_release_resource(dev, r);
		goto fail;
	}
	bus_release_resource(dev, r);
	if (error != 0 || (error = k3usb_hub(dev)) != 0)
		goto fail;
	sc->xhci.sc_quirks |= XHCI_QUIRK_ERSTBA_HI_LO;
	/*
	 * K1 advertises AC64, but the storage bus reaches only the low
	 * RAM bank.  The second bank starts at 4 GiB.
	 */
	if (ofw_bus_is_compatible(dev, "spacemit,k1-dwc3"))
		sc->xhci.sc_quirks |= XHCI_QUIRK_DMA_32B;
	error = generic_xhci_attach(dev);
	if (error == 0) {
		sc->host = true;
		return (0);
	}
	device_delete_children(dev);
fail:
	k3usb_release(sc);
	memset(sc, 0, offsetof(struct k3usb_softc, endpoint));
	return (error);
}

static int
k3usb_stop(device_t dev)
{
	struct k3usb_softc *sc = device_get_softc(dev);
	int error;

	if (sc->peripheral == NULL && !sc->host)
		return (0);
	/* A failed detach can leave an inactive bus with resources held. */
	sc->stopping = true;
	if (sc->peripheral != NULL) {
		error = dwc3_device_detach(sc->peripheral);
		if (error != 0)
			return (error);
		bus_release_resource(dev, sc->dev_regs);
	} else {
		error = bus_detach_children(dev);
		if (error != 0)
			return (error);
		if (xhci_halt_controller(&sc->xhci) != USB_ERR_NORMAL_COMPLETION)
			return (ETIMEDOUT);
		error = generic_xhci_detach(dev);
		if (error != 0)
			return (error);
		device_delete_children(dev);
	}
	if (sc->endpoint != 0)
		hwreset_assert(sc->resets[0]);
	k3usb_release(sc);
	memset(sc, 0, offsetof(struct k3usb_softc, endpoint));
	sc->host = false;
	sc->stopping = false;
	return (0);
}

static int
k3usb_role(device_t dev, enum usb_port_role role)
{
	struct k3usb_softc *sc = device_get_softc(dev);
	int error;

	bus_topo_assert();
	if (sc->endpoint == 0)
		return (EOPNOTSUPP);
	if (role == USB_PORT_NONE)
		role = sc->default_role;
	if (role == USB_PORT_OFF)
		return (k3usb_stop(dev));
	if (role != USB_PORT_HOST && role != USB_PORT_DEVICE)
		return (EINVAL);
	if (!sc->stopping && ((role == USB_PORT_HOST && sc->host) ||
	    (role == USB_PORT_DEVICE && sc->peripheral != NULL)))
		return (0);
	error = k3usb_stop(dev);
	if (error != 0)
		return (error);
	return (k3usb_start(dev, role == USB_PORT_HOST));
}

static int
k3usb_attach(device_t dev)
{
	struct k3usb_softc *sc = device_get_softc(dev);
	phandle_t node, port, ep;
	char mode[sizeof("peripheral")];
	int error, n;

	node = ofw_bus_get_node(dev);
	if (!OF_hasprop(node, "usb-role-switch"))
		return (k3usb_start(dev, true));
	port = ofw_graph_get_port_by_idx(node, 0);
	if (port <= 0)
		return (ENXIO);
	ep = ofw_graph_get_endpoint_by_idx(port, 0);
	if (ep <= 0 || ofw_graph_get_remote_endpoint(ep) <= 0)
		return (ENXIO);
	n = OF_getprop(node, "role-switch-default-mode", mode, sizeof(mode));
	if (n < 0 || (n == sizeof("peripheral") &&
	    memcmp(mode, "peripheral", n) == 0))
		sc->default_role = USB_PORT_DEVICE;
	else if (n == sizeof("host") && memcmp(mode, "host", n) == 0)
		sc->default_role = USB_PORT_HOST;
	else
		return (EINVAL);
	sc->endpoint = OF_xref_from_node(ep);
	error = k3usb_role(dev, USB_PORT_NONE);
	if (error != 0)
		return (error);
	OF_device_register_xref(sc->endpoint, dev);
	return (0);
}

static int
k3usb_detach(device_t dev)
{
	struct k3usb_softc *sc = device_get_softc(dev);
	int error;

	if ((error = k3usb_stop(dev)) != 0)
		return (error);
	if (sc->endpoint != 0)
		OF_device_register_xref(sc->endpoint, NULL);
	return (0);
}

static void
k3usb_roothub_disconnect(device_t dev, uint8_t portno)
{
	struct k3usb_softc *sc = device_get_softc(dev);

	if (!sc->host || !sc->usb2_on)
		return;
	if (xhci_port_protocol(&sc->xhci, portno) == XHCI_XECP_USB2)
		phy_usb_notify_disconnect(sc->usb2, portno);
}

static device_method_t k3usb_methods[] = {
	DEVMETHOD(device_probe,		k3usb_probe),
	DEVMETHOD(device_attach,	k3usb_attach),
	DEVMETHOD(device_detach,	k3usb_detach),
	DEVMETHOD(usb_role_set,		k3usb_role),
	DEVMETHOD(usb_roothub_disconnect, k3usb_roothub_disconnect),
	DEVMETHOD_END
};
DEFINE_CLASS_1(xhci, k3usb_driver, k3usb_methods, sizeof(struct k3usb_softc),
    generic_xhci_driver);
DRIVER_MODULE(k3usb, simplebus, k3usb_driver, 0, 0);
