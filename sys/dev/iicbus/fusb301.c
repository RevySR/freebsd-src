/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/* onsemi FUSB301 USB Type-C port controller. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/rman.h>
#include <sys/sx.h>
#include <sys/sysctl.h>
#include <sys/taskqueue.h>

#include <machine/bus.h>
#include <dev/iicbus/iicbus.h>
#include <dev/iicbus/iiconf.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/ofw/ofw_graph.h>
#include <dev/fdt/fdt_pinctrl.h>
#include <dev/regulator/regulator.h>

#include "usb_role_if.h"

#define	FUSB_ID			0x01
#define	FUSB_MODES		0x02
#define	 MODE_SOURCE		0x01
#define	 MODE_SINK		0x04
#define	 MODE_DUAL		0x10
#define	FUSB_CONTROL		0x03
#define	 CTRL_MASK		0x01
#define	 CTRL_CURRENT		0x06
#define	 CURRENT_DEFAULT	1
#define	 CURRENT_1_5A		2
#define	 CURRENT_3_0A		3
#define	FUSB_MASK		0x10
#define	FUSB_STATUS		0x11
#define	 ST_ATTACHED		0x01
#define	 ST_CURRENT(s)		(((s) >> 1) & 3)
#define	 ST_ORIENTATION(s)	(((s) >> 4) & 3)
#define	FUSB_TYPE		0x12
#define	 PARTNER_SOURCE		0x08
#define	 PARTNER_SINK		0x10
#define	FUSB_INTERRUPT		0x13

struct fusb301_softc {
	device_t		dev;
	device_t		controller;
	struct resource		*irq;
	void			*cookie;
	struct sx		lock;
	struct timeout_task	retry;
	struct sysctl_ctx_list	sysctls;
	regulator_t		vbus;
	enum usb_port_role	role;
	uint8_t			mode;
	uint8_t			current;
	uint8_t			saved[3];
	uint8_t			orientation;
	uint8_t			level;
	bool			sourcing;
	bool			configured;
	bool			running;
	bool			retrying;
};

static int
fusb301_read(struct fusb301_softc *sc, uint8_t reg, uint8_t *value)
{

	return (iic2errno(iicdev_readfrom(sc->dev, reg, value, 1, IIC_WAIT)));
}

static int
fusb301_write(struct fusb301_softc *sc, uint8_t reg, uint8_t value)
{

	return (iic2errno(iicdev_writeto(sc->dev, reg, &value, 1, IIC_WAIT)));
}

static int
fusb301_vbus(struct fusb301_softc *sc, bool on)
{
	int error;

	if (sc->vbus == NULL || sc->sourcing == on)
		return (0);
	error = on ? regulator_enable(sc->vbus) : regulator_disable(sc->vbus);
	if (error == 0)
		sc->sourcing = on;
	return (error);
}

static int
fusb301_stop(struct fusb301_softc *sc)
{
	int error;

	bus_topo_assert();
	error = fusb301_vbus(sc, false);
	if (error == 0)
		error = USB_ROLE_SET(sc->controller, USB_PORT_OFF);
	if (error == 0)
		sc->role = USB_PORT_NONE;
	return (error);
}

static int
fusb301_set_role(struct fusb301_softc *sc, enum usb_port_role role)
{
	int error;

	bus_topo_assert();
	/* Stop the old controller before changing between data roles. */
	if (role != sc->role && role != USB_PORT_NONE &&
	    (role == USB_PORT_HOST || sc->role == USB_PORT_HOST)) {
		error = fusb301_stop(sc);
		if (error != 0)
			return (error);
	}
	error = fusb301_vbus(sc, role == USB_PORT_HOST);
	if (error != 0)
		return (error);
	error = USB_ROLE_SET(sc->controller, role);
	if (error != 0) {
		(void)fusb301_vbus(sc, false);
		return (error);
	}
	sc->role = role;
	return (0);
}

static int
fusb301_update(struct fusb301_softc *sc)
{
	enum usb_port_role role;
	uint8_t status, type, orient, level;
	int error;

	/* INTERRUPT is read-to-clear. Sample the live state after the ack. */
	if ((error = fusb301_read(sc, FUSB_INTERRUPT, &status)) != 0 ||
	    (error = fusb301_read(sc, FUSB_STATUS, &status)) != 0)
		return (error);

	role = USB_PORT_NONE;
	orient = ST_ORIENTATION(status);
	level = 0;
	if ((status & ST_ATTACHED) != 0 && (orient == 1 || orient == 2)) {
		error = fusb301_read(sc, FUSB_TYPE, &type);
		if (error != 0)
			return (error);
		switch (type & (PARTNER_SOURCE | PARTNER_SINK)) {
		case PARTNER_SOURCE:
			if (sc->mode != MODE_SOURCE) {
				role = USB_PORT_DEVICE;
				level = ST_CURRENT(status);
				if (level == 0)
					level = CURRENT_DEFAULT;
			}
			break;
		case PARTNER_SINK:
			if (sc->mode != MODE_SINK) {
				role = USB_PORT_HOST;
				level = sc->current;
			}
			break;
		}
	}
	error = fusb301_set_role(sc, role);
	if (error != 0 && sc->role != USB_PORT_NONE)
		return (error);
	sc->orientation = sc->role == USB_PORT_NONE ? 0 : orient;
	sc->level = sc->role == USB_PORT_NONE ? 0 : level;
	return (error);
}

static void
fusb301_rescan(struct fusb301_softc *sc)
{
	int error;

	sx_assert(&sc->lock, SA_XLOCKED);
	error = fusb301_update(sc);
	if (error == 0) {
		sc->retrying = false;
		return;
	}

	/* Reading INTERRUPT may already have cleared the only edge. */
	if (!sc->retrying)
		device_printf(sc->dev, "cannot update Type-C role: %d\n", error);
	sc->retrying = true;
	taskqueue_enqueue_timeout(taskqueue_thread, &sc->retry, hz);
}

static void
fusb301_retry(void *arg, int pending)
{
	struct fusb301_softc *sc = arg;

	bus_topo_lock();
	sx_xlock(&sc->lock);
	if (sc->running && sc->retrying)
		fusb301_rescan(sc);
	sx_xunlock(&sc->lock);
	bus_topo_unlock();
}

static void
fusb301_intr(void *arg)
{
	struct fusb301_softc *sc = arg;

	bus_topo_lock();
	sx_xlock(&sc->lock);
	if (sc->running)
		fusb301_rescan(sc);
	sx_xunlock(&sc->lock);
	bus_topo_unlock();
}

static int
fusb301_status(SYSCTL_HANDLER_ARGS)
{
	static const char *const roles[] = { "none", "host", "device" };
	static const char *const orientations[] = { "none", "normal", "reverse" };
	static const char *const currents[] = { "none", "default", "1.5A", "3.0A" };
	struct fusb301_softc *sc = arg1;
	const char *s;

	sx_slock(&sc->lock);
	if (arg2 == 0)
		s = roles[sc->role];
	else if (arg2 == 1)
		s = orientations[sc->orientation];
	else
		s = currents[sc->level];
	sx_sunlock(&sc->lock);
	return (sysctl_handle_string(oidp, __DECONST(char *, s), 0, req));
}

static int
fusb301_connector(struct fusb301_softc *sc, phandle_t node)
{
	phandle_t connector, port, ep;
	char prop[16];
	const char *data_role;
	int n;

	connector = ofw_bus_find_child(node, "connector");
	if (connector <= 0 ||
	    !ofw_bus_node_is_compatible(connector, "usb-c-connector") ||
	    OF_hasprop(connector, "try-power-role"))
		return (ENXIO);
	port = ofw_graph_get_port_by_idx(connector, 0);
	if (port <= 0)
		return (ENXIO);
	ep = ofw_graph_get_endpoint_by_idx(port, 0);
	if (ep <= 0)
		return (ENXIO);
	ep = ofw_graph_get_remote_endpoint(ep);
	if (ep <= 0)
		return (ENXIO);
	n = OF_getprop(connector, "power-role", prop, sizeof(prop));
	if (n < 2 || n > sizeof(prop) || prop[n - 1] != '\0')
		return (EINVAL);
	if (strcmp(prop, "dual") == 0) {
		sc->mode = MODE_DUAL;
		data_role = "dual";
	} else if (strcmp(prop, "source") == 0) {
		sc->mode = MODE_SOURCE;
		data_role = "host";
	} else if (strcmp(prop, "sink") == 0) {
		sc->mode = MODE_SINK;
		data_role = "device";
	} else
		return (EINVAL);
	n = OF_getprop(connector, "data-role", prop, sizeof(prop));
	if (n >= 0 && (n != strlen(data_role) + 1 ||
	    memcmp(prop, data_role, n) != 0))
		return (EINVAL);
	n = OF_getprop(connector, "typec-power-opmode", prop, sizeof(prop));
	if (n < 0 || (n == sizeof("default") &&
	    memcmp(prop, "default", n) == 0))
		sc->current = CURRENT_DEFAULT;
	else if (n == sizeof("1.5A") && memcmp(prop, "1.5A", n) == 0)
		sc->current = CURRENT_1_5A;
	else if (n == sizeof("3.0A") && memcmp(prop, "3.0A", n) == 0)
		sc->current = CURRENT_3_0A;
	else
		return (EINVAL);
	sc->controller = OF_device_from_xref(ep);
	if (sc->controller == NULL || !device_is_attached(sc->controller))
		return (ENXIO);
	device_busy(sc->controller);
	return (0);
}

static int
fusb301_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "onsemi,fusb301"))
		return (ENXIO);
	device_set_desc(dev, "onsemi FUSB301 Type-C port controller");
	return (BUS_PROBE_DEFAULT);
}

static void
fusb301_release(device_t dev)
{
	struct fusb301_softc *sc = device_get_softc(dev);

	if (sc->configured)
		fusb301_write(sc, FUSB_CONTROL, sc->saved[0] | CTRL_MASK);
	if (sc->cookie != NULL)
		bus_teardown_intr(dev, sc->irq, sc->cookie);
	taskqueue_cancel_timeout(taskqueue_thread, &sc->retry, NULL);
	taskqueue_drain_timeout(taskqueue_thread, &sc->retry);
	if (sc->configured) {
		fusb301_write(sc, FUSB_MODES, sc->saved[1]);
		fusb301_write(sc, FUSB_MASK, sc->saved[2]);
		fusb301_write(sc, FUSB_CONTROL, sc->saved[0]);
	}
	if (sc->irq != NULL)
		bus_release_resource(dev, sc->irq);
	if (sc->vbus != NULL)
		regulator_release(sc->vbus);
	sx_destroy(&sc->lock);
	device_unbusy(sc->controller);
}

static int
fusb301_detach(device_t dev)
{
	struct fusb301_softc *sc = device_get_softc(dev);
	int error;

	sx_xlock(&sc->lock);
	error = fusb301_stop(sc);
	if (error == 0)
		sc->running = false;
	else
		fusb301_rescan(sc);
	sx_xunlock(&sc->lock);
	if (error != 0)
		return (error);
	error = sysctl_ctx_free(&sc->sysctls);
	if (error != 0) {
		sx_xlock(&sc->lock);
		sc->running = true;
		fusb301_rescan(sc);
		sx_xunlock(&sc->lock);
		return (error);
	}
	fusb301_release(dev);
	return (0);
}

static int
fusb301_attach(device_t dev)
{
	static const char *const names[] = { "role", "orientation", "current" };
	struct fusb301_softc *sc = device_get_softc(dev);
	phandle_t node = ofw_bus_get_node(dev);
	uint8_t id, ctl;
	int i, error;

	sc->dev = dev;
	error = fusb301_connector(sc, node);
	if (error != 0)
		return (error);
	sx_init(&sc->lock, "FUSB301 role");
	TIMEOUT_TASK_INIT(taskqueue_thread, &sc->retry, 0, fusb301_retry, sc);
	sysctl_ctx_init(&sc->sysctls);
	if (OF_hasprop(node, "pinctrl-0") &&
	    (error = fdt_pinctrl_configure_by_name(dev, "default")) != 0)
		goto fail;
	error = fusb301_read(sc, FUSB_ID, &id);
	if (error != 0 || (id >> 4) != 1) {
		error = ENXIO;
		goto fail;
	}
	if (OF_hasprop(node, "vbus-supply")) {
		error = regulator_get_by_ofw_property(dev, node, "vbus-supply",
		    &sc->vbus);
		if (error != 0)
			goto fail;
	}
	sc->irq = bus_alloc_resource_any(dev, SYS_RES_IRQ, 0, RF_ACTIVE);
	if (sc->irq == NULL) {
		error = ENXIO;
		goto fail;
	}
	if ((error = fusb301_read(sc, FUSB_CONTROL, &sc->saved[0])) != 0 ||
	    (error = fusb301_read(sc, FUSB_MODES, &sc->saved[1])) != 0 ||
	    (error = fusb301_read(sc, FUSB_MASK, &sc->saved[2])) != 0)
		goto fail;
	ctl = (sc->saved[0] & ~(CTRL_CURRENT | CTRL_MASK)) | (sc->current << 1);
	sc->configured = true;
	if ((error = fusb301_write(sc, FUSB_CONTROL, ctl | CTRL_MASK)) != 0 ||
	    (error = fusb301_write(sc, FUSB_MODES,
	    (sc->saved[1] & ~0x3f) | sc->mode)) != 0 ||
	    (error = fusb301_write(sc, FUSB_MASK, 0)) != 0)
		goto fail;
	error = bus_setup_intr(dev, sc->irq, INTR_TYPE_MISC | INTR_MPSAFE,
	    NULL, fusb301_intr, sc, &sc->cookie);
	if (error != 0)
		goto fail;
	/* Serialize the initial sample with interrupts after unmasking. */
	sx_xlock(&sc->lock);
	error = fusb301_write(sc, FUSB_CONTROL, ctl);
	if (error == 0) {
		sc->running = true;
		fusb301_rescan(sc);
	}
	sx_xunlock(&sc->lock);
	if (error != 0)
		goto fail;
	for (i = 0; i < nitems(names); i++)
		SYSCTL_ADD_PROC(&sc->sysctls,
		    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
		    names[i], CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_MPSAFE,
		    sc, i, fusb301_status, "A", names[i]);
	return (0);
fail:
	fusb301_release(dev);
	return (error);
}

static device_method_t fusb301_methods[] = {
	DEVMETHOD(device_probe,		fusb301_probe),
	DEVMETHOD(device_attach,	fusb301_attach),
	DEVMETHOD(device_detach,	fusb301_detach),
	DEVMETHOD_END
};
static driver_t fusb301_driver = {
	"fusb301", fusb301_methods, sizeof(struct fusb301_softc)
};
DRIVER_MODULE(fusb301, iicbus, fusb301_driver, 0, 0);
