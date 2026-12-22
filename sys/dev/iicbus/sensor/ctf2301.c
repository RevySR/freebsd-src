/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/sx.h>
#include <sys/sysctl.h>
#include <machine/bus.h>

#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/iicbus/iicbus.h>
#include <dev/iicbus/iiconf.h>

#define	LOCAL_HI	0x00
#define	LOCAL_LO	0x15
#define	REMOTE_HI	0x01
#define	REMOTE_LO	0x10
#define	REMOTE_U_HI	0x31
#define	REMOTE_U_LO	0x32
#define	CONFIG		0x03
#define	 CONFIG_STANDBY	(1U << 6)
#define	 CONFIG_TACH	(1U << 2)
#define	TACH_LO		0x46
#define	TACH_HI		0x47
#define	TACH_LIMIT_LO	0x48
#define	TACH_LIMIT_HI	0x49

/* A two-pulse fan is measured over one revolution at 90 kHz. */
#define	TACH_PER_MIN	(90000 * 60)
#define	TACH_MASK	0xfffc	/* Bits 1:0 select the edges to count. */

struct ctf_softc {
	struct sx lock;
	struct sysctl_ctx_list sysctls;
	uint8_t config_changes;
};

static int
ctf_read_byte(device_t dev, uint8_t reg, uint8_t *value)
{

	return (iic2errno(iicdev_readfrom(dev, reg, value, 1, IIC_WAIT)));
}

static int
ctf_write_byte(device_t dev, uint8_t reg, uint8_t value)
{

	return (iic2errno(iicdev_writeto(dev, reg, &value, 1, IIC_WAIT)));
}

static int
ctf_write_pair(device_t dev, uint8_t first, uint8_t second, uint8_t a,
    uint8_t b)
{
	uint8_t old;
	int error;

	error = ctf_read_byte(dev, first, &old);
	if (error != 0)
		return (error);
	error = ctf_write_byte(dev, first, a);
	if (error != 0)
		return (error);
	error = ctf_write_byte(dev, second, b);
	if (error != 0 && ctf_write_byte(dev, first, old) != 0)
		device_printf(dev, "Cannot restore register %#x\n", first);
	return (error);
}

static int
ctf_read(device_t dev, uint8_t hi, uint8_t lo, uint16_t *value)
{
	uint8_t h, l;
	int error;

	error = ctf_read_byte(dev, hi, &h);
	if (error == 0)
		error = ctf_read_byte(dev, lo, &l);
	if (error != 0)
		return (error);
	*value = ((uint16_t)h << 8) | l;
	return (0);
}

static int
ctf_fan(SYSCTL_HANDLER_ARGS)
{
	device_t dev = arg1;
	struct ctf_softc *sc = device_get_softc(dev);
	uint8_t lo, hi;
	uint16_t count;
	int error, rpm;

	/* The low byte latches the high byte of the tachometer count. */
	sx_xlock(&sc->lock);
	error = ctf_read_byte(dev, arg2, &lo);
	if (error == 0)
		error = ctf_read_byte(dev, arg2 == TACH_LO ? TACH_HI :
		    TACH_LIMIT_HI, &hi);
	sx_xunlock(&sc->lock);
	if (error != 0)
		return (error);
	count = ((hi << 8) | lo) & TACH_MASK;
	rpm = count == 0 || count == TACH_MASK ? 0 : TACH_PER_MIN / count;
	error = sysctl_handle_int(oidp, &rpm, 0, req);
	if (error != 0 || req->newptr == NULL)
		return (error);
	if (arg2 != TACH_LIMIT_LO)
		return (EPERM);
	if (rpm < 0)
		return (EINVAL);
	count = rpm == 0 ? TACH_MASK :
	    MIN(TACH_PER_MIN / rpm, TACH_MASK) & TACH_MASK;
	if (count == 0)
		return (ERANGE);

	sx_xlock(&sc->lock);
	error = ctf_write_pair(dev, TACH_LIMIT_LO, TACH_LIMIT_HI,
	    count & 0xff, count >> 8);
	sx_xunlock(&sc->lock);
	return (error);
}

static int
ctf_temperature(SYSCTL_HANDLER_ARGS)
{
	device_t dev = arg1;
	struct ctf_softc *sc = device_get_softc(dev);
	uint16_t v;
	int error, raw, temp;

	sx_xlock(&sc->lock);
	if (arg2 == 0) {
		error = ctf_read(dev, LOCAL_HI, LOCAL_LO, &v);
		if (error == 0)
			raw = (int16_t)(v & 0xfff0);
	} else {
		error = ctf_read(dev, REMOTE_U_HI, REMOTE_U_LO, &v);
		if (error == 0) {
			/* Negative temperatures need the signed register. */
			if (v == 0) {
				error = ctf_read(dev, REMOTE_HI, REMOTE_LO, &v);
				raw = (int16_t)(v & 0xffe0);
			} else
				raw = v & 0xffe0;
		}
	}
	sx_xunlock(&sc->lock);
	if (error != 0)
		return (error);
	/* IK3 takes thousandths of a kelvin. */
	temp = 273150 + (raw * 1000 + (raw < 0 ? -128 : 128)) / 256;
	return (sysctl_handle_int(oidp, &temp, 0, req));
}

static int
ctf_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "sensylink,ctf2301"))
		return (ENXIO);
	device_set_desc(dev, "Sensylink CTF2301 temperature monitor");
	return (BUS_PROBE_DEFAULT);
}

static int
ctf_attach(device_t dev)
{
	struct ctf_softc *sc = device_get_softc(dev);
	struct sysctl_oid_list *tree;
	struct sysctl_ctx_list *ctx;
	phandle_t node;
	uint16_t v;
	uint8_t config, original;
	int error;

	error = ctf_read(dev, LOCAL_HI, LOCAL_LO, &v);
	if (error != 0)
		return (error);
	error = ctf_read_byte(dev, CONFIG, &original);
	if (error != 0)
		return (error);
	config = original & ~CONFIG_STANDBY;
	/* ALERT and TACH share a pin.  Keep a wired interrupt available. */
	node = ofw_bus_get_node(dev);
	if (!OF_hasprop(node, "interrupts") &&
	    !OF_hasprop(node, "interrupts-extended"))
		config |= CONFIG_TACH;
	sc->config_changes = config ^ original;
	if (sc->config_changes != 0) {
		error = ctf_write_byte(dev, CONFIG, config);
		if (error != 0)
			return (error);
	}
	sx_init(&sc->lock, "CTF2301");
	ctx = &sc->sysctls;
	sysctl_ctx_init(ctx);
	tree = SYSCTL_CHILDREN(device_get_sysctl_tree(dev));
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "local",
	    CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_MPSAFE, dev, 0,
	    ctf_temperature, "IK3", "Local temperature");
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "remote",
	    CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_MPSAFE, dev, 1,
	    ctf_temperature, "IK3", "Remote diode temperature");
	if ((config & CONFIG_TACH) != 0) {
		SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "fan_rpm",
		    CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_MPSAFE, dev, TACH_LO,
		    ctf_fan, "I", "Fan speed in RPM");
		SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "fan_min",
		    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev,
		    TACH_LIMIT_LO, ctf_fan, "I", "Low fan speed limit in RPM");
	}
	return (0);
}

static int
ctf_detach(device_t dev)
{
	struct ctf_softc *sc = device_get_softc(dev);
	uint8_t config;
	int error;

	error = sysctl_ctx_free(&sc->sysctls);
	if (error != 0)
		return (error);
	if (sc->config_changes != 0) {
		error = ctf_read_byte(dev, CONFIG, &config);
		if (error == 0) {
			config &= ~(sc->config_changes & CONFIG_TACH);
			config |= sc->config_changes & CONFIG_STANDBY;
			error = ctf_write_byte(dev, CONFIG, config);
		}
		if (error != 0)
			device_printf(dev, "Cannot restore configuration: %d\n",
			    error);
	}
	sx_destroy(&sc->lock);
	return (0);
}

static device_method_t ctf_methods[] = {
	DEVMETHOD(device_probe,		ctf_probe),
	DEVMETHOD(device_attach,	ctf_attach),
	DEVMETHOD(device_detach,	ctf_detach),
	DEVMETHOD_END
};
static driver_t ctf_driver = {
	"ctf2301", ctf_methods, sizeof(struct ctf_softc)
};
DRIVER_MODULE(ctf2301, iicbus, ctf_driver, 0, 0);
