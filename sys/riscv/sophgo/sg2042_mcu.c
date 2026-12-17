/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/endian.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/sx.h>
#include <sys/sysctl.h>
#include <sys/taskqueue.h>

#include <dev/fdt/fdt_thermal.h>
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/iicbus/iicbus.h>
#include <dev/iicbus/iiconf.h>

#include "fdt_thermal_if.h"
#include "pwmbus_if.h"

#define	MCU_SOC_TEMP		0x04
#define	MCU_BOARD_TEMP		0x05
#define	MCU_UPTIME		0x0b
#define	MCU_POLICY		0x65
#define	MCU_CRITICAL		0x66
#define	MCU_REPOWER		0x67

static const struct {
	const char *name;
	int reg;
	const char *description;
} attributes[] = {
	{ "board_type", 0x00, "Board identifier" },
	{ "firmware_version", 0x01, "Controller firmware revision" },
	{ "pcb_version", 0x02, "PCB revision" },
	{ "soc_temperature", MCU_SOC_TEMP, "SoC temperature" },
	{ "board_temperature", MCU_BOARD_TEMP, "Board temperature" },
	{ "reset_count", 0x0a, "Reset count" },
	{ "uptime", MCU_UPTIME, "Uptime in seconds" },
	{ "reset_reason", 0x0d, "Last reset reason" },
	{ "mcu_type", 0x18, "Controller type" },
	{ "repower_policy", MCU_POLICY, "After cooling: 1 restart, 2 stay off" },
	{ "critical", MCU_CRITICAL, "Shutdown threshold in degrees Celsius" },
	{ "repower", MCU_REPOWER, "Restart threshold in degrees Celsius" },
};

struct sgmcu_softc {
	device_t dev;
	struct sx lock;
};

static int
sgmcu_read(device_t dev, int reg, int *value)
{
	uint8_t buf[2];

	if (iicdev_readfrom(dev, reg, buf, reg == MCU_UPTIME ? 2 : 1,
	    IIC_WAIT) != IIC_NOERR)
		return (EIO);
	*value = reg == MCU_UPTIME ? le16dec(buf) : buf[0];
	return (0);
}

static int
sgmcu_sysctl(SYSCTL_HANDLER_ARGS)
{
	struct sgmcu_softc *sc = arg1;
	int reg = arg2;
	int value, limit, error;
	uint8_t v;

	error = sgmcu_read(sc->dev, reg, &value);
	if (error != 0)
		return (error);
	if (reg == MCU_SOC_TEMP || reg == MCU_BOARD_TEMP)
		value = value * 100 + 27315;
	error = sysctl_handle_int(oidp, &value, 0, req);
	if (error != 0 || req->newptr == NULL)
		return (error);
	if (value < 0 || value > UINT8_MAX)
		return (EINVAL);

	sx_xlock(&sc->lock);
	switch (reg) {
	case MCU_POLICY:
		if (value != 1 && value != 2)
			error = EINVAL;
		break;
	case MCU_CRITICAL:
	case MCU_REPOWER:
		error = sgmcu_read(sc->dev, reg == MCU_CRITICAL ?
		    MCU_REPOWER : MCU_CRITICAL, &limit);
		if (error == 0 && (reg == MCU_CRITICAL ? value < limit :
		    value > limit))
			error = EINVAL;
		break;
	default:
		error = EPERM;
		break;
	}
	v = value;
	if (error == 0 &&
	    iicdev_writeto(sc->dev, reg, &v, 1, IIC_WAIT) != IIC_NOERR)
		error = EIO;
	sx_xunlock(&sc->lock);
	return (error);
}

static int
sgmcu_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_is_compatible(dev, "sophgo,sg2044-hwmon-mcu"))
		device_set_desc(dev, "SOPHGO SG2044 board management controller");
	else if (ofw_bus_is_compatible(dev, "sophgo,sg2042-hwmon-mcu"))
		device_set_desc(dev, "SOPHGO SG2042 board management controller");
	else
		return (ENXIO);
	return (BUS_PROBE_DEFAULT);
}

static int
sgmcu_attach(device_t dev)
{
	struct sgmcu_softc *sc = device_get_softc(dev);
	int flags, reg;
	u_int i;

	sc->dev = dev;
	sx_init(&sc->lock, "SOPHGO temperature limits");
	for (i = 0; i < nitems(attributes); i++) {
		reg = attributes[i].reg;
		flags = reg >= MCU_POLICY ? CTLFLAG_RW : CTLFLAG_RD;
		sysctl_add_oid(device_get_sysctl_ctx(dev),
		    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
		    attributes[i].name, CTLTYPE_INT | flags | CTLFLAG_MPSAFE,
		    sc, reg, sgmcu_sysctl, reg == MCU_SOC_TEMP ||
		    reg == MCU_BOARD_TEMP ? "IK2" : "I",
		    attributes[i].description, NULL);
	}
	OF_device_register_xref(OF_xref_from_node(ofw_bus_get_node(dev)), dev);
	return (0);
}

static int
sgmcu_get_temperature(device_t dev, u_int channel, int *temperature)
{
	int error, value;

	if (channel > 1)
		return (EINVAL);
	error = sgmcu_read(dev, channel == 0 ? MCU_SOC_TEMP : MCU_BOARD_TEMP,
	    &value);
	if (error == 0)
		*temperature = value * 1000;
	return (error);
}

static device_method_t sgmcu_methods[] = {
	DEVMETHOD(device_probe,		sgmcu_probe),
	DEVMETHOD(device_attach,	sgmcu_attach),
	DEVMETHOD(fdt_thermal_get_temperature, sgmcu_get_temperature),
	DEVMETHOD_END
};

static driver_t sgmcu_driver = {
	"sgmcu", sgmcu_methods, sizeof(struct sgmcu_softc)
};
DRIVER_MODULE(sgmcu, iicbus, sgmcu_driver, 0, 0);

struct sgfan_softc {
	device_t pwm;
	struct fdt_thermal cooler;
	struct timeout_task task;
	pcell_t levels[16];
	u_int nlevels, channel, period;
	int state;
	u_int errors;
};

static int
sgfan_apply(struct sgfan_softc *sc, u_int state)
{
	uint64_t duty;
	int error;

	duty = (uint64_t)sc->levels[state] * sc->period / 255;
	error = PWMBUS_CHANNEL_CONFIG(sc->pwm, sc->channel, sc->period, duty);
	if (error == 0)
		error = PWMBUS_CHANNEL_ENABLE(sc->pwm, sc->channel, true);
	if (error == 0)
		sc->state = state;
	return (error);
}

static void
sgfan_schedule(struct sgfan_softc *sc)
{
	uint64_t ticks;

	ticks = howmany((uint64_t)sc->cooler.interval * hz, 1000);
	taskqueue_enqueue_timeout(taskqueue_thread, &sc->task,
	    MIN(MAX(ticks, 1), INT_MAX));
}

static void
sgfan_poll(void *arg, int pending)
{
	struct sgfan_softc *sc = arg;
	u_int state;

	if (fdt_thermal_poll(&sc->cooler, &state) != 0) {
		sc->errors++;
		state = sc->nlevels - 1;
	}
	if (sc->state != state && sgfan_apply(sc, state) != 0) {
		sc->errors++;
		sgfan_apply(sc, sc->nlevels - 1);
	}
	sgfan_schedule(sc);
}

static int
sgfan_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev) || !ofw_bus_is_compatible(dev, "pwm-fan") ||
	    !ofw_bus_node_is_compatible(OF_finddevice("/"), "sophgo,sg2042"))
		return (ENXIO);
	device_set_desc(dev, "SOPHGO SG2042 thermal fan");
	return (BUS_PROBE_DEFAULT);
}

static int
sgfan_attach(device_t dev)
{
	struct sgfan_softc *sc = device_get_softc(dev);
	struct sysctl_oid_list *tree;
	struct sysctl_ctx_list *ctx;
	phandle_t node = ofw_bus_get_node(dev);
	pcell_t pwm[4];
	int len, error;
	u_int i;

	if (OF_getencprop(node, "pwms", pwm, sizeof(pwm)) != sizeof(pwm) ||
	    pwm[2] == 0 || pwm[3] != 0)
		return (EINVAL);
	sc->pwm = OF_device_from_xref(pwm[0]);
	if (sc->pwm == NULL)
		return (ENXIO);
	sc->channel = pwm[1];
	sc->period = pwm[2];
	len = OF_getproplen(node, "cooling-levels");
	if (len <= 0 || len > sizeof(sc->levels) || len % sizeof(pcell_t) ||
	    OF_getencprop(node, "cooling-levels", sc->levels, len) != len)
		return (EINVAL);
	sc->nlevels = len / sizeof(pcell_t);
	for (i = 0; i < sc->nlevels; i++)
		if (sc->levels[i] > 255 ||
		    (i > 0 && sc->levels[i] < sc->levels[i - 1]))
			return (EINVAL);
	error = fdt_thermal_bind(&sc->cooler, dev, sc->nlevels - 1);
	if (error != 0)
		return (error);
	error = sgfan_apply(sc, sc->nlevels - 1);
	if (error != 0) {
		fdt_thermal_unbind(&sc->cooler);
		return (error);
	}
	ctx = device_get_sysctl_ctx(dev);
	tree = SYSCTL_CHILDREN(device_get_sysctl_tree(dev));
	SYSCTL_ADD_INT(ctx, tree, OID_AUTO, "state", CTLFLAG_RD,
	    &sc->state, 0, "Current cooling state");
	SYSCTL_ADD_UINT(ctx, tree, OID_AUTO, "errors", CTLFLAG_RD,
	    &sc->errors, 0, "Failed sensor or fan transactions");
	SYSCTL_ADD_UINT(ctx, tree, OID_AUTO, "maps", CTLFLAG_RD,
	    &sc->cooler.maps, 0, "Bound cooling maps");
	SYSCTL_ADD_UINT(ctx, tree, OID_AUTO, "active", CTLFLAG_RD,
	    &sc->cooler.active, 0, "Active cooling maps");
	SYSCTL_ADD_UINT(ctx, tree, OID_AUTO, "hot", CTLFLAG_RD,
	    &sc->cooler.hot, 0, "Active hot trips");
	SYSCTL_ADD_UINT(ctx, tree, OID_AUTO, "poll_ms", CTLFLAG_RD,
	    &sc->cooler.interval, 0, "Polling interval in milliseconds");
	TIMEOUT_TASK_INIT(taskqueue_thread, &sc->task, 0, sgfan_poll, sc);
	sgfan_schedule(sc);
	return (0);
}

static int
sgfan_shutdown(device_t dev)
{
	struct sgfan_softc *sc = device_get_softc(dev);

	/* Draining a timeout task also prevents it from rearming. */
	taskqueue_drain_timeout(taskqueue_thread, &sc->task);
	return (sgfan_apply(sc, sc->nlevels - 1));
}

static device_method_t sgfan_methods[] = {
	DEVMETHOD(device_probe,		sgfan_probe),
	DEVMETHOD(device_attach,	sgfan_attach),
	DEVMETHOD(device_shutdown,	sgfan_shutdown),
	DEVMETHOD_END
};

static driver_t sgfan_driver = {
	"sgfan", sgfan_methods, sizeof(struct sgfan_softc)
};
DRIVER_MODULE(sgfan, ofwbus, sgfan_driver, 0, 0);
