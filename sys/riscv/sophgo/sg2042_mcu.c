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

#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/iicbus/iicbus.h>
#include <dev/iicbus/iiconf.h>

#include "fdt_thermal_if.h"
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
