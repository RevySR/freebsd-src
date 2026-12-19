/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/clock.h>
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
#include <dev/regulator/regulator.h>

#include "clock_if.h"
#include "regdev_if.h"

#define	P1_TIME		0x0d
#define	P1_CTRL		0x1d
#define	 RTC_EN		(1U << 2)
#define	P1_BUCK		0x47
#define	P1_ALDO		0x5b
#define	P1_DLDO		0x67
#define	P1_RAIL_STRIDE	3
#define	P1_RAIL_ENABLE	(1U << 0)
#define	P1_VSEL_OFFSET	1

/* The last buck selector and LDO selectors below 11 are not voltages. */
static struct regulator_range p1_buck_ranges[] = {
	REG_RANGE_INIT(0, 170, 500000, 5000),
	REG_RANGE_INIT(171, 254, 1375000, 25000),
};

static struct regulator_range p1_ldo_ranges[] = {
	REG_RANGE_INIT(11, 127, 500000, 25000),
};

struct p1_voltage {
	struct regulator_range *ranges;
	int nranges;
	uint8_t mask;
};

static const struct p1_voltage p1_buck = {
	p1_buck_ranges, nitems(p1_buck_ranges), 0xff
};

static const struct p1_voltage p1_ldo = {
	p1_ldo_ranges, nitems(p1_ldo_ranges), 0x7f
};

struct p1_rail_def {
	const char	*name;
	char		*supply;
	uint8_t		reg;
	const struct p1_voltage *voltage;
};

#define	P1_RAIL(_name, _num, _base, _input)				\
	{ _name #_num, _input "-supply",				\
	    (_base) + ((_num) - 1) * P1_RAIL_STRIDE,			\
	    (_base) == P1_BUCK ? &p1_buck : &p1_ldo }

/* Register the buck converters before LDOs that can use their outputs. */
static const struct p1_rail_def p1_rails[] = {
	P1_RAIL("buck", 1, P1_BUCK, "vin1"),
	P1_RAIL("buck", 2, P1_BUCK, "vin2"),
	P1_RAIL("buck", 3, P1_BUCK, "vin3"),
	P1_RAIL("buck", 4, P1_BUCK, "vin4"),
	P1_RAIL("buck", 5, P1_BUCK, "vin5"),
	P1_RAIL("buck", 6, P1_BUCK, "vin6"),
	P1_RAIL("aldo", 1, P1_ALDO, "aldoin"),
	P1_RAIL("aldo", 2, P1_ALDO, "aldoin"),
	P1_RAIL("aldo", 3, P1_ALDO, "aldoin"),
	P1_RAIL("aldo", 4, P1_ALDO, "aldoin"),
	P1_RAIL("dldo", 1, P1_DLDO, "dldoin1"),
	P1_RAIL("dldo", 2, P1_DLDO, "dldoin1"),
	P1_RAIL("dldo", 3, P1_DLDO, "dldoin1"),
	P1_RAIL("dldo", 4, P1_DLDO, "dldoin1"),
	P1_RAIL("dldo", 5, P1_DLDO, "dldoin2"),
	P1_RAIL("dldo", 6, P1_DLDO, "dldoin2"),
	P1_RAIL("dldo", 7, P1_DLDO, "dldoin2"),
};

struct p1_softc {
	struct sx lock;
	phandle_t xref[nitems(p1_rails)];
	u_int regulators;
};

struct p1_rail {
	uint8_t reg;
	const struct p1_voltage *voltage;
};

static int
p1_read(device_t dev, uint8_t reg, uint8_t *data, size_t len)
{

	return (iic2errno(iicdev_readfrom(dev, reg, data, len, IIC_WAIT)));
}

static int
p1_update(device_t dev, uint8_t reg, uint8_t mask, uint8_t value)
{
	uint8_t v;
	int error;

	error = p1_read(dev, reg, &v, 1);
	if (error != 0 || (v & mask) == value)
		return (error);
	v = (v & ~mask) | value;
	return (iic2errno(iicdev_writeto(dev, reg, &v, 1, IIC_WAIT)));
}

static int
p1_gettime(device_t dev, struct timespec *ts)
{
	struct p1_softc *sc = device_get_softc(dev);
	struct clocktime ct = {};
	uint8_t ctrl, a[6], b[6];
	int error, i;

	sx_xlock(&sc->lock);
	if ((error = p1_read(dev, P1_CTRL, &ctrl, 1)) != 0)
		goto out;
	if ((ctrl & RTC_EN) == 0) {
		error = EINVAL;
		goto out;
	}
	/* The counters can roll over during a multi-byte read. */
	if ((error = p1_read(dev, P1_TIME, a, sizeof(a))) != 0)
		goto out;
	for (i = 0; i < 20; i++) {
		if ((error = p1_read(dev, P1_TIME, b, sizeof(b))) != 0)
			goto out;
		if (memcmp(a, b, sizeof(a)) == 0)
			break;
		memcpy(a, b, sizeof(a));
	}
	if (i == 20) {
		error = EIO;
		goto out;
	}
	ct.sec = a[0] & 0x3f;
	ct.min = a[1] & 0x3f;
	ct.hour = a[2] & 0x1f;
	ct.day = (a[3] & 0x1f) + 1;
	ct.mon = (a[4] & 0x0f) + 1;
	ct.year = 2000 + (a[5] & 0x3f);
	clock_dbgprint_ct(dev, CLOCK_DBG_READ, &ct);
	error = clock_ct_to_ts(&ct, ts);
out:
	sx_xunlock(&sc->lock);
	return (error);
}

static int
p1_settime(device_t dev, struct timespec *ts)
{
	struct p1_softc *sc = device_get_softc(dev);
	struct clocktime ct;
	uint8_t t[6];
	int error;

	clock_ts_to_ct(ts, &ct);
	if (ct.year < 2000 || ct.year > 2063)
		return (ERANGE);
	t[0] = ct.sec;
	t[1] = ct.min;
	t[2] = ct.hour;
	t[3] = ct.day - 1;
	t[4] = ct.mon - 1;
	t[5] = ct.year - 2000;

	sx_xlock(&sc->lock);
	error = p1_update(dev, P1_CTRL, RTC_EN, 0);
	if (error == 0)
		error = iic2errno(iicdev_writeto(dev, P1_TIME, t, sizeof(t),
		    IIC_WAIT));
	/* Do not start a partially written clock. */
	if (error == 0)
		error = p1_update(dev, P1_CTRL, RTC_EN, RTC_EN);
	sx_xunlock(&sc->lock);
	return (error);
}

static int
p1_status(struct regnode *node, int *status)
{
	struct p1_rail *r = regnode_get_softc(node);
	uint8_t v;
	int error;

	error = p1_read(regnode_get_device(node), r->reg, &v, 1);
	if (error == 0)
		*status = (v & P1_RAIL_ENABLE) ? REGULATOR_STATUS_ENABLED : 0;
	return (error);
}

static int
p1_enable(struct regnode *node, bool on, int *delay)
{
	struct p1_rail *r = regnode_get_softc(node);
	struct regnode_std_param *p = regnode_get_stdparam(node);

	*delay = on ? p->enable_delay : 0;
	if (!on && p->always_on)
		return (EBUSY);
	return (p1_update(regnode_get_device(node), r->reg, P1_RAIL_ENABLE,
	    on ? P1_RAIL_ENABLE : 0));
}

static int
p1_decode_voltage(const struct p1_voltage *v, uint8_t sel, int *uv)
{

	return (regulator_range_sel8_to_volt(v->ranges, v->nranges,
	    sel & v->mask, uv));
}

static int
p1_select_voltage(struct regnode *node, int min, int max, uint8_t *sel)
{
	struct p1_rail *r = regnode_get_softc(node);
	struct regnode_std_param *p = regnode_get_stdparam(node);

	min = MAX(min, p->min_uvolt);
	max = MIN(max, p->max_uvolt);
	if (min > max)
		return (ERANGE);
	return (regulator_range_volt_to_sel8(r->voltage->ranges,
	    r->voltage->nranges, min, max, sel));
}

static int
p1_check_voltage(struct regnode *node, int uv)
{
	uint8_t sel;

	return (p1_select_voltage(node, uv, uv, &sel));
}

static int
p1_get_voltage(struct regnode *node, int *uv)
{
	struct p1_rail *r = regnode_get_softc(node);
	uint8_t v;
	int error;

	error = p1_read(regnode_get_device(node), r->reg + P1_VSEL_OFFSET,
	    &v, 1);
	if (error != 0)
		return (error);
	return (p1_decode_voltage(r->voltage, v, uv));
}

static int
p1_set_voltage(struct regnode *node, int min, int max, int *delay)
{
	struct p1_rail *r = regnode_get_softc(node);
	struct regnode_std_param *p = regnode_get_stdparam(node);
	int error, old, status, uv;
	uint8_t sel;

	*delay = 0;
	error = p1_select_voltage(node, min, max, &sel);
	if (error != 0)
		return (error);
	error = p1_status(node, &status);
	if (error != 0)
		return (error);
	/* An inactive rail can hold a sleep selector with no voltage. */
	if ((status & REGULATOR_STATUS_ENABLED) != 0) {
		error = p1_get_voltage(node, &old);
		if (error != 0)
			return (error);
		error = p1_decode_voltage(r->voltage, sel, &uv);
		if (error != 0 || old == uv)
			return (error);
		if (p->ramp_delay > 0)
			*delay = howmany(abs(uv - old), p->ramp_delay);
	}
	return (p1_update(regnode_get_device(node), r->reg + P1_VSEL_OFFSET,
	    r->voltage->mask, sel));
}

static regnode_method_t p1_rail_methods[] = {
	REGNODEMETHOD(regnode_status,		p1_status),
	REGNODEMETHOD(regnode_enable,		p1_enable),
	REGNODEMETHOD(regnode_get_voltage,	p1_get_voltage),
	REGNODEMETHOD(regnode_check_voltage,	p1_check_voltage),
	REGNODEMETHOD(regnode_set_voltage,	p1_set_voltage),
	REGNODEMETHOD_END
};
DEFINE_CLASS_1(p1_rail, p1_rail_class, p1_rail_methods,
    sizeof(struct p1_rail), regnode_class);

static void
p1_regulators(device_t dev)
{
	struct p1_softc *sc = device_get_softc(dev);
	const struct p1_rail_def *rail;
	const struct p1_voltage *voltage;
	struct regnode_init_def def;
	struct p1_rail *r;
	struct regnode *reg;
	regulator_t parent;
	phandle_t pmic, root, node;
	char name[40];
	int error, n;
	u_int id;

	pmic = ofw_bus_get_node(dev);
	root = ofw_bus_find_child(pmic, "regulators");
	if (root <= 0)
		return;
	for (id = 0; id < nitems(p1_rails); id++) {
		rail = &p1_rails[id];
		node = ofw_bus_find_child(root, rail->name);
		if (node <= 0 || !ofw_bus_node_status_okay(node))
			continue;
		memset(&def, 0, sizeof(def));
		n = OF_getprop(node, "regulator-name", name, sizeof(name));
		if (n <= 1 || n > sizeof(name) || name[n - 1] != '\0')
			snprintf(name, sizeof(name), "%s_%s",
			    device_get_nameunit(dev), rail->name);
		def.name = name;
		def.id = id;
		def.ofw_node = node;
		voltage = rail->voltage;
		def.std_param.min_uvolt = voltage->ranges[0].min_uvolt;
		error = p1_decode_voltage(voltage,
		    voltage->ranges[voltage->nranges - 1].max_sel,
		    &def.std_param.max_uvolt);
		if (error != 0)
			continue;
		OF_getencprop(node, "regulator-min-microvolt",
		    &def.std_param.min_uvolt, sizeof(int));
		OF_getencprop(node, "regulator-max-microvolt",
		    &def.std_param.max_uvolt, sizeof(int));
		OF_getencprop(node, "regulator-ramp-delay",
		    &def.std_param.ramp_delay, sizeof(int));
		OF_getencprop(node, "regulator-enable-ramp-delay",
		    &def.std_param.enable_delay, sizeof(int));
		def.std_param.always_on = OF_hasprop(node, "regulator-always-on");
		def.std_param.boot_on = OF_hasprop(node, "regulator-boot-on");
		if (def.std_param.boot_on || def.std_param.always_on)
			def.flags |= REGULATOR_FLAGS_NOT_DISABLE;

		/* A supply on this PMIC may have a generated regulator name. */
		parent = NULL;
		if (OF_hasprop(pmic, rail->supply)) {
			error = regulator_get_by_ofw_property(dev, pmic,
			    rail->supply, &parent);
			if (error != 0) {
				device_printf(dev, "%s: cannot resolve %s: %d\n",
				    rail->name, rail->supply, error);
				continue;
			}
			def.parent_name = __DECONST(char *,
			    regulator_get_name(parent));
		}
		reg = regnode_create(dev, &p1_rail_class, &def);
		if (parent != NULL)
			regulator_release(parent);
		if (reg == NULL)
			continue;
		r = regnode_get_softc(reg);
		r->reg = rail->reg;
		r->voltage = voltage;
		if (regnode_register(reg) != NULL) {
			sc->xref[id] = OF_xref_from_node(node);
			sc->regulators++;
		}
	}
}

static int
p1_map(device_t dev, phandle_t xref, int ncells, pcell_t *cells, intptr_t *id)
{
	struct p1_softc *sc = device_get_softc(dev);
	u_int i;

	if (xref <= 0 || ncells != 0)
		return (EINVAL);
	for (i = 0; i < nitems(sc->xref); i++) {
		if (sc->xref[i] == xref) {
			*id = i;
			return (0);
		}
	}
	return (ENXIO);
}

static int
p1_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) || !ofw_bus_is_compatible(dev, "spacemit,p1"))
		return (ENXIO);
	device_set_desc(dev, "SpacemiT P1 PMIC and RTC");
	return (BUS_PROBE_DEFAULT);
}

static int
p1_attach(device_t dev)
{
	struct p1_softc *sc = device_get_softc(dev);
	uint8_t v;
	int error;

	error = p1_read(dev, P1_CTRL, &v, 1);
	if (error != 0)
		return (error);
	sx_init(&sc->lock, "P1 RTC");
	p1_regulators(dev);
	SYSCTL_ADD_UINT(device_get_sysctl_ctx(dev),
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
	    "regulators", CTLFLAG_RD, &sc->regulators, 0, "Registered regulators");
	clock_register(dev, 1000000);
	return (0);
}

static int
p1_detach(device_t dev)
{

	/* Regulator nodes retain references to the provider. */
	return (EBUSY);
}

static device_method_t p1_methods[] = {
	DEVMETHOD(device_probe,		p1_probe),
	DEVMETHOD(device_attach,	p1_attach),
	DEVMETHOD(device_detach,	p1_detach),
	DEVMETHOD(clock_gettime,	p1_gettime),
	DEVMETHOD(clock_settime,	p1_settime),
	DEVMETHOD(regdev_map,		p1_map),
	DEVMETHOD_END
};

static driver_t p1_driver = {
	"spmic", p1_methods, sizeof(struct p1_softc)
};
EARLY_DRIVER_MODULE(spmic, iicbus, p1_driver, 0, 0,
    BUS_PASS_SUPPORTDEV + BUS_PASS_ORDER_LAST);
