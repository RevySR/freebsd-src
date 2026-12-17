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
#include <sys/mutex.h>
#include <sys/rman.h>
#include <machine/bus.h>

#include <dev/ofw/openfirm.h>
#include <dev/fdt/fdt_pinctrl.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include "fdt_pinctrl_if.h"

#define	SG2042_NPADS	182
#define	SG2042_FIXED	157
#define	SG2044_NPADS	207
#define	SG2044_FIXED	180
#define	PULL_EN		(1U << 0)
#define	PULL_UP		(1U << 1)
#define	PU_EN		(1U << 2)
#define	PD_EN		(1U << 3)
#define	MUX_MASK	(3U << 4)
#define	DRIVE_MASK	(15U << 6)
#define	SCHMITT		(1U << 10)
#define	OUTPUT_EN	(1U << 11)

static const uint16_t sg2042_strengths[] = {
	5400, 8100, 10700, 13400, 16100, 18800, 21400, 24100,
	26800, 29400, 32100, 34800, 37400, 40100, 42800, 45400
};

static const uint16_t sg2044_strengths[] = {
	3200, 6400, 9600, 12700, 15900, 19100, 22200, 25300,
	29500, 32700, 35900, 39000, 42000, 45200, 48300, 51400
};

struct sgpin_softc {
	const uint16_t *strengths;
	u_int npads;
	u_int fixed;
	struct resource *regs;
	struct mtx lock;
};

static int
sgpin_group(struct sgpin_softc *sc, phandle_t group)
{
	pcell_t *pins, drive;
	uint32_t mask, val, off, shift, reg, mux, pin;
	bool up, down, disable, schmitt, plain, separate;
	int n, i, ds;

	up = OF_hasprop(group, "bias-pull-up");
	down = OF_hasprop(group, "bias-pull-down");
	disable = OF_hasprop(group, "bias-disable");
	schmitt = OF_hasprop(group, "input-schmitt-enable");
	plain = OF_hasprop(group, "input-schmitt-disable");
	if (up + down + disable > 1 || (schmitt && plain))
		return (EINVAL);
	ds = -1;
	if (OF_getencprop(group, "drive-strength-microamp", &drive,
	    sizeof(drive)) == sizeof(drive) && drive != 0) {
		CTASSERT(nitems(sg2042_strengths) == nitems(sg2044_strengths));
		for (ds = 0; ds < nitems(sg2042_strengths); ds++)
			if (sc->strengths[ds] >= drive)
				break;
		if (ds == nitems(sg2042_strengths))
			return (EINVAL);
	}

	n = OF_getencprop_alloc_multi(group, "pinmux", sizeof(*pins),
	    (void **)&pins);
	if (n <= 0)
		return (EINVAL);
	for (i = 0; i < n; i++) {
		if ((pins[i] & 0xffff) >= sc->npads || (pins[i] >> 16) > 3) {
			OF_prop_free(pins);
			return (EINVAL);
		}
	}
	mtx_lock(&sc->lock);
	for (i = 0; i < n; i++) {
		pin = pins[i] & 0xffff;
		mux = pins[i] >> 16;
		mask = val = 0;
		if (pin < sc->fixed) {
			mask |= MUX_MASK;
			val |= mux << 4;
		}
		/* Only SG2042 uses independent pull bits on RGMII and I2C. */
		separate = sc->npads == SG2042_NPADS &&
		    ((pin >= 49 && pin <= 64) || (pin >= 73 && pin <= 80));
		if (up || down || disable) {
			if (separate) {
				mask |= PU_EN | PD_EN;
				val |= up ? PU_EN : down ? PD_EN : 0;
			} else {
				mask |= PULL_EN | PULL_UP;
				val |= disable ? 0 : PULL_EN | (up ? PULL_UP : 0);
			}
		}
		if (ds >= 0) {
			mask |= DRIVE_MASK;
			val |= ds << 6;
			if (pin < sc->fixed) {
				mask |= OUTPUT_EN;
				val |= OUTPUT_EN;
			}
		}
		if (plain || schmitt) {
			mask |= SCHMITT;
			if (schmitt)
				val |= SCHMITT;
		}

		/* Each word contains two independently controlled pads. */
		off = 4 * (pin / 2);
		shift = 16 * (pin % 2);
		reg = bus_read_4(sc->regs, off);
		reg = (reg & ~(mask << shift)) | (val << shift);
		bus_write_4(sc->regs, off, reg);
	}
	mtx_unlock(&sc->lock);
	OF_prop_free(pins);
	return (0);
}

static int
sgpin_configure(device_t dev, phandle_t xref)
{
	struct sgpin_softc *sc = device_get_softc(dev);
	phandle_t node, group;
	int error;

	node = OF_node_from_xref(xref);
	if (OF_hasprop(node, "pinmux"))
		return (sgpin_group(sc, node));
	for (group = OF_child(node); group > 0; group = OF_peer(group)) {
		error = sgpin_group(sc, group);
		if (error != 0)
			return (error);
	}
	return (0);
}

static int
sgpin_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_is_compatible(dev, "sophgo,sg2044-pinctrl"))
		device_set_desc(dev, "SOPHGO SG2044 pin controller");
	else if (ofw_bus_is_compatible(dev, "sophgo,sg2042-pinctrl"))
		device_set_desc(dev, "SOPHGO SG2042 pin controller");
	else
		return (ENXIO);
	return (BUS_PROBE_DEFAULT);
}

static int
sgpin_attach(device_t dev)
{
	struct sgpin_softc *sc = device_get_softc(dev);
	int rid = 0;

	sc->regs = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (sc->regs == NULL)
		return (ENXIO);
	if (ofw_bus_is_compatible(dev, "sophgo,sg2044-pinctrl")) {
		sc->strengths = sg2044_strengths;
		sc->npads = SG2044_NPADS;
		sc->fixed = SG2044_FIXED;
	} else {
		sc->strengths = sg2042_strengths;
		sc->npads = SG2042_NPADS;
		sc->fixed = SG2042_FIXED;
	}
	if (rman_get_size(sc->regs) < 4 * howmany(sc->npads, 2)) {
		bus_release_resource(dev, SYS_RES_MEMORY, rid, sc->regs);
		return (EINVAL);
	}
	mtx_init(&sc->lock, "SOPHGO pin control", NULL, MTX_DEF);
	fdt_pinctrl_register(dev, NULL);
	fdt_pinctrl_configure_tree(dev);
	return (0);
}

static device_method_t sgpin_methods[] = {
	DEVMETHOD(device_probe,		sgpin_probe),
	DEVMETHOD(device_attach,	sgpin_attach),
	DEVMETHOD(fdt_pinctrl_configure,	sgpin_configure),
	DEVMETHOD_END
};

static driver_t sgpin_driver = {
	"sgpin", sgpin_methods, sizeof(struct sgpin_softc)
};
EARLY_DRIVER_MODULE(sgpin, simplebus, sgpin_driver, 0, 0,
    BUS_PASS_RESOURCE + BUS_PASS_ORDER_MIDDLE);
