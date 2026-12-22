/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/gpio.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>
#include <machine/bus.h>

#include <dev/clk/clk.h>
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/fdt/fdt_pinctrl.h>
#include <dev/syscon/syscon.h>

#include "syscon_if.h"
#include "k3_pinctrl.h"

#define	K3_LAST_PAD	152
#define	K3_GPIO_COUNT	128
#define	K3_PAD_WORD_BYTES	sizeof(uint32_t)
#define	K3_PAD_RESERVED_AFTER	130
#define	K3_PAD_RESERVED_WORDS	2
#define	K3_MMC1_DAT3_PAD	132
#define	K3_MMC1_DAT0_PAD	135
#define	K3_MMC1_CLK_PAD	137
#define	K3_VOLT_1V8	1800
#define	K3_VOLT_3V3	3300
#define	K3_APB_UNLOCK1	0xbaba
#define	K3_APB_UNLOCK2	0xeb10
#define	K3_MMC1_JTAG_MUX	5
#define	K3_MUX_MASK		7U
#define	K3_MUX_GPIO		0
#define	K3_PINMUX_PAD_SHIFT	16
#define	K3_PINMUX_FUNCTION_MASK	0xffff
#define	K3_IO_DOMAIN_STRIDE	4
#define	K3_DRIVE_SHIFT		9
#define	K3_PULL_STRENGTH_STRONG	1
#define	STRONG		(1U << 3)
#define	SCHMITT		(1U << 8)
#define	K1_SCHMITT	(3U << 8)
#define	K1_DRIVE_SHIFT	10
#define	K1_DRIVE	(7U << K1_DRIVE_SHIFT)
#define	DRIVE		(15U << K3_DRIVE_SHIFT)
#define	PULL_DOWN	(1U << 13)
#define	PULL_UP		(1U << 14)
#define	PULL_ENABLE	(1U << 15)
#define	PULL_MASK	(PULL_ENABLE | PULL_DOWN | PULL_UP | STRONG)
#define	IO_BASE		0x800
#define	IO_1V8		(1U << 2)
#define	APBC_ASFAR	0x50
#define	APBC_ASSAR	0x54

struct k3pin_domain {
	u_int first;
	u_int last;
	u_int offset;
};

static const struct k3pin_domain k3pin_domains[] = {
	{ 0, 20, 0x04 },
	{ 21, 41, 0x0c },
	{ 76, 98, 0x20 },
	{ 99, 127, 0x10 },
	{ K3_MMC1_DAT3_PAD, K3_MMC1_CLK_PAD, 0x1c },
	{ 138, 144, 0x2c },
};

static const struct k3pin_domain k1pin_domains[] = {
	{ 47, 52, 0x10 },
	{ 75, 80, 0x0c },
	{ 98, 103, 0x20 },
	{ 104, 109, 0x1c },
};

struct k3pin_softc {
	bool k1;
	struct resource *res;
	struct syscon *apbc;
	struct mtx lock;
	clk_t func, bus;
	bool bus_on, func_on;
};

static u_int
k3pin_offset(struct k3pin_softc *sc, u_int pin)
{

	static const uint8_t qspi[] = { 93, 92, 91, 90, 95, 94 };

	if (sc->k1) {
		/* K1 uses separate MFPR ranges for GPIO, QSPI and MMC. */
		if (pin <= 85)
			pin += 1;
		else if (pin <= 92)
			pin += 37;
		else if (pin <= 97)
			pin += 24;
		else if (pin <= 103)
			pin = qspi[pin - 98];
		else if (pin <= 110)
			pin += 6;
		else
			pin += 20;
		return (pin * K3_PAD_WORD_BYTES);
	}

	/* Two reserved words follow the last contiguous pad. */
	return ((pin + (pin > K3_PAD_RESERVED_AFTER ?
	    K3_PAD_RESERVED_WORDS : 0)) * K3_PAD_WORD_BYTES);
}

bool
k3pin_mmc1_is_jtag(device_t dev)
{
	struct k3pin_softc *sc = device_get_softc(dev);
	u_int pin;

	mtx_lock(&sc->lock);
	for (pin = K3_MMC1_DAT3_PAD; pin <= K3_MMC1_DAT0_PAD; pin++) {
		if ((bus_read_4(sc->res, k3pin_offset(sc, pin)) & K3_MUX_MASK) ==
		    K3_MMC1_JTAG_MUX)
			break;
	}
	mtx_unlock(&sc->lock);
	return (pin <= K3_MMC1_DAT0_PAD);
}

static u_int
k3pin_domain(struct k3pin_softc *sc, u_int pin)
{
	const struct k3pin_domain *domains;
	u_int count;

	domains = sc->k1 ? k1pin_domains : k3pin_domains;
	count = sc->k1 ? nitems(k1pin_domains) : nitems(k3pin_domains);
	for (u_int i = 0; i < count; i++) {
		if (pin >= domains[i].first && pin <= domains[i].last)
			return (domains[i].offset);
	}
	return (0);	/* Fixed 1.8 V pads. */
}

static void
k3pin_voltage(struct k3pin_softc *sc, u_int domain, u_int mv)
{
	struct syscon *apbc = sc->apbc;

	/* The key pair permits a single access to the pad supply selector. */
	SYSCON_DEVICE_LOCK(apbc->pdev);
	SYSCON_UNLOCKED_WRITE_4(apbc, APBC_ASFAR, K3_APB_UNLOCK1);
	fence();
	SYSCON_UNLOCKED_WRITE_4(apbc, APBC_ASSAR, K3_APB_UNLOCK2);
	fence();
	bus_write_4(sc->res, IO_BASE + domain,
	    mv == K3_VOLT_1V8 ? IO_1V8 : 0);
	fence();
	SYSCON_DEVICE_UNLOCK(apbc->pdev);
}

static int
k3pin_group(struct k3pin_softc *sc, phandle_t node)
{
	static const uint8_t ma18[] = {
		2, 4, 6, 7, 9, 11, 13, 14, 21, 23, 25, 26, 28, 30, 31, 33
	};
	static const uint8_t ma33[] = {
		3, 5, 7, 9, 11, 13, 15, 17, 25, 27, 29, 31, 33, 35, 37, 38
	};
	static const uint8_t k1ma18[] = { 11, 21, 32, 42 };
	static const uint8_t k1ma33[] = { 7, 10, 13, 16, 19, 23, 26, 29 };
	static const uint8_t k1codes[] = { 0, 2, 4, 6, 1, 3, 5, 7 };
	const uint8_t *ma;
	u_int nma;
	pcell_t *pins, mv, drive, strength;
	uint32_t mask, val, v, domains;
	u_int pin, reg, domain, code;
	bool up, down, off, schmitt, plain;
	int n, i, error;

	up = OF_hasprop(node, "bias-pull-up");
	down = OF_hasprop(node, "bias-pull-down");
	off = OF_hasprop(node, "bias-disable");
	schmitt = OF_hasprop(node, "input-schmitt-enable");
	plain = OF_hasprop(node, "input-schmitt-disable");
	if (up + down + off > 1 || (schmitt && plain))
		return (EINVAL);
	mv = drive = 0;
	if (OF_hasprop(node, "power-source") &&
	    (OF_getencprop(node, "power-source", &mv, sizeof(mv)) !=
	    sizeof(mv) || (mv != K3_VOLT_1V8 && mv != K3_VOLT_3V3)))
		return (EINVAL);
	if (OF_hasprop(node, "drive-strength") &&
	    (OF_getencprop(node, "drive-strength", &drive, sizeof(drive)) !=
	    sizeof(drive) || drive == 0))
		return (EINVAL);

	mask = K3_MUX_MASK;
	val = 0;
	if (up || down || off) {
		mask |= PULL_MASK;
		if (!off)
			val |= PULL_ENABLE | (up ? PULL_UP : PULL_DOWN);
		if (up && (OF_getproplen(node, "bias-pull-up") == 0 ||
		    (OF_getencprop(node, "bias-pull-up", &strength,
		    sizeof(strength)) == sizeof(strength) &&
		    strength == K3_PULL_STRENGTH_STRONG)))
			val |= STRONG;
	}
	if (schmitt || plain) {
		mask |= sc->k1 ? K1_SCHMITT : SCHMITT;
		if (schmitt)
			val |= SCHMITT;
	}
	if (drive != 0) {
		ma = mv == K3_VOLT_3V3 ? ma33 : ma18;
		nma = nitems(ma18);
		if (sc->k1) {
			ma = mv == K3_VOLT_3V3 ? k1ma33 : k1ma18;
			nma = mv == K3_VOLT_3V3 ? nitems(k1ma33) :
			    nitems(k1ma18);
		}
		for (code = 0; code < nma && ma[code] < drive; code++)
			continue;
		if (code == nma)
			return (ERANGE);
		mask |= sc->k1 ? K1_DRIVE : DRIVE;
		val |= sc->k1 ? k1codes[code] << K1_DRIVE_SHIFT :
		    code << K3_DRIVE_SHIFT;
	}

	n = OF_getencprop_alloc_multi(node, "pinmux", sizeof(*pins),
	    (void **)&pins);
	if (n <= 0)
		return (EINVAL);
	error = EINVAL;
	domains = 0;
	for (i = 0; i < n; i++) {
		pin = pins[i] >> K3_PINMUX_PAD_SHIFT;
		domain = k3pin_domain(sc, pin);
		if (pin > (sc->k1 ? K3_GPIO_COUNT - 1 : K3_LAST_PAD) ||
		    (pins[i] & K3_PINMUX_FUNCTION_MASK) > K3_MUX_MASK ||
		    (domain != 0 && drive != 0 && mv == 0) ||
		    (domain == 0 && mv == K3_VOLT_3V3))
			goto out;
		if (domain != 0 && mv != 0)
			domains |= 1U << (domain / K3_IO_DOMAIN_STRIDE);
	}

	mtx_lock(&sc->lock);
	while (domains != 0) {
		domain = ffs(domains) - 1;
		k3pin_voltage(sc, domain * K3_IO_DOMAIN_STRIDE, mv);
		domains &= domains - 1;
	}
	for (i = 0; i < n; i++) {
		pin = pins[i] >> K3_PINMUX_PAD_SHIFT;
		reg = k3pin_offset(sc, pin);
		v = bus_read_4(sc->res, reg);
		bus_write_4(sc->res, reg, (v & ~mask) | val | (pins[i] & K3_MUX_MASK));
	}
	fence();
	mtx_unlock(&sc->lock);
	error = 0;
out:
	OF_prop_free(pins);
	return (error);
}

static int
k3pin_configure(device_t dev, phandle_t xref)
{
	struct k3pin_softc *sc = device_get_softc(dev);
	phandle_t node, child;
	int error;

	node = OF_node_from_xref(xref);
	if (OF_hasprop(node, "pinmux"))
		return (k3pin_group(sc, node));
	for (child = OF_child(node); child > 0; child = OF_peer(child)) {
		error = k3pin_group(sc, child);
		if (error != 0) {
			device_printf(dev, "invalid pad group %#x: %d\n", xref, error);
			return (error);
		}
	}
	return (0);
}

static u_int
k3pin_gpio_mux(struct k3pin_softc *sc, u_int pin)
{

	if (sc->k1) {
		if ((pin >= 70 && pin <= 73) || (pin >= 93 && pin <= 103))
			return (1);
		if (pin >= 104 && pin <= 109)
			return (4);
	}
	return (K3_MUX_GPIO);
}

static int
k3pin_is_gpio(device_t dev, device_t gpio, uint32_t pin, bool *is_gpio)
{
	struct k3pin_softc *sc = device_get_softc(dev);

	if (pin >= K3_GPIO_COUNT)
		return (EINVAL);
	*is_gpio = (bus_read_4(sc->res, k3pin_offset(sc, pin)) &
	    K3_MUX_MASK) == k3pin_gpio_mux(sc, pin);
	return (0);
}

static int
k3pin_get_flags(device_t dev, device_t gpio, uint32_t pin, uint32_t *flags)
{
	struct k3pin_softc *sc = device_get_softc(dev);
	uint32_t v;

	if (pin >= K3_GPIO_COUNT)
		return (EINVAL);
	v = bus_read_4(sc->res, k3pin_offset(sc, pin));
	*flags = 0;
	if ((v & K3_MUX_MASK) == k3pin_gpio_mux(sc, pin) &&
	    (v & PULL_ENABLE) != 0) {
		if (v & PULL_UP)
			*flags |= GPIO_PIN_PULLUP;
		if (v & PULL_DOWN)
			*flags |= GPIO_PIN_PULLDOWN;
	}
	return (0);
}

static int
k3pin_set_flags(device_t dev, device_t gpio, uint32_t pin, uint32_t flags)
{
	struct k3pin_softc *sc = device_get_softc(dev);
	uint32_t bias, v;

	if (pin >= K3_GPIO_COUNT)
		return (EINVAL);
	switch (flags & (GPIO_PIN_PULLUP | GPIO_PIN_PULLDOWN)) {
	case GPIO_PIN_PULLUP:
		bias = PULL_ENABLE | PULL_UP | STRONG;
		break;
	case GPIO_PIN_PULLDOWN:
		bias = PULL_ENABLE | PULL_DOWN;
		break;
	case 0:
		bias = 0;
		break;
	default:
		return (EINVAL);
	}
	mtx_lock(&sc->lock);
	v = bus_read_4(sc->res, k3pin_offset(sc, pin));
	if ((v & K3_MUX_MASK) != k3pin_gpio_mux(sc, pin)) {
		mtx_unlock(&sc->lock);
		return (EBUSY);
	}
	if ((v & PULL_MASK) != bias) {
		bus_write_4(sc->res, k3pin_offset(sc, pin),
		    (v & ~PULL_MASK) | bias);
		fence();
	}
	mtx_unlock(&sc->lock);
	return (0);
}

static int
k3pin_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_is_compatible(dev, "spacemit,k1-pinctrl"))
		device_set_desc(dev, "SpacemiT K1 pin controller");
	else if (ofw_bus_is_compatible(dev, "spacemit,k3-pinctrl"))
		device_set_desc(dev, "SpacemiT K3 pin controller");
	else
		return (ENXIO);
	return (BUS_PROBE_DEFAULT);
}

static int
k3pin_attach(device_t dev)
{
	struct k3pin_softc *sc = device_get_softc(dev);
	int error;

	sc->k1 = ofw_bus_is_compatible(dev, "spacemit,k1-pinctrl");
	error = syscon_get_by_ofw_property(dev, 0, "spacemit,apbc", &sc->apbc);
	if (error != 0)
		return (error);
	sc->res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, 0, RF_ACTIVE);
	if (sc->res == NULL)
		return (ENXIO);
	if (rman_get_size(sc->res) < IO_BASE + APBC_ASSAR - APBC_ASFAR +
	    K3_PAD_WORD_BYTES) {
		error = ENXIO;
		goto fail;
	}
	error = clk_get_by_ofw_name(dev, 0, "bus", &sc->bus);
	if (error != 0)
		goto fail;
	error = clk_get_by_ofw_name(dev, 0, "func", &sc->func);
	if (error != 0)
		goto fail;
	error = clk_enable(sc->bus);
	if (error != 0)
		goto fail;
	sc->bus_on = true;
	error = clk_enable(sc->func);
	if (error != 0)
		goto fail;
	sc->func_on = true;
	mtx_init(&sc->lock, "K3 pads", NULL, MTX_DEF);
	error = fdt_pinctrl_register(dev, NULL);
	if (error == 0)
		return (0);
	mtx_destroy(&sc->lock);
fail:
	if (sc->func_on) {
		(void)clk_disable(sc->func);
		sc->func_on = false;
	}
	if (sc->bus_on) {
		(void)clk_disable(sc->bus);
		sc->bus_on = false;
	}
	if (sc->func != NULL)
		clk_release(sc->func);
	if (sc->bus != NULL)
		clk_release(sc->bus);
	bus_release_resource(dev, sc->res);
	return (error);
}

static device_method_t k3pin_methods[] = {
	DEVMETHOD(device_probe,		k3pin_probe),
	DEVMETHOD(device_attach,	k3pin_attach),
	DEVMETHOD(fdt_pinctrl_configure, k3pin_configure),
	DEVMETHOD(fdt_pinctrl_is_gpio,	k3pin_is_gpio),
	DEVMETHOD(fdt_pinctrl_get_flags, k3pin_get_flags),
	DEVMETHOD(fdt_pinctrl_set_flags, k3pin_set_flags),
	DEVMETHOD_END
};

static driver_t k3pin_driver = {
	"k3pin", k3pin_methods, sizeof(struct k3pin_softc)
};
EARLY_DRIVER_MODULE(k3pin, simplebus, k3pin_driver, 0, 0,
    BUS_PASS_RESOURCE + BUS_PASS_ORDER_LATE);
