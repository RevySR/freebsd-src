/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include "opt_platform.h"

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/gpio.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/rman.h>
#include <machine/bus.h>
#include <machine/intr.h>
#include <dev/clk/clk.h>
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/fdt/fdt_pinctrl.h>
#include <dev/gpio/gpiobusvar.h>
#include <dt-bindings/interrupt-controller/irq.h>

#include "pic_if.h"

#define	LEVEL		0x00
#define	DIRECTION	0x04
#define	SET_OUT		0x08
#define	CLEAR_OUT	0x0c
#define	EDGE_STATUS	0x18
#define	SET_RISE	0x24
#define	CLEAR_RISE	0x28
#define	SET_FALL	0x2c
#define	CLEAR_FALL	0x30
#define	AP_MASK		0x34
#define	K3_GPIO_REG_BYTES	sizeof(uint32_t)
#define	K3_GPIO_FDT_CELLS	3
#define	K3_GPIO_RANGE_CELLS	5
#define	K3_GPIO_RANGE_XREF	0
#define	K3_GPIO_RANGE_GPIO_OFFSET	1
#define	K3_GPIO_RANGE_PIN_OFFSET	2
#define	K3_GPIO_RANGE_PIN_START	3
#define	K3_GPIO_RANGE_PIN_COUNT	4
#define	K3_GPIO_BANK_COUNT	4
#define	K3_GPIO_LINES_PER_BANK	32
#define	K3_GPIO_BANK_STRIDE	0x40
#define	K3_GPIO_BANK1_OFFSET	K3_GPIO_BANK_STRIDE
#define	K3_GPIO_BANK2_OFFSET	(2 * K3_GPIO_BANK_STRIDE)
#define	K3_GPIO_BANK3_OFFSET	0x100
#define	K3_GPIO_RESOURCE_BASE	0xd4019000
#define	PIN_BIT(p)	(1U << ((p) % K3_GPIO_LINES_PER_BANK))
#define	PRESETS		(GPIO_PIN_PRESET_LOW | GPIO_PIN_PRESET_HIGH)
#define	PULLS		(GPIO_PIN_PULLUP | GPIO_PIN_PULLDOWN)

/* K1 interleaves three banks at each register. Bank 3 is separate. */
#define	K1_GPIO_INTERLEAVE	3
static const uint16_t k1_banks[] = {
	0, K3_GPIO_REG_BYTES, 2 * K3_GPIO_REG_BYTES, K3_GPIO_BANK3_OFFSET
};

static const uint16_t k3_banks[] = {
	0, K3_GPIO_BANK1_OFFSET, K3_GPIO_BANK2_OFFSET, K3_GPIO_BANK3_OFFSET
};

struct k3gpio_irq {
	struct intr_irqsrc isrc;
	u_int pin;
	uint32_t mode;
};

struct k3gpio_softc {
	const uint16_t *banks;
	u_int stride;
	struct resource *res, *irq;
	struct mtx lock;
	device_t bus, pinctrl;
	clk_t core, pclk;
	void *cookie;
	u_int npins;
	bool pclk_on, core_on;
	struct k3gpio_irq lines[K3_GPIO_LINES_PER_BANK * K3_GPIO_BANK_COUNT];
};

static device_t
k3gpio_bus(device_t dev)
{
	struct k3gpio_softc *sc = device_get_softc(dev);

	return (sc->bus);
}

static phandle_t
k3gpio_node(device_t dev, device_t child)
{

	return (ofw_bus_get_node(dev));
}

static int
k3gpio_map(device_t dev, phandle_t node, phandle_t parent, int n,
    pcell_t *cells, uint32_t *pin, uint32_t *flags)
{
	struct k3gpio_softc *sc = device_get_softc(dev);

	if (n != K3_GPIO_FDT_CELLS ||
	    cells[0] >= sc->npins / K3_GPIO_LINES_PER_BANK ||
	    cells[1] >= K3_GPIO_LINES_PER_BANK)
		return (EINVAL);
	*pin = cells[0] * K3_GPIO_LINES_PER_BANK + cells[1];
	*flags = cells[2];
	return (0);
}

static int
k3gpio_max(device_t dev, int *pin)
{
	struct k3gpio_softc *sc = device_get_softc(dev);

	*pin = sc->npins - 1;
	return (0);
}

static int
k3gpio_name(device_t dev, uint32_t pin, char *name)
{
	struct k3gpio_softc *sc = device_get_softc(dev);

	if (pin >= sc->npins)
		return (EINVAL);
	snprintf(name, GPIOMAXNAME, "GPIO%u", pin);
	return (0);
}

static int
k3gpio_caps(device_t dev, uint32_t pin, uint32_t *caps)
{
	struct k3gpio_softc *sc = device_get_softc(dev);

	if (pin >= sc->npins)
		return (EINVAL);
	*caps = GPIO_PIN_INPUT | GPIO_PIN_OUTPUT | PRESETS;
	if (sc->pinctrl != NULL)
		*caps |= PULLS;
	if (sc->cookie != NULL)
		*caps |= GPIO_INTR_EDGE_MASK;
	return (0);
}

static int
k3gpio_flags(device_t dev, uint32_t pin, uint32_t *flags)
{
	struct k3gpio_softc *sc = device_get_softc(dev);
	int error;

	if (pin >= sc->npins)
		return (EINVAL);
	*flags = 0;
	if (sc->pinctrl != NULL) {
		error = FDT_PINCTRL_GET_FLAGS(sc->pinctrl, dev, pin, flags);
		if (error != 0)
			return (error);
	}
	*flags |= bus_read_4(sc->res,
	    sc->banks[pin / K3_GPIO_LINES_PER_BANK] +
	    sc->stride * DIRECTION) & PIN_BIT(pin) ?
	    GPIO_PIN_OUTPUT : GPIO_PIN_INPUT;
	return (0);
}

static int
k3gpio_config_32(device_t dev, uint32_t first, uint32_t count, uint32_t *flags)
{
	struct k3gpio_softc *sc = device_get_softc(dev);
	uint32_t bit, clear, dir, f, i, mask, off, set, v;
	bool is_gpio;
	int error;

	if (first >= sc->npins || count == 0 ||
	    count > K3_GPIO_LINES_PER_BANK - first % K3_GPIO_LINES_PER_BANK)
		return (EINVAL);
	mask = dir = set = clear = 0;
	for (i = 0; i < count; i++) {
		f = flags[i];
		if ((f & (GPIO_PIN_INPUT | GPIO_PIN_OUTPUT)) == 0)
			continue;
		if ((f & PRESETS) == PRESETS || (f & PULLS) == PULLS ||
		    ((f & ~PULLS) != GPIO_PIN_INPUT &&
		    (f & ~(PRESETS | PULLS)) != GPIO_PIN_OUTPUT))
			return (EINVAL);
		if (sc->pinctrl == NULL && (f & PULLS) != 0)
			return (EOPNOTSUPP);
		if (sc->pinctrl != NULL && count > 1) {
			error = FDT_PINCTRL_IS_GPIO(sc->pinctrl, dev,
			    first + i, &is_gpio);
			if (error != 0)
				return (error);
			if (!is_gpio)
				return (EBUSY);
		}
		bit = PIN_BIT(first + i);
		mask |= bit;
		if (f & GPIO_PIN_OUTPUT)
			dir |= bit;
		if (f & GPIO_PIN_PRESET_HIGH)
			set |= bit;
		if (f & GPIO_PIN_PRESET_LOW)
			clear |= bit;
	}
	if (mask == 0)
		return (0);
	if (sc->pinctrl != NULL) {
		for (i = 0; i < count; i++) {
			if ((mask & PIN_BIT(first + i)) == 0)
				continue;
			error = FDT_PINCTRL_SET_FLAGS(sc->pinctrl, dev,
			    first + i, flags[i]);
			if (error != 0)
				return (error);
		}
	}

	/* Preload output latches before switching the direction bits. */
	off = sc->banks[first / K3_GPIO_LINES_PER_BANK];
	mtx_lock_spin(&sc->lock);
	if (set != 0)
		bus_write_4(sc->res, off + sc->stride * SET_OUT, set);
	if (clear != 0)
		bus_write_4(sc->res, off + sc->stride * CLEAR_OUT, clear);
	if ((set | clear) != 0)
		fence();
	v = bus_read_4(sc->res, off + sc->stride * DIRECTION);
	bus_write_4(sc->res, off + sc->stride * DIRECTION, (v & ~mask) | dir);
	fence();
	mtx_unlock_spin(&sc->lock);
	return (0);
}

static int
k3gpio_setflags(device_t dev, uint32_t pin, uint32_t flags)
{

	if ((flags & (GPIO_PIN_INPUT | GPIO_PIN_OUTPUT)) == 0)
		return (EINVAL);
	return (k3gpio_config_32(dev, pin, 1, &flags));
}

static int
k3gpio_access_32(device_t dev, uint32_t first, uint32_t clear, uint32_t change,
    uint32_t *orig)
{
	struct k3gpio_softc *sc = device_get_softc(dev);
	uint32_t off, level, mask, set;
	int error;

	if (first >= sc->npins || first % K3_GPIO_LINES_PER_BANK != 0)
		return (EINVAL);
	off = sc->banks[first / K3_GPIO_LINES_PER_BANK];
	mask = clear | change;
	error = 0;
	mtx_lock_spin(&sc->lock);
	level = bus_read_4(sc->res, off + LEVEL);
	if (orig != NULL)
		*orig = level;
	if (mask != 0) {
		/* Mixed set and clear would need two non-atomic writes. */
		set = ((level & ~clear) ^ change) & mask;
		if (set != 0 && set != mask)
			error = EOPNOTSUPP;
		else {
			bus_write_4(sc->res, off + sc->stride * (set ? SET_OUT : CLEAR_OUT),
			    mask);
			fence();
		}
	}
	mtx_unlock_spin(&sc->lock);
	return (error);
}

static int
k3gpio_get(device_t dev, uint32_t pin, unsigned int *val)
{
	struct k3gpio_softc *sc = device_get_softc(dev);

	if (pin >= sc->npins)
		return (EINVAL);
	*val = (bus_read_4(sc->res,
	    sc->banks[pin / K3_GPIO_LINES_PER_BANK] + LEVEL) & PIN_BIT(pin)) != 0;
	return (0);
}

static int
k3gpio_set(device_t dev, uint32_t pin, unsigned int val)
{
	struct k3gpio_softc *sc = device_get_softc(dev);

	if (pin >= sc->npins)
		return (EINVAL);
	mtx_lock_spin(&sc->lock);
	bus_write_4(sc->res, sc->banks[pin / K3_GPIO_LINES_PER_BANK] +
	    sc->stride * (val ? SET_OUT : CLEAR_OUT), PIN_BIT(pin));
	fence();
	mtx_unlock_spin(&sc->lock);
	return (0);
}

static int
k3gpio_toggle(device_t dev, uint32_t pin)
{
	struct k3gpio_softc *sc = device_get_softc(dev);
	uint32_t off, bit;

	if (pin >= sc->npins)
		return (EINVAL);
	off = sc->banks[pin / K3_GPIO_LINES_PER_BANK];
	bit = PIN_BIT(pin);
	mtx_lock_spin(&sc->lock);
	bus_write_4(sc->res, off + sc->stride *
	    ((bus_read_4(sc->res, off + LEVEL) & bit) ? CLEAR_OUT : SET_OUT),
	    bit);
	fence();
	mtx_unlock_spin(&sc->lock);
	return (0);
}

static int
k3gpio_decode(struct k3gpio_softc *sc, struct intr_map_data *data,
    uint32_t *pin, uint32_t *mode)
{
	struct intr_map_data_gpio *g;
	struct intr_map_data_fdt *f;

	switch (data->type) {
	case INTR_MAP_DATA_GPIO:
		g = (struct intr_map_data_gpio *)data;
		*pin = g->gpio_pin_num;
		*mode = g->gpio_intr_mode;
		break;
	case INTR_MAP_DATA_FDT:
		f = (struct intr_map_data_fdt *)data;
		if (f->ncells != K3_GPIO_FDT_CELLS ||
		    f->cells[0] >= sc->npins / K3_GPIO_LINES_PER_BANK ||
		    f->cells[1] >= K3_GPIO_LINES_PER_BANK)
			return (EINVAL);
		*pin = K3_GPIO_LINES_PER_BANK * f->cells[0] + f->cells[1];
		switch (f->cells[2]) {
		case IRQ_TYPE_EDGE_RISING:
			*mode = GPIO_INTR_EDGE_RISING;
			break;
		case IRQ_TYPE_EDGE_FALLING:
			*mode = GPIO_INTR_EDGE_FALLING;
			break;
		case IRQ_TYPE_EDGE_BOTH:
			*mode = GPIO_INTR_EDGE_BOTH;
			break;
		default:
			return (EINVAL);
		}
		break;
	default:
		return (ENOTSUP);
	}
	if (*pin >= sc->npins || (*mode != GPIO_INTR_EDGE_RISING &&
	    *mode != GPIO_INTR_EDGE_FALLING && *mode != GPIO_INTR_EDGE_BOTH))
		return (EINVAL);
	return (0);
}

static int
k3gpio_map_intr(device_t dev, struct intr_map_data *data,
    struct intr_irqsrc **isrc)
{
	struct k3gpio_softc *sc = device_get_softc(dev);
	uint32_t pin, mode;
	int error;

	error = k3gpio_decode(sc, data, &pin, &mode);
	if (error == 0)
		*isrc = &sc->lines[pin].isrc;
	return (error);
}

static void
k3gpio_mask(device_t dev, struct intr_irqsrc *isrc, bool on)
{
	struct k3gpio_softc *sc = device_get_softc(dev);
	struct k3gpio_irq *line = (struct k3gpio_irq *)isrc;
	uint32_t bit, off, mask;

	off = sc->banks[line->pin / K3_GPIO_LINES_PER_BANK];
	bit = PIN_BIT(line->pin);
	mtx_lock_spin(&sc->lock);
	mask = bus_read_4(sc->res, off + sc->stride * AP_MASK);
	bus_write_4(sc->res, off + sc->stride * AP_MASK, on ? mask | bit : mask & ~bit);
	fence();
	mtx_unlock_spin(&sc->lock);
}

static void
k3gpio_enable(device_t dev, struct intr_irqsrc *isrc)
{

	k3gpio_mask(dev, isrc, true);
}

static void
k3gpio_disable(device_t dev, struct intr_irqsrc *isrc)
{

	k3gpio_mask(dev, isrc, false);
}

static int
k3gpio_setup(device_t dev, struct intr_irqsrc *isrc, struct resource *res,
    struct intr_map_data *data)
{
	struct k3gpio_softc *sc = device_get_softc(dev);
	struct k3gpio_irq *line = (struct k3gpio_irq *)isrc;
	uint32_t pin, mode, off, bit;
	int error;

	error = k3gpio_decode(sc, data, &pin, &mode);
	if (error != 0 || pin != line->pin)
		return (EINVAL);
	if (isrc->isrc_handlers != 0)
		return (mode == line->mode ? 0 : EBUSY);
	off = sc->banks[pin / K3_GPIO_LINES_PER_BANK];
	bit = PIN_BIT(pin);
	line->mode = mode;
	bus_write_4(sc->res, off + sc->stride * (mode == GPIO_INTR_EDGE_FALLING ?
	    CLEAR_RISE : SET_RISE), bit);
	bus_write_4(sc->res, off + sc->stride * (mode == GPIO_INTR_EDGE_RISING ?
	    CLEAR_FALL : SET_FALL), bit);
	bus_write_4(sc->res, off + sc->stride * EDGE_STATUS, bit);
	fence();
	return (0);
}

static int
k3gpio_teardown(device_t dev, struct intr_irqsrc *isrc, struct resource *res,
    struct intr_map_data *data)
{
	struct k3gpio_softc *sc = device_get_softc(dev);
	struct k3gpio_irq *line = (struct k3gpio_irq *)isrc;
	uint32_t off, bit;

	if (isrc->isrc_handlers == 0) {
		off = sc->banks[line->pin / K3_GPIO_LINES_PER_BANK];
		bit = PIN_BIT(line->pin);
		bus_write_4(sc->res, off + sc->stride * CLEAR_RISE, bit);
		bus_write_4(sc->res, off + sc->stride * CLEAR_FALL, bit);
		bus_write_4(sc->res, off + sc->stride * EDGE_STATUS, bit);
		fence();
		line->mode = 0;
	}
	return (0);
}

static void
k3gpio_post_filter(device_t dev, struct intr_irqsrc *isrc)
{

	/* The bank filter has acknowledged the edge. */
}

static int
k3gpio_intr(void *arg)
{
	struct k3gpio_softc *sc = arg;
	struct k3gpio_irq *line;
	uint32_t i, off, active, bit;

	for (i = 0; i < sc->npins / K3_GPIO_LINES_PER_BANK; i++) {
		off = sc->banks[i];
		active = bus_read_4(sc->res, off + sc->stride * EDGE_STATUS) &
		    bus_read_4(sc->res, off + sc->stride * AP_MASK);
		if (active == 0)
			continue;
		bus_write_4(sc->res, off + sc->stride * EDGE_STATUS, active);
		fence();
		while (active != 0) {
			bit = ffs(active) - 1;
			active &= active - 1;
			line = &sc->lines[i * K3_GPIO_LINES_PER_BANK + bit];
			if (intr_isrc_dispatch(&line->isrc, curthread->td_intr_frame))
				k3gpio_disable(line->isrc.isrc_dev, &line->isrc);
		}
	}
	return (FILTER_HANDLED);
}

static int
k3gpio_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_is_compatible(dev, "spacemit,k1-gpio"))
		device_set_desc(dev, "SpacemiT K1 GPIO controller");
	else if (ofw_bus_is_compatible(dev, "spacemit,k3-gpio"))
		device_set_desc(dev, "SpacemiT K3 GPIO controller");
	else
		return (ENXIO);
	return (BUS_PROBE_DEFAULT);
}

/* Each range names a bank, the first line, the first pad and the count. */
static phandle_t
k3gpio_ranges(device_t dev)
{
	pcell_t ranges[K3_GPIO_BANK_COUNT][K3_GPIO_RANGE_CELLS];
	phandle_t node;
	u_int i;

	node = ofw_bus_get_node(dev);
	if (OF_getencprop(node, "gpio-ranges", ranges[0], sizeof(ranges)) !=
	    sizeof(ranges) || ranges[0][K3_GPIO_RANGE_XREF] == 0)
		return (0);
	for (i = 0; i < K3_GPIO_BANK_COUNT; i++) {
		if (ranges[i][K3_GPIO_RANGE_XREF] !=
		    ranges[0][K3_GPIO_RANGE_XREF] ||
		    ranges[i][K3_GPIO_RANGE_GPIO_OFFSET] != i ||
		    ranges[i][K3_GPIO_RANGE_PIN_OFFSET] != 0 ||
		    ranges[i][K3_GPIO_RANGE_PIN_START] !=
		    K3_GPIO_LINES_PER_BANK * i ||
		    ranges[i][K3_GPIO_RANGE_PIN_COUNT] != K3_GPIO_LINES_PER_BANK)
			return (0);
	}
	node = OF_node_from_xref(ranges[0][K3_GPIO_RANGE_XREF]);
	if (node == ranges[0][K3_GPIO_RANGE_XREF] ||
	    (!ofw_bus_node_is_compatible(node, "spacemit,k3-pinctrl") &&
	    !ofw_bus_node_is_compatible(node, "spacemit,k1-pinctrl")))
		return (0);
	return (ranges[0][K3_GPIO_RANGE_XREF]);
}

static struct resource *
k3gpio_alloc_regs(device_t dev, phandle_t pinctrl, u_int stride)
{
	struct resource *res;
	rman_res_t start, count, size;

	/*
	 * Some K1 and K3 trees describe all four banks but end the resource at
	 * the start of bank 3.  Reserve through its AP interrupt mask.
	 * If the bus cannot supply the full range, use the original one.
	 */
	if (pinctrl != 0 && bus_get_resource(dev, SYS_RES_MEMORY, 0, &start,
	    &count) == 0 && start == K3_GPIO_RESOURCE_BASE &&
	    count == K3_GPIO_BANK3_OFFSET) {
		size = K3_GPIO_BANK3_OFFSET + stride * AP_MASK +
		    K3_GPIO_REG_BYTES;
		if (bus_set_resource(dev, SYS_RES_MEMORY, 0, start, size) == 0) {
			res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, 0,
			    RF_ACTIVE);
			if (res != NULL)
				return (res);
			if (bus_set_resource(dev, SYS_RES_MEMORY, 0, start,
			    count) != 0)
				return (NULL);
		}
	}
	return (bus_alloc_resource_any(dev, SYS_RES_MEMORY, 0, RF_ACTIVE));
}

static int
k3gpio_attach(device_t dev)
{
	struct k3gpio_softc *sc = device_get_softc(dev);
	phandle_t xref;
	int error, i;

	if (ofw_bus_is_compatible(dev, "spacemit,k1-gpio")) {
		sc->banks = k1_banks;
		sc->stride = K1_GPIO_INTERLEAVE;
	} else {
		sc->banks = k3_banks;
		sc->stride = 1;
	}
	xref = k3gpio_ranges(dev);
	if (xref != 0)
		sc->pinctrl = OF_device_from_xref(xref);
	sc->res = k3gpio_alloc_regs(dev, xref, sc->stride);
	if (sc->res == NULL)
		return (ENXIO);
	/* Only expose banks entirely covered by the assigned resource. */
	for (i = 0; i < K3_GPIO_BANK_COUNT; i++) {
		if (sc->banks[i] + sc->stride * AP_MASK + K3_GPIO_REG_BYTES >
		    rman_get_size(sc->res))
			break;
		sc->npins += K3_GPIO_LINES_PER_BANK;
	}
	if (sc->npins == 0) {
		error = ENXIO;
		goto fail;
	}
	error = clk_get_by_ofw_name(dev, 0, "bus", &sc->pclk);
	if (error != 0)
		goto fail;
	error = clk_get_by_ofw_name(dev, 0, "core", &sc->core);
	if (error != 0)
		goto fail;
	error = clk_enable(sc->pclk);
	if (error != 0)
		goto fail;
	sc->pclk_on = true;
	error = clk_enable(sc->core);
	if (error != 0)
		goto fail;
	sc->core_on = true;
	mtx_init(&sc->lock, "K3 GPIO", NULL, MTX_SPIN);
	sc->irq = bus_alloc_resource_any(dev, SYS_RES_IRQ, 0, RF_ACTIVE);
	error = ENXIO;
	if (sc->irq == NULL)
		goto destroy;
	for (i = 0; i < sc->npins / K3_GPIO_LINES_PER_BANK; i++)
		bus_write_4(sc->res, sc->banks[i] + sc->stride * AP_MASK, 0);
	fence();
	for (i = 0; i < sc->npins; i++) {
		sc->lines[i].pin = i;
		error = intr_isrc_register(&sc->lines[i].isrc, dev, 0, "%s,%d",
		    device_get_nameunit(dev), i);
		if (error != 0)
			goto deregister;
	}
	error = bus_setup_intr(dev, sc->irq, INTR_TYPE_MISC | INTR_MPSAFE,
	    k3gpio_intr, NULL, sc, &sc->cookie);
	if (error != 0)
		goto deregister;
	if (intr_pic_register(dev, OF_xref_from_node(ofw_bus_get_node(dev))) == NULL) {
		bus_teardown_intr(dev, sc->irq, sc->cookie);
		error = ENXIO;
		goto deregister;
	}
	sc->bus = gpiobus_add_bus(dev);
	if (sc->bus == NULL)
		device_printf(dev, "cannot add GPIO bus\n");
	bus_attach_children(dev);
	return (0);
deregister:
	while (i > 0)
		intr_isrc_deregister(&sc->lines[--i].isrc);
	bus_release_resource(dev, sc->irq);
destroy:
	mtx_destroy(&sc->lock);
fail:
	if (sc->core_on) {
		(void)clk_disable(sc->core);
		sc->core_on = false;
	}
	if (sc->pclk_on) {
		(void)clk_disable(sc->pclk);
		sc->pclk_on = false;
	}
	if (sc->core != NULL)
		clk_release(sc->core);
	if (sc->pclk != NULL)
		clk_release(sc->pclk);
	bus_release_resource(dev, sc->res);
	return (error);
}

static int
k3gpio_detach(device_t dev)
{
	struct k3gpio_softc *sc = device_get_softc(dev);
	int error;
	u_int i;

	if (sc->bus != NULL) {
		error = gpiobus_detach_bus(dev);
		if (error != 0)
			return (error);
	}
	if (sc->cookie != NULL)
		bus_teardown_intr(dev, sc->irq, sc->cookie);
	for (i = 0; i < sc->npins; i++)
		intr_isrc_deregister(&sc->lines[i].isrc);
	if (sc->irq != NULL)
		bus_release_resource(dev, sc->irq);
	if (sc->core_on) {
		(void)clk_disable(sc->core);
		sc->core_on = false;
	}
	if (sc->pclk_on) {
		(void)clk_disable(sc->pclk);
		sc->pclk_on = false;
	}
	if (sc->core != NULL)
		clk_release(sc->core);
	if (sc->pclk != NULL)
		clk_release(sc->pclk);
	if (sc->res != NULL)
		bus_release_resource(dev, sc->res);
	mtx_destroy(&sc->lock);
	return (0);
}

static device_method_t k3gpio_methods[] = {
	DEVMETHOD(device_probe,		k3gpio_probe),
	DEVMETHOD(device_attach,	k3gpio_attach),
	DEVMETHOD(device_detach,	k3gpio_detach),
	DEVMETHOD(ofw_bus_get_node,	k3gpio_node),
	DEVMETHOD(bus_setup_intr,	bus_generic_setup_intr),
	DEVMETHOD(bus_teardown_intr,	bus_generic_teardown_intr),
	DEVMETHOD(gpio_get_bus,		k3gpio_bus),
	DEVMETHOD(gpio_pin_max,		k3gpio_max),
	DEVMETHOD(gpio_pin_getname,	k3gpio_name),
	DEVMETHOD(gpio_pin_getcaps,	k3gpio_caps),
	DEVMETHOD(gpio_pin_getflags,	k3gpio_flags),
	DEVMETHOD(gpio_pin_setflags,	k3gpio_setflags),
	DEVMETHOD(gpio_pin_get,		k3gpio_get),
	DEVMETHOD(gpio_pin_set,		k3gpio_set),
	DEVMETHOD(gpio_pin_toggle,	k3gpio_toggle),
	DEVMETHOD(gpio_pin_access_32,	k3gpio_access_32),
	DEVMETHOD(gpio_pin_config_32,	k3gpio_config_32),
	DEVMETHOD(gpio_map_gpios,	k3gpio_map),
	DEVMETHOD(pic_map_intr,		k3gpio_map_intr),
	DEVMETHOD(pic_setup_intr,	k3gpio_setup),
	DEVMETHOD(pic_teardown_intr,	k3gpio_teardown),
	DEVMETHOD(pic_enable_intr,	k3gpio_enable),
	DEVMETHOD(pic_disable_intr,	k3gpio_disable),
	DEVMETHOD(pic_pre_ithread,	k3gpio_disable),
	DEVMETHOD(pic_post_ithread,	k3gpio_enable),
	DEVMETHOD(pic_post_filter,	k3gpio_post_filter),
	DEVMETHOD_END
};

static driver_t k3gpio_driver = {
	"gpio", k3gpio_methods, sizeof(struct k3gpio_softc)
};
EARLY_DRIVER_MODULE(k3gpio, simplebus, k3gpio_driver, 0, 0,
    BUS_PASS_SUPPORTDEV + BUS_PASS_ORDER_EARLY);
