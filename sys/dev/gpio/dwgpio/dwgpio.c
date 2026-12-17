/*-
 * Copyright (c) 2015, 2019 Ruslan Bukin <br@bsdpad.com>
 * All rights reserved.
 *
 * This software was developed by SRI International and the University of
 * Cambridge Computer Laboratory under DARPA/AFRL contract (FA8750-10-C-0237)
 * ("CTSRD"), as part of the DARPA CRASH research programme.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

/*
 * Synopsys® DesignWare® APB General Purpose Programming I/O
 * (DW_apb_gpio) peripheral.
 *
 * Chapter 22, Cyclone V Device Handbook (CV-5V2 2014.07.22)
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/malloc.h>
#include <sys/rman.h>
#include <sys/timeet.h>
#include <sys/timetc.h>
#include <sys/watchdog.h>
#include <sys/mutex.h>
#include <sys/gpio.h>
#include <sys/reboot.h>

#include <dev/gpio/gpiobusvar.h>
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include <machine/bus.h>
#include <machine/cpu.h>
#include <machine/intr.h>

#ifdef INTRNG
#include <sys/proc.h>
#include <dt-bindings/interrupt-controller/irq.h>
#include "pic_if.h"
#endif

#include "gpio_if.h"
#include "dwgpio_if.h"

#define READ4(_sc, _reg)	DWGPIO_READ((_sc)->parent, _reg)
#define WRITE4(_sc, _reg, _val)	DWGPIO_WRITE((_sc)->parent, _reg, _val)

#define	GPIO_SWPORT_DR(n)	(0x00 + 0xc * (n)) /* Port n Data Register */
#define	GPIO_SWPORT_DDR(n)	(0x04 + 0xc * (n)) /* Port n Data Direction */
#define	GPIO_INTEN		0x30	/* Interrupt Enable Register */
#define	GPIO_INTMASK		0x34	/* Interrupt Mask Register */
#define	GPIO_INTTYPE_LEVEL	0x38	/* Interrupt Level Register */
#define	GPIO_INT_POLARITY	0x3C	/* Interrupt Polarity Register */
#define	GPIO_INTSTATUS		0x40	/* Interrupt Status Register */
#define	GPIO_RAW_INTSTATUS	0x44	/* Raw Interrupt Status Register */
#define	GPIO_DEBOUNCE		0x48	/* Debounce Enable Register */
#define	GPIO_PORTA_EOI		0x4C	/* Clear Interrupt Register */
#define	GPIO_EXT_PORT(n)	(0x50 + 0x4 * (n)) /* External Port n */
#define	GPIO_LS_SYNC		0x60	/* Synchronization Level Register */
#define	GPIO_ID_CODE		0x64	/* ID Code Register */
#define	GPIO_VER_ID_CODE	0x6C	/* GPIO Version Register */
#define	GPIO_CONFIG_REG2	0x70	/* Configuration Register 2 */
#define	 ENCODED_ID_PWIDTH_M	0x1f	/* Width of GPIO Port N Mask */
#define	 ENCODED_ID_PWIDTH_S(n)	(5 * n)	/* Width of GPIO Port N Shift */
#define	GPIO_CONFIG_REG1	0x74	/* Configuration Register 1 */

#define	NR_GPIO_MAX	32	/* Maximum pins per port */

#define	GPIO_LOCK(_sc)		mtx_lock(&(_sc)->sc_mtx)
#define	GPIO_UNLOCK(_sc)	mtx_unlock(&(_sc)->sc_mtx)

#define	DEFAULT_CAPS	(GPIO_PIN_INPUT | GPIO_PIN_OUTPUT)

/*
 * GPIO interface
 */
static device_t dwgpio_get_bus(device_t);
static int dwgpio_pin_max(device_t, int *);
static int dwgpio_pin_getcaps(device_t, uint32_t, uint32_t *);
static int dwgpio_pin_getname(device_t, uint32_t, char *);
static int dwgpio_pin_getflags(device_t, uint32_t, uint32_t *);
static int dwgpio_pin_setflags(device_t, uint32_t, uint32_t);
static int dwgpio_pin_set(device_t, uint32_t, unsigned int);
static int dwgpio_pin_get(device_t, uint32_t, unsigned int *);
static int dwgpio_pin_toggle(device_t, uint32_t pin);

#ifdef INTRNG
struct dwgpio_irq {
	struct intr_irqsrc	isrc;
	uint32_t		bit;
	uint32_t		mode;
};
#endif

struct dwgpio_softc {
#ifdef INTRNG
	struct dwgpio_irq	irq[NR_GPIO_MAX];
	struct resource		*irq_res;
	struct mtx		irq_lock;
	void			*ih;
#endif
	device_t		dev;
	device_t		busdev;
	device_t		parent;
	struct mtx		sc_mtx;
	int			gpio_npins;
	struct gpio_pin		gpio_pins[NR_GPIO_MAX];
	phandle_t		node;
	int			port;
};

#ifdef INTRNG
static void
dwgpio_mask(struct dwgpio_softc *sc, uint32_t bit, bool mask)
{
	uint32_t reg;

	mtx_lock_spin(&sc->irq_lock);
	reg = READ4(sc, GPIO_INTMASK);
	WRITE4(sc, GPIO_INTMASK, mask ? reg | bit : reg & ~bit);
	mtx_unlock_spin(&sc->irq_lock);
}

static void
dwgpio_disable_intr(device_t dev, struct intr_irqsrc *isrc)
{
	struct dwgpio_irq *src = (struct dwgpio_irq *)isrc;

	dwgpio_mask(device_get_softc(dev), src->bit, true);
}

static void
dwgpio_enable_intr(device_t dev, struct intr_irqsrc *isrc)
{
	struct dwgpio_irq *src = (struct dwgpio_irq *)isrc;

	dwgpio_mask(device_get_softc(dev), src->bit, false);
}

static int
dwgpio_get_intr(struct dwgpio_softc *sc, struct intr_map_data *data,
    struct dwgpio_irq **src, uint32_t *mode)
{
	struct intr_map_data_gpio *gpio;
	struct intr_map_data_fdt *fdt;
	u_int pin;

	switch (data->type) {
	case INTR_MAP_DATA_GPIO:
		gpio = (struct intr_map_data_gpio *)data;
		pin = gpio->gpio_pin_num;
		*mode = gpio->gpio_intr_mode;
		break;
	case INTR_MAP_DATA_FDT:
		fdt = (struct intr_map_data_fdt *)data;
		if (fdt->ncells != 2)
			return (EINVAL);
		pin = fdt->cells[0];
		switch (fdt->cells[1]) {
		case IRQ_TYPE_EDGE_RISING:
			*mode = GPIO_INTR_EDGE_RISING;
			break;
		case IRQ_TYPE_EDGE_FALLING:
			*mode = GPIO_INTR_EDGE_FALLING;
			break;
		case IRQ_TYPE_EDGE_BOTH:
			*mode = GPIO_INTR_EDGE_BOTH;
			break;
		case IRQ_TYPE_LEVEL_HIGH:
			*mode = GPIO_INTR_LEVEL_HIGH;
			break;
		case IRQ_TYPE_LEVEL_LOW:
			*mode = GPIO_INTR_LEVEL_LOW;
			break;
		default:
			return (EINVAL);
		}
		break;
	default:
		return (ENOTSUP);
	}
	if (pin >= sc->gpio_npins)
		return (EINVAL);
	*src = &sc->irq[pin];
	return (0);
}

static int
dwgpio_map_intr(device_t dev, struct intr_map_data *data,
    struct intr_irqsrc **isrc)
{
	struct dwgpio_irq *src;
	uint32_t mode;
	int error;

	error = dwgpio_get_intr(device_get_softc(dev), data, &src, &mode);
	if (error == 0)
		*isrc = &src->isrc;
	return (error);
}

static int
dwgpio_setup_intr(device_t dev, struct intr_irqsrc *isrc, struct resource *res,
    struct intr_map_data *data)
{
	struct dwgpio_softc *sc = device_get_softc(dev);
	struct dwgpio_irq *src;
	uint32_t mode, bit, type, pol;
	int error;

	error = dwgpio_get_intr(sc, data, &src, &mode);
	if (error != 0)
		return (error);
	if (isrc != &src->isrc)
		return (EINVAL);
	if (isrc->isrc_handlers != 0)
		return (src->mode == mode ? 0 : EBUSY);
	bit = src->bit;
	mtx_lock_spin(&sc->irq_lock);
	type = READ4(sc, GPIO_INTTYPE_LEVEL) & ~bit;
	pol = READ4(sc, GPIO_INT_POLARITY) & ~bit;
	switch (mode) {
	case GPIO_INTR_EDGE_BOTH:
		type |= bit;
		pol |= ~READ4(sc, GPIO_EXT_PORT(0)) & bit;
		break;
	case GPIO_INTR_EDGE_RISING:
		type |= bit;
		pol |= bit;
		break;
	case GPIO_INTR_EDGE_FALLING:
		type |= bit;
		break;
	case GPIO_INTR_LEVEL_HIGH:
		pol |= bit;
		break;
	case GPIO_INTR_LEVEL_LOW:
		break;
	default:
		mtx_unlock_spin(&sc->irq_lock);
		return (EINVAL);
	}
	src->mode = mode;
	WRITE4(sc, GPIO_INTTYPE_LEVEL, type);
	WRITE4(sc, GPIO_INT_POLARITY, pol);
	WRITE4(sc, GPIO_PORTA_EOI, bit);
	WRITE4(sc, GPIO_INTEN, READ4(sc, GPIO_INTEN) | bit);
	mtx_unlock_spin(&sc->irq_lock);
	return (0);
}

static int
dwgpio_teardown_intr(device_t dev, struct intr_irqsrc *isrc,
    struct resource *res, struct intr_map_data *data)
{
	struct dwgpio_softc *sc = device_get_softc(dev);
	struct dwgpio_irq *src = (struct dwgpio_irq *)isrc;

	if (isrc->isrc_handlers == 0) {
		mtx_lock_spin(&sc->irq_lock);
		WRITE4(sc, GPIO_INTEN, READ4(sc, GPIO_INTEN) & ~src->bit);
		WRITE4(sc, GPIO_PORTA_EOI, src->bit);
		src->mode = 0;
		mtx_unlock_spin(&sc->irq_lock);
	}
	return (0);
}

static void
dwgpio_post_filter(device_t dev, struct intr_irqsrc *isrc)
{
	/* Edge sources were acknowledged in the parent filter. */
}

static int
dwgpio_intr(void *arg)
{
	struct dwgpio_softc *sc = arg;
	struct dwgpio_irq *src;
	uint32_t pending, pol;
	u_int pin;

	pending = READ4(sc, GPIO_INTSTATUS);
	while (pending != 0) {
		pin = ffs(pending) - 1;
		pending &= ~(1U << pin);
		if (pin >= sc->gpio_npins)
			continue;
		src = &sc->irq[pin];
		mtx_lock_spin(&sc->irq_lock);
		if (src->mode & GPIO_INTR_EDGE_MASK)
			WRITE4(sc, GPIO_PORTA_EOI, src->bit);
		if (src->mode == GPIO_INTR_EDGE_BOTH) {
			/* Arm the edge opposite to the current pin level. */
			pol = READ4(sc, GPIO_INT_POLARITY) & ~src->bit;
			pol |= ~READ4(sc, GPIO_EXT_PORT(0)) & src->bit;
			WRITE4(sc, GPIO_INT_POLARITY, pol);
		}
		mtx_unlock_spin(&sc->irq_lock);
		if (intr_isrc_dispatch(&src->isrc, curthread->td_intr_frame))
			dwgpio_mask(sc, src->bit, true);
	}
	return (FILTER_HANDLED);
}

static int
dwgpio_pic_attach(struct dwgpio_softc *sc)
{
	device_t dev = sc->dev;
	int error, i, rid = 0;

	sc->irq_res = bus_alloc_resource_any(dev, SYS_RES_IRQ, &rid, RF_ACTIVE);
	if (sc->irq_res == NULL)
		return (ENXIO);
	mtx_init(&sc->irq_lock, "dwgpio irq", NULL, MTX_SPIN);
	WRITE4(sc, GPIO_INTMASK, UINT32_MAX);
	WRITE4(sc, GPIO_INTEN, 0);
	WRITE4(sc, GPIO_PORTA_EOI, UINT32_MAX);
	for (i = 0; i < sc->gpio_npins; i++) {
		sc->irq[i].bit = 1U << i;
		error = intr_isrc_register(&sc->irq[i].isrc, dev, 0, "%s,%d",
		    device_get_nameunit(dev), i);
		if (error != 0)
			goto fail;
	}
	error = bus_setup_intr(dev, sc->irq_res, INTR_TYPE_MISC | INTR_MPSAFE,
	    dwgpio_intr, NULL, sc, &sc->ih);
	if (error != 0)
		goto fail;
	if (intr_pic_register(dev, OF_xref_from_node(sc->node)) == NULL) {
		bus_teardown_intr(dev, sc->irq_res, sc->ih);
		error = ENXIO;
		goto fail;
	}
	for (i = 0; i < sc->gpio_npins; i++)
		sc->gpio_pins[i].gp_caps |= GPIO_INTR_EDGE_MASK |
		    GPIO_INTR_LEVEL_HIGH | GPIO_INTR_LEVEL_LOW;
	return (0);
fail:
	while (i > 0)
		intr_isrc_deregister(&sc->irq[--i].isrc);
	mtx_destroy(&sc->irq_lock);
	bus_release_resource(dev, SYS_RES_IRQ, rid, sc->irq_res);
	return (error);
}
#endif

static int
dwgpio_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);

	if (!ofw_bus_is_compatible(dev, "snps,dw-apb-gpio-port"))
		return (ENXIO);

	device_set_desc(dev, "DesignWare General-Purpose I/O Interface");
	return (BUS_PROBE_DEFAULT);
}

static int
dwgpio_attach(device_t dev)
{
	struct dwgpio_softc *sc;
	int version;
	int nr_pins;
	int cfg2;
	int i;

	sc = device_get_softc(dev);
	sc->parent = device_get_parent(dev);
	sc->node = ofw_bus_get_node(dev);
	sc->dev = dev;
	if (OF_getencprop(sc->node, "reg", &sc->port, sizeof(sc->port)) !=
	    sizeof(sc->port))
		return (ENXIO);

	if (sc->port < 0 || sc->port > 3)
		return (EINVAL);

	mtx_init(&sc->sc_mtx, device_get_nameunit(dev), NULL, MTX_DEF);
	version = READ4(sc, GPIO_VER_ID_CODE);
	if (boothowto & RB_VERBOSE)
		device_printf(sc->dev, "Version = 0x%08x\n", version);

	/* Grab number of pins from hardware. */
	cfg2 = READ4(sc, GPIO_CONFIG_REG2);
	nr_pins = (cfg2 >> ENCODED_ID_PWIDTH_S(sc->port)) & \
			ENCODED_ID_PWIDTH_M;
	sc->gpio_npins = nr_pins + 1;

	for (i = 0; i < sc->gpio_npins; i++) {
		sc->gpio_pins[i].gp_pin = i;
		sc->gpio_pins[i].gp_caps = DEFAULT_CAPS;
		sc->gpio_pins[i].gp_flags =
		    (READ4(sc, GPIO_SWPORT_DDR(sc->port)) & (1U << i)) ?
		    GPIO_PIN_OUTPUT: GPIO_PIN_INPUT;
		snprintf(sc->gpio_pins[i].gp_name, GPIOMAXNAME,
		    "dwgpio%d.%d", device_get_unit(dev), i);
	}
	sc->busdev = gpiobus_add_bus(dev);
	if (sc->busdev == NULL) {
		mtx_destroy(&sc->sc_mtx);
		return (ENXIO);
	}

#ifdef INTRNG
	/* A registered PIC cannot be removed on attach failure. */
	if (sc->port == 0 && OF_hasprop(sc->node, "interrupt-controller") &&
	    (OF_hasprop(sc->node, "interrupts") ||
	    OF_hasprop(sc->node, "interrupts-extended")) &&
	    dwgpio_pic_attach(sc) != 0)
		device_printf(dev, "could not attach interrupt controller\n");
#endif

	bus_attach_children(dev);
	return (0);
}

static device_t
dwgpio_get_bus(device_t dev)
{
	struct dwgpio_softc *sc;

	sc = device_get_softc(dev);

	return (sc->busdev);
}

static int
dwgpio_pin_max(device_t dev, int *maxpin)
{
	struct dwgpio_softc *sc;

	sc = device_get_softc(dev);

	*maxpin = sc->gpio_npins - 1;

	return (0);
}

static int
dwgpio_pin_getname(device_t dev, uint32_t pin, char *name)
{
	struct dwgpio_softc *sc;
	int i;

	sc = device_get_softc(dev);
	for (i = 0; i < sc->gpio_npins; i++) {
		if (sc->gpio_pins[i].gp_pin == pin)
			break;
	}

	if (i >= sc->gpio_npins)
		return (EINVAL);

	GPIO_LOCK(sc);
	memcpy(name, sc->gpio_pins[i].gp_name, GPIOMAXNAME);
	GPIO_UNLOCK(sc);

	return (0);
}

static int
dwgpio_pin_getcaps(device_t dev, uint32_t pin, uint32_t *caps)
{
	struct dwgpio_softc *sc;
	int i;

	sc = device_get_softc(dev);
	for (i = 0; i < sc->gpio_npins; i++) {
		if (sc->gpio_pins[i].gp_pin == pin)
			break;
	}

	if (i >= sc->gpio_npins)
		return (EINVAL);

	GPIO_LOCK(sc);
	*caps = sc->gpio_pins[i].gp_caps;
	GPIO_UNLOCK(sc);

	return (0);
}

static int
dwgpio_pin_getflags(device_t dev, uint32_t pin, uint32_t *flags)
{
	struct dwgpio_softc *sc;
	int i;

	sc = device_get_softc(dev);
	for (i = 0; i < sc->gpio_npins; i++) {
		if (sc->gpio_pins[i].gp_pin == pin)
			break;
	}

	if (i >= sc->gpio_npins)
		return (EINVAL);

	GPIO_LOCK(sc);
	*flags = sc->gpio_pins[i].gp_flags;
	GPIO_UNLOCK(sc);

	return (0);
}

static int
dwgpio_pin_get(device_t dev, uint32_t pin, unsigned int *val)
{
	struct dwgpio_softc *sc;
	int i;

	sc = device_get_softc(dev);
	for (i = 0; i < sc->gpio_npins; i++) {
		if (sc->gpio_pins[i].gp_pin == pin)
			break;
	}

	if (i >= sc->gpio_npins)
		return (EINVAL);

	GPIO_LOCK(sc);
	*val = (READ4(sc, GPIO_EXT_PORT(sc->port)) & (1U << i)) ? 1 : 0;
	GPIO_UNLOCK(sc);

	return (0);
}

static int
dwgpio_pin_toggle(device_t dev, uint32_t pin)
{
	struct dwgpio_softc *sc;
	int reg;
	int i;

	sc = device_get_softc(dev);
	for (i = 0; i < sc->gpio_npins; i++) {
		if (sc->gpio_pins[i].gp_pin == pin)
			break;
	}

	if (i >= sc->gpio_npins)
		return (EINVAL);

	GPIO_LOCK(sc);
	reg = READ4(sc, GPIO_SWPORT_DR(sc->port));
	if (reg & (1U << i))
		reg &= ~(1U << i);
	else
		reg |= (1U << i);
	WRITE4(sc, GPIO_SWPORT_DR(sc->port), reg);
	GPIO_UNLOCK(sc);

	return (0);
}


static void
dwgpio_pin_configure(struct dwgpio_softc *sc,
    struct gpio_pin *pin, unsigned int flags)
{
	int reg;

	GPIO_LOCK(sc);

	/*
	 * Manage input/output
	 */

	reg = READ4(sc, GPIO_SWPORT_DDR(sc->port));
	if (flags & (GPIO_PIN_INPUT|GPIO_PIN_OUTPUT)) {
		pin->gp_flags &= ~(GPIO_PIN_INPUT|GPIO_PIN_OUTPUT);
		if (flags & GPIO_PIN_OUTPUT) {
			pin->gp_flags |= GPIO_PIN_OUTPUT;
			reg |= (1U << pin->gp_pin);
		} else {
			pin->gp_flags |= GPIO_PIN_INPUT;
			reg &= ~(1U << pin->gp_pin);
		}
	}

	WRITE4(sc, GPIO_SWPORT_DDR(sc->port), reg);
	GPIO_UNLOCK(sc);
}


static int
dwgpio_pin_setflags(device_t dev, uint32_t pin, uint32_t flags)
{
	struct dwgpio_softc *sc;
	int i;

	sc = device_get_softc(dev);
	for (i = 0; i < sc->gpio_npins; i++) {
		if (sc->gpio_pins[i].gp_pin == pin)
			break;
	}

	if (i >= sc->gpio_npins)
		return (EINVAL);

	dwgpio_pin_configure(sc, &sc->gpio_pins[i], flags);

	return (0);
}

static int
dwgpio_pin_set(device_t dev, uint32_t pin, unsigned int value)
{
	struct dwgpio_softc *sc;
	int reg;
	int i;

	sc = device_get_softc(dev);

	for (i = 0; i < sc->gpio_npins; i++) {
		if (sc->gpio_pins[i].gp_pin == pin)
			break;
	}

	if (i >= sc->gpio_npins)
		return (EINVAL);

	GPIO_LOCK(sc);
	reg = READ4(sc, GPIO_SWPORT_DR(sc->port));
	if (value)
		reg |= (1U << i);
	else
		reg &= ~(1U << i);
	WRITE4(sc, GPIO_SWPORT_DR(sc->port), reg);
	GPIO_UNLOCK(sc);

	return (0);
}

static device_method_t dwgpio_methods[] = {
#ifdef INTRNG
	DEVMETHOD(pic_map_intr,		dwgpio_map_intr),
	DEVMETHOD(pic_setup_intr,	dwgpio_setup_intr),
	DEVMETHOD(pic_teardown_intr,	dwgpio_teardown_intr),
	DEVMETHOD(pic_enable_intr,	dwgpio_enable_intr),
	DEVMETHOD(pic_disable_intr,	dwgpio_disable_intr),
	DEVMETHOD(pic_pre_ithread,	dwgpio_disable_intr),
	DEVMETHOD(pic_post_ithread,	dwgpio_enable_intr),
	DEVMETHOD(pic_post_filter,	dwgpio_post_filter),
#endif
	DEVMETHOD(device_probe,		dwgpio_probe),
	DEVMETHOD(device_attach,	dwgpio_attach),
	DEVMETHOD(bus_setup_intr,	bus_generic_setup_intr),
	DEVMETHOD(bus_teardown_intr,	bus_generic_teardown_intr),

	/* GPIO protocol */
	DEVMETHOD(gpio_get_bus,		dwgpio_get_bus),
	DEVMETHOD(gpio_pin_max,		dwgpio_pin_max),
	DEVMETHOD(gpio_pin_getname,	dwgpio_pin_getname),
	DEVMETHOD(gpio_pin_getcaps,	dwgpio_pin_getcaps),
	DEVMETHOD(gpio_pin_getflags,	dwgpio_pin_getflags),
	DEVMETHOD(gpio_pin_get,		dwgpio_pin_get),
	DEVMETHOD(gpio_pin_toggle,	dwgpio_pin_toggle),
	DEVMETHOD(gpio_pin_setflags,	dwgpio_pin_setflags),
	DEVMETHOD(gpio_pin_set,		dwgpio_pin_set),
	DEVMETHOD_END
};

static driver_t dwgpio_driver = {
	"gpio",
	dwgpio_methods,
	sizeof(struct dwgpio_softc),
};

/* Make reset GPIOs available before consumers attach on simplebus. */
EARLY_DRIVER_MODULE(dwgpio, dwgpiobus, dwgpio_driver, 0, 0,
    BUS_PASS_SUPPORTDEV + BUS_PASS_ORDER_EARLY);
