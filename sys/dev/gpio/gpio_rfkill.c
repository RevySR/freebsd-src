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
#include <sys/sx.h>
#include <sys/sysctl.h>
#include <machine/bus.h>

#include <dev/clk/clk.h>
#include <dev/gpio/gpiobusvar.h>
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

struct gpio_rfkill_softc {
	struct sx	lock;
	gpio_pin_t	pins[2];
	clk_t		clk;
	bool		clock_on;
	bool		blocked;
	char		radio[24];
};

/* The binding uses logical one for an unblocked radio, on both lines. */
static int
gpio_rfkill_set(struct gpio_rfkill_softc *sc, bool blocked)
{
	bool was_on = sc->clock_on;
	int i, error;

	if (!blocked && sc->clk != NULL && !was_on) {
		error = clk_enable(sc->clk);
		if (error != 0)
			return (error);
		sc->clock_on = true;
	}
	for (i = 0; i < nitems(sc->pins); i++) {
		if (sc->pins[i] == NULL)
			continue;
		error = gpio_pin_set_active(sc->pins[i], !blocked);
		if (error != 0)
			goto rollback;
	}
	if (blocked && sc->clock_on) {
		error = clk_disable(sc->clk);
		if (error != 0)
			goto rollback;
		sc->clock_on = false;
	}
	sc->blocked = blocked;
	return (0);

rollback:
	while (--i >= 0) {
		if (sc->pins[i] != NULL)
			gpio_pin_set_active(sc->pins[i], !sc->blocked);
	}
	if (!was_on && sc->clock_on && clk_disable(sc->clk) == 0)
		sc->clock_on = false;
	return (error);
}

static int
gpio_rfkill_sysctl(SYSCTL_HANDLER_ARGS)
{
	struct gpio_rfkill_softc *sc = arg1;
	int blocked, error;

	sx_slock(&sc->lock);
	blocked = sc->blocked;
	sx_sunlock(&sc->lock);
	error = sysctl_handle_int(oidp, &blocked, 0, req);
	if (error != 0 || req->newptr == NULL)
		return (error);
	if (blocked != 0 && blocked != 1)
		return (EINVAL);
	sx_xlock(&sc->lock);
	if (blocked != sc->blocked)
		error = gpio_rfkill_set(sc, blocked);
	sx_xunlock(&sc->lock);
	return (error);
}

static int
gpio_rfkill_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "rfkill-gpio"))
		return (ENXIO);
	device_set_desc(dev, "GPIO radio switch");
	return (BUS_PROBE_DEFAULT);
}

static int
gpio_rfkill_detach(device_t dev)
{
	struct gpio_rfkill_softc *sc = device_get_softc(dev);
	int i;

	for (i = 0; i < nitems(sc->pins); i++)
		if (sc->pins[i] != NULL)
			gpio_pin_release(sc->pins[i]);
	if (sc->clk != NULL)
		clk_release(sc->clk);
	sx_destroy(&sc->lock);
	return (0);
}

static int
gpio_rfkill_attach(device_t dev)
{
	static char *const names[] = { "shutdown-gpios", "reset-gpios" };
	struct gpio_rfkill_softc *sc = device_get_softc(dev);
	phandle_t node = ofw_bus_get_node(dev);
	struct sysctl_oid_list *tree;
	struct sysctl_ctx_list *ctx;
	int i, error, n;

	sx_init(&sc->lock, "GPIO radio");
	n = OF_getprop(node, "radio-type", sc->radio, sizeof(sc->radio));
	if (n <= 1 || n > sizeof(sc->radio) || sc->radio[n - 1] != '\0')
		strlcpy(sc->radio, "unknown", sizeof(sc->radio));
	if (OF_hasprop(node, "clocks")) {
		error = clk_get_by_ofw_index(dev, node, 0, &sc->clk);
		if (error != 0)
			goto fail;
	}
	for (i = 0; i < nitems(names); i++) {
		if (!OF_hasprop(node, names[i]))
			continue;
		error = gpio_pin_get_by_ofw_property(dev, node, names[i],
		    &sc->pins[i]);
		if (error != 0)
			goto fail;
	}
	if (sc->pins[0] == NULL && sc->pins[1] == NULL) {
		error = ENXIO;
		goto fail;
	}
	/* Prime the output latches before changing direction. */
	error = gpio_rfkill_set(sc, OF_hasprop(node, "default-blocked"));
	if (error != 0)
		goto fail;
	for (i = 0; i < nitems(sc->pins); i++) {
		if (sc->pins[i] == NULL)
			continue;
		error = gpio_pin_setflags(sc->pins[i], GPIO_PIN_OUTPUT);
		if (error != 0)
			goto fail;
	}
	ctx = device_get_sysctl_ctx(dev);
	tree = SYSCTL_CHILDREN(device_get_sysctl_tree(dev));
	SYSCTL_ADD_STRING(ctx, tree, OID_AUTO, "radio", CTLFLAG_RD,
	    sc->radio, 0, "Radio type");
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "blocked", CTLTYPE_INT |
	    CTLFLAG_RW | CTLFLAG_MPSAFE, sc, 0, gpio_rfkill_sysctl, "I",
	    "Block this radio");
	return (0);
fail:
	gpio_rfkill_detach(dev);
	return (error);
}

static int
gpio_rfkill_resume(device_t dev)
{
	struct gpio_rfkill_softc *sc = device_get_softc(dev);
	int error;

	sx_xlock(&sc->lock);
	error = gpio_rfkill_set(sc, sc->blocked);
	sx_xunlock(&sc->lock);
	return (error);
}

static device_method_t gpio_rfkill_methods[] = {
	DEVMETHOD(device_probe,		gpio_rfkill_probe),
	DEVMETHOD(device_attach,	gpio_rfkill_attach),
	DEVMETHOD(device_detach,	gpio_rfkill_detach),
	DEVMETHOD(device_resume,	gpio_rfkill_resume),
	DEVMETHOD_END
};

static driver_t gpio_rfkill_driver = {
	"gpio_rfkill", gpio_rfkill_methods, sizeof(struct gpio_rfkill_softc)
};
EARLY_DRIVER_MODULE(gpio_rfkill, ofwbus, gpio_rfkill_driver, 0, 0,
    BUS_PASS_SUPPORTDEV + BUS_PASS_ORDER_LAST);
EARLY_DRIVER_MODULE(gpio_rfkill, simplebus, gpio_rfkill_driver, 0, 0,
    BUS_PASS_SUPPORTDEV + BUS_PASS_ORDER_LAST);
