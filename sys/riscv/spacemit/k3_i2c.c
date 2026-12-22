/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/* SpacemiT two-wire master, byte transfers with repeated START. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>
#include <sys/sx.h>
#include <sys/sysctl.h>
#include <sys/time.h>

#include <machine/bus.h>
#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/fdt/fdt_pinctrl.h>
#include <dev/iicbus/iicbus.h>
#include <dev/iicbus/iiconf.h>

#include "iicbus_if.h"

#define	ICR		0x00
#define	 CR_START	(1U << 0)
#define	 CR_STOP	(1U << 1)
#define	 CR_NAK		(1U << 2)
#define	 CR_TRANSFER	(1U << 3)
#define	 CR_FAST	(1U << 8)
#define	 CR_RESET	(1U << 10)
#define	 CR_SCL		(1U << 13)
#define	 CR_ENABLE	(1U << 14)
#define	 CR_ARB_IE	(1U << 18)
#define	 CR_TX_IE	(1U << 19)
#define	 CR_RX_IE	(1U << 20)
#define	 CR_NO_GCALL	(1U << 21)
#define	 CR_ERROR_IE	(1U << 22)
#define	 CR_STOP_IE	(1U << 25)
#define	 CR_STOP_DET	(1U << 26)
#define	 CR_OVERRUN_IE	(1U << 31)
#define	ISR		0x04
#define	 SR_NAK		(1U << 14)
#define	 SR_UNIT_BUSY	(1U << 15)
#define	 SR_BUS_BUSY	(1U << 16)
#define	 SR_EARLY_BUSY	(1U << 17)
#define	 SR_ARB_LOST	(1U << 18)
#define	 SR_TX_EMPTY	(1U << 19)
#define	 SR_RX_FULL	(1U << 20)
#define	 SR_BUS_ERROR	(1U << 22)
#define	 SR_STOP	(1U << 26)
#define	 SR_OVERRUN	(1U << 31)
#define	 SR_ERRORS	(SR_ARB_LOST | SR_BUS_ERROR | SR_OVERRUN)
#define	 SR_EVENTS	(SR_ERRORS | SR_TX_EMPTY | SR_RX_FULL | SR_STOP)
#define	 SR_BUSY	(SR_UNIT_BUSY | SR_BUS_BUSY | SR_EARLY_BUSY)
#define	IDBR		0x0c
#define	ILCR		0x10
#define	IWCR		0x14
#define	 WCR_COUNTS	(10 | (1 << 5) | (5 << 10))
#define	IRCR		0x18
#define	 RCR_BYPASS	(1U << 7)

#define	K3IIC_TIMEOUT_MS	100
#define	K3IIC_POLL_US		2
#define	K3IIC_POLLS		(K3IIC_TIMEOUT_MS * 1000 / K3IIC_POLL_US)
#define	K3IIC_REG_BYTES	sizeof(uint32_t)
#define	K3IIC_RESET_DELAY_US	5
#define	K3IIC_MAX_FREQ_HZ	400000
#define	K3IIC_FAST_FREQ_HZ	100000
#define	K3IIC_STANDARD_OVERHEAD	8
#define	K3IIC_FAST_OVERHEAD	10
#define	K3IIC_FAST_SHIFT	9
#define	K3IIC_DIVISOR	2
#define	K3IIC_DIV_MAX	511
#define	K3IIC_SLAVE_ADDRESS_MASK	0xfe

struct k3iic_softc {
	struct resource *res, *irq;
	void *cookie;
	device_t bus;
	struct sx lock;
	clk_t func, pclk;
	hwreset_t reset;
	uint32_t ctrl, timing, rate;
	uint64_t input;
	bool pclk_on, func_on, reset_deasserted;

	/* The sx serializes transfers. The mutex protects the active message. */
	struct mtx mtx;
	struct iic_msg *msg;
	uint32_t pending;
	uint16_t pos;
	bool more, poll;
	int error;
};

static void
k3iic_init(struct k3iic_softc *sc)
{
	struct resource *r = sc->res;

	bus_write_4(r, ICR, CR_RESET);
	DELAY(K3IIC_RESET_DELAY_US);
	bus_write_4(r, ICR, 0);
	bus_write_4(r, IWCR, WCR_COUNTS);
	bus_write_4(r, ILCR, sc->timing);
	/* The SDA glitch filter delays repeated START. */
	bus_write_4(r, IRCR, bus_read_4(r, IRCR) | RCR_BYPASS);
	bus_write_4(r, ISR, SR_EVENTS);
	bus_write_4(r, ICR, sc->ctrl);
}

static int
k3iic_reset(device_t dev, u_char speed, u_char addr, u_char *oldaddr)
{
	struct k3iic_softc *sc = device_get_softc(dev);
	uint32_t freq, cycles, lv, overhead, shift;

	freq = IICBUS_GET_FREQUENCY(sc->bus, speed);
	if (freq == 0 || freq > K3IIC_MAX_FREQ_HZ)
		return (IIC_ENOTSUPP);
	/* SCL = functional clock / (2 * load + mode overhead). */
	overhead = freq > K3IIC_FAST_FREQ_HZ ?
	    K3IIC_FAST_OVERHEAD : K3IIC_STANDARD_OVERHEAD;
	shift = freq > K3IIC_FAST_FREQ_HZ ? K3IIC_FAST_SHIFT : 0;
	cycles = howmany(sc->input, freq);
	if (cycles <= overhead || cycles > K3IIC_DIVISOR * K3IIC_DIV_MAX + overhead)
		return (IIC_ENOTSUPP);
	lv = howmany(cycles - overhead, K3IIC_DIVISOR);
	sx_xlock(&sc->lock);
	sc->ctrl = CR_SCL | CR_NO_GCALL | CR_STOP_DET;
	if (freq > K3IIC_FAST_FREQ_HZ)
		sc->ctrl |= CR_FAST;
	/* Firmware may return to standard mode to reset the board via P1. */
	sc->timing = bus_read_4(sc->res, ILCR);
	sc->timing &= ~(K3IIC_DIV_MAX << shift);
	sc->timing |= lv << shift;
	sc->rate = sc->input / (2 * lv + overhead);
	k3iic_init(sc);
	sx_xunlock(&sc->lock);
	return (IIC_ENOADDR);
}

static int
k3iic_error(uint32_t sr)
{

	if ((sr & SR_ARB_LOST) != 0)
		return (IIC_EBUSERR);
	return ((sr & SR_NAK) != 0 ? IIC_ENOACK : IIC_EBUSERR);
}

static int
k3iic_wait_idle(struct k3iic_softc *sc)
{
	uint32_t sr;
	int i;

	for (i = 0; i < K3IIC_POLLS; i++) {
		sr = bus_read_4(sc->res, ISR);
		if ((sr & SR_ERRORS) != 0)
			return (k3iic_error(sr));
		if ((sr & SR_BUSY) == 0)
			return (0);
		DELAY(K3IIC_POLL_US);
	}
	return (IIC_ETIMEOUT);
}

static void
k3iic_issue(struct k3iic_softc *sc, uint32_t cmd, bool read)
{
	uint32_t ctrl;

	ctrl = sc->ctrl | CR_ENABLE | CR_TRANSFER | cmd;
	sc->pending = read ? SR_RX_FULL : SR_TX_EMPTY;
	if ((cmd & CR_STOP) != 0)
		sc->pending |= SR_STOP;
	if (!sc->poll) {
		ctrl |= CR_ARB_IE | CR_ERROR_IE | CR_OVERRUN_IE;
		ctrl |= read ? CR_RX_IE : CR_TX_IE;
		if ((cmd & CR_STOP) != 0)
			ctrl |= CR_STOP_IE;
	}
	bus_write_4(sc->res, ICR, ctrl);
}

static void
k3iic_next_byte(struct k3iic_softc *sc)
{
	struct iic_msg *msg = sc->msg;
	uint32_t cmd;
	bool read;

	read = (msg->flags & IIC_M_RD) != 0;
	if (!read)
		bus_write_4(sc->res, IDBR, msg->buf[sc->pos]);
	cmd = 0;
	sc->pos++;
	if (sc->pos == msg->len) {
		if ((msg->flags & IIC_M_NOSTOP) == 0)
			cmd |= CR_STOP;
		if (read && !sc->more)
			cmd |= CR_NAK;
	}
	k3iic_issue(sc, cmd, read);
}

static void
k3iic_advance(struct k3iic_softc *sc)
{
	uint32_t sr;

	mtx_assert(&sc->mtx, MA_OWNED);
	sr = bus_read_4(sc->res, ISR);
	if ((sr & (sc->pending | SR_ERRORS)) == 0)
		return;
	bus_write_4(sc->res, ISR, sr & SR_EVENTS);
	if ((sr & SR_ERRORS) != 0) {
		sc->error = k3iic_error(sr);
		sc->pending = 0;
	} else {
		/* The final data event and STOP may arrive separately. */
		if ((sr & sc->pending & SR_RX_FULL) != 0)
			sc->msg->buf[sc->pos - 1] = bus_read_4(sc->res, IDBR);
		sc->pending &= ~sr;
		if (sc->pending != 0)
			return;
		if (sc->pos < sc->msg->len) {
			k3iic_next_byte(sc);
			return;
		}
	}
	bus_write_4(sc->res, ICR, sc->ctrl | CR_ENABLE);
	if (!sc->poll)
		wakeup(sc);
}

static void
k3iic_intr(void *arg)
{
	struct k3iic_softc *sc = arg;

	mtx_lock(&sc->mtx);
	if (sc->pending != 0)
		k3iic_advance(sc);
	mtx_unlock(&sc->mtx);
}

static int
k3iic_message(struct k3iic_softc *sc, struct iic_msg *msg, bool more)
{
	uint32_t pending;
	uint16_t pos;
	int error, i;

	mtx_lock(&sc->mtx);
	sc->msg = msg;
	sc->pos = 0;
	sc->more = more;
	sc->poll = cold || SCHEDULER_STOPPED() || sc->cookie == NULL;
	sc->error = 0;
	if ((msg->flags & IIC_M_NOSTART) != 0) {
		k3iic_next_byte(sc);
	} else {
		bus_write_4(sc->res, IDBR, (msg->slave & K3IIC_SLAVE_ADDRESS_MASK) |
		    ((msg->flags & IIC_M_RD) != 0));
		k3iic_issue(sc, CR_START, false);
	}

	/* Apply the timeout to a stalled byte, not the entire message. */
	while (sc->pending != 0) {
		pos = sc->pos;
		pending = sc->pending;
		if (sc->poll) {
			for (i = 0; i < K3IIC_POLLS; i++) {
				k3iic_advance(sc);
				if (sc->pending != pending || sc->pos != pos)
					break;
				DELAY(K3IIC_POLL_US);
			}
		} else if (msleep_sbt(sc, &sc->mtx, 0, "k3iic",
		    K3IIC_TIMEOUT_MS * SBT_1MS, 0, 0) == 0)
			continue;
		if (sc->pending == pending && sc->pos == pos) {
			bus_write_4(sc->res, ICR, sc->ctrl);
			sc->pending = 0;
			sc->error = IIC_ETIMEOUT;
		}
	}
	sc->msg = NULL;
	error = sc->error;
	mtx_unlock(&sc->mtx);
	return (error);
}

static int
k3iic_xfer(device_t dev, struct iic_msg *msgs, uint32_t nmsgs)
{
	struct k3iic_softc *sc = device_get_softc(dev);
	struct resource *r = sc->res;
	struct iic_msg *msg;
	uint32_t i;
	int error;
	bool more;

	for (i = 0; i < nmsgs; i++) {
		msg = &msgs[i];
		if (msg->slave > UINT8_MAX || msg->len == 0 ||
		    (msg->flags & ~(IIC_M_RD | IIC_M_NOSTOP |
		    IIC_M_NOSTART)) != 0 ||
		    (i == nmsgs - 1 && (msg->flags & IIC_M_NOSTOP) != 0))
			return (IIC_ENOTSUPP);
		if ((msg->flags & IIC_M_NOSTART) != 0 &&
		    (i == 0 || (msgs[i - 1].flags & IIC_M_NOSTOP) == 0 ||
		    msgs[i - 1].slave != msg->slave ||
		    ((msgs[i - 1].flags ^ msg->flags) & IIC_M_RD) != 0))
			return (IIC_ENOTSUPP);
	}

	sx_xlock(&sc->lock);
	if (sc->rate == 0) {
		sx_xunlock(&sc->lock);
		return (IIC_ENOTSUPP);
	}
	bus_write_4(r, ISR, SR_EVENTS);
	bus_write_4(r, ICR, sc->ctrl | CR_ENABLE);
	error = k3iic_wait_idle(sc);
	for (i = 0; i < nmsgs && error == 0; i++) {
		more = i + 1 < nmsgs && (msgs[i + 1].flags & IIC_M_NOSTART);
		error = k3iic_message(sc, &msgs[i], more);
	}
	if (error != 0)
		k3iic_init(sc);
	else
		bus_write_4(r, ICR, sc->ctrl);
	sx_xunlock(&sc->lock);
	return (error);
}

static phandle_t
k3iic_node(device_t bus, device_t child)
{

	return (ofw_bus_get_node(bus));
}

static int
k3iic_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_is_compatible(dev, "spacemit,k1-i2c"))
		device_set_desc(dev, "SpacemiT K1 I2C master");
	else if (ofw_bus_is_compatible(dev, "spacemit,k3-i2c"))
		device_set_desc(dev, "SpacemiT K3 I2C master");
	else
		return (ENXIO);
	return (BUS_PROBE_DEFAULT);
}

static int
k3iic_detach(device_t dev)
{
	struct k3iic_softc *sc = device_get_softc(dev);
	int error;

	if ((error = bus_generic_detach(dev)) != 0)
		return (error);
	if (sc->bus != NULL)
		device_delete_child(dev, sc->bus);
	if (sc->cookie != NULL)
		bus_teardown_intr(dev, sc->irq, sc->cookie);
	if (sc->reset_deasserted) {
		(void)hwreset_assert(sc->reset);
		sc->reset_deasserted = false;
	}
	if (sc->func_on) {
		(void)clk_disable(sc->func);
		sc->func_on = false;
	}
	if (sc->pclk_on) {
		(void)clk_disable(sc->pclk);
		sc->pclk_on = false;
	}
	if (sc->irq != NULL)
		bus_release_resource(dev, sc->irq);
	if (sc->reset != NULL)
		hwreset_release(sc->reset);
	if (sc->func != NULL)
		clk_release(sc->func);
	if (sc->pclk != NULL)
		clk_release(sc->pclk);
	if (sc->res != NULL)
		bus_release_resource(dev, sc->res);
	mtx_destroy(&sc->mtx);
	sx_destroy(&sc->lock);
	return (0);
}

static int
k3iic_attach(device_t dev)
{
	struct k3iic_softc *sc = device_get_softc(dev);
	int error;

	sx_init(&sc->lock, "K3 I2C");
	mtx_init(&sc->mtx, device_get_nameunit(dev), NULL, MTX_DEF);
	sc->res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, 0, RF_ACTIVE);
	if (sc->res == NULL || rman_get_size(sc->res) < IRCR + K3IIC_REG_BYTES) {
		error = ENXIO;
		goto fail;
	}
	error = clk_get_by_ofw_name(dev, 0, "bus", &sc->pclk);
	if (error != 0)
		goto fail;
	error = clk_get_by_ofw_name(dev, 0, "func", &sc->func);
	if (error != 0)
		goto fail;
	error = hwreset_get_by_ofw_idx(dev, 0, 0, &sc->reset);
	if (error != 0)
		goto fail;
	error = clk_enable(sc->pclk);
	if (error != 0)
		goto fail;
	sc->pclk_on = true;
	error = clk_enable(sc->func);
	if (error != 0)
		goto fail;
	sc->func_on = true;
	error = hwreset_deassert(sc->reset);
	if (error != 0)
		goto fail;
	sc->reset_deasserted = true;
	error = clk_get_freq(sc->func, &sc->input);
	if (error != 0)
		goto fail;
	error = fdt_pinctrl_configure_by_name(dev, "default");
	if (error != 0)
		goto fail;
	bus_write_4(sc->res, ICR, 0);
	bus_write_4(sc->res, ISR, SR_EVENTS);
	sc->irq = bus_alloc_resource_any(dev, SYS_RES_IRQ, 0, RF_ACTIVE);
	if (sc->irq != NULL && bus_setup_intr(dev, sc->irq,
	    INTR_TYPE_MISC | INTR_MPSAFE, NULL, k3iic_intr, sc,
	    &sc->cookie) != 0) {
		bus_release_resource(dev, sc->irq);
		sc->irq = NULL;
		sc->cookie = NULL;
	}
	if (sc->cookie == NULL)
		device_printf(dev, "interrupt unavailable, using polling\n");
	sc->bus = device_add_child(dev, "iicbus", -1);
	if (sc->bus == NULL) {
		error = ENXIO;
		goto fail;
	}
	SYSCTL_ADD_UINT(device_get_sysctl_ctx(dev),
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
	    "scl", CTLFLAG_RD, &sc->rate, 0, "Configured SCL frequency in Hz");
	bus_attach_children(dev);
	return (0);
fail:
	k3iic_detach(dev);
	return (error);
}

static device_method_t k3iic_methods[] = {
	DEVMETHOD(device_probe,		k3iic_probe),
	DEVMETHOD(device_attach,	k3iic_attach),
	DEVMETHOD(device_detach,	k3iic_detach),
	DEVMETHOD(ofw_bus_get_node,	k3iic_node),
	DEVMETHOD(bus_alloc_resource,	bus_generic_alloc_resource),
	DEVMETHOD(bus_release_resource,	bus_generic_release_resource),
	DEVMETHOD(bus_activate_resource, bus_generic_activate_resource),
	DEVMETHOD(bus_deactivate_resource, bus_generic_deactivate_resource),
	DEVMETHOD(bus_setup_intr,	bus_generic_setup_intr),
	DEVMETHOD(bus_teardown_intr,	bus_generic_teardown_intr),
	DEVMETHOD(iicbus_transfer,	k3iic_xfer),
	DEVMETHOD(iicbus_reset,		k3iic_reset),
	DEVMETHOD(iicbus_callback,	iicbus_null_callback),
	DEVMETHOD_END
};

static driver_t k3iic_driver = {
	"k3iic", k3iic_methods, sizeof(struct k3iic_softc)
};
EARLY_DRIVER_MODULE(k3iic, simplebus, k3iic_driver, 0, 0,
    BUS_PASS_SUPPORTDEV + BUS_PASS_ORDER_MIDDLE);
EARLY_DRIVER_MODULE(ofw_iicbus, k3iic, ofw_iicbus_driver, 0, 0,
    BUS_PASS_SUPPORTDEV + BUS_PASS_ORDER_MIDDLE);
