/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/* SpacemiT timer block. Each instance exposes one shared event timer. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/intr.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>
#include <sys/timeet.h>

#include <machine/bus.h>
#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#define	TIMER_ENABLE		0x00
#define	TIMER_MODE		0x04
#define	TIMER_SOURCE		0x0c
#define	TIMER_MATCH0(n)		(0x10 + 16 * (n))
#define	TIMER_LOAD(n)		(0x40 + 4 * (n))
#define	TIMER_RELOAD(n)		(0x50 + 4 * (n))
#define	TIMER_IRQ_ENABLE(n)	(0x60 + 4 * (n))
#define	TIMER_IRQ_CLEAR(n)	(0x70 + 4 * (n))
#define	TIMER_IRQ_STATUS(n)	(0x80 + 4 * (n))
#define	TIMER_COUNT(n)		(0x90 + 4 * (n))
#define	 MATCH_BITS		7U
#define	 MATCH0			1U
#define	MIN_TICKS		16U
#define	K3_TIMER1_BASE		0xd4016000
#define	K3_TIMER1_COUNTER0_IRQ	26
#define	K3_TIMER_REG_BYTES	sizeof(uint32_t)
#define	K3_TIMER_MAX_ID	2
#define	K3_TIMER_SYNC_POLLS_PER_US	10
#define	K3_TIMER_QUIESCE_POLLS	10
#define	K3_TIMER_POLL_US	1
#define	K3_TIMER_SOURCE_MASK	3U
#define	K3_TIMER_SOURCE_SHIFT	2
#define	K3_TIMER_SPECIAL_ID	2
#define	K3_TIMER_SPECIAL_SHIFT	5
#define	K3_TIMER_MIN_RATE_HZ	32768
#define	K3_TIMER_SYNC_RATE_HZ	3000000
#define	K3_TIMER_QUALITY	200
#define	K3_TIMER_MAX_TICKS	0xfffffffeULL

struct k3timer_softc {
	struct resource	*mem;
	struct resource	*irq;
	void		*cookie;
	clk_t		bus;
	clk_t		func;
	hwreset_t	reset;
	struct mtx	lock;
	struct eventtimer et;
	uint32_t	id;
	u_int		sync_us;
};

static int
k3timer_wait(struct k3timer_softc *sc, u_int reg, uint32_t mask, uint32_t val)
{
	u_int i;

	for (i = 0; i < K3_TIMER_SYNC_POLLS_PER_US * sc->sync_us; i++) {
		if ((bus_read_4(sc->mem, reg) & mask) == val)
			return (0);
		DELAY(K3_TIMER_POLL_US);
	}
	return (ETIMEDOUT);
}

static int
k3timer_write(struct k3timer_softc *sc, u_int reg, uint32_t mask, uint32_t val)
{
	uint32_t v;

	v = mask == UINT32_MAX ? 0 : bus_read_4(sc->mem, reg) & ~mask;
	bus_write_4(sc->mem, reg, v | val);
	fence();
	return (k3timer_wait(sc, reg, mask, val));
}

static int
k3timer_quiesce(struct k3timer_softc *sc)
{
	uint32_t n, prev, cur;
	int error, rv, i;

	n = sc->id;
	error = k3timer_write(sc, TIMER_IRQ_ENABLE(n), MATCH_BITS, 0);
	rv = k3timer_write(sc, TIMER_ENABLE, 1U << n, 0);
	if (error == 0)
		error = rv;
	/* The APB view of COUNT can lag the counter by three cycles. */
	prev = bus_read_4(sc->mem, TIMER_COUNT(n));
	for (i = 0; i < K3_TIMER_QUIESCE_POLLS; i++) {
		DELAY(sc->sync_us);
		cur = bus_read_4(sc->mem, TIMER_COUNT(n));
		if (prev == cur)
			break;
		prev = cur;
	}
	if (i == K3_TIMER_QUIESCE_POLLS && error == 0)
		error = ETIMEDOUT;
	bus_write_4(sc->mem, TIMER_IRQ_CLEAR(n), MATCH_BITS);
	fence();
	rv = k3timer_wait(sc, TIMER_IRQ_STATUS(n), MATCH_BITS, 0);
	return (error != 0 ? error : rv);
}

static int
k3timer_setup(struct k3timer_softc *sc)
{
	uint32_t n, mask;
	int error;

	n = sc->id;
	mask = K3_TIMER_SOURCE_MASK << (n == K3_TIMER_SPECIAL_ID ?
	    K3_TIMER_SPECIAL_SHIFT : K3_TIMER_SOURCE_SHIFT * n);
	error = k3timer_quiesce(sc);
	if (error == 0)
		error = k3timer_write(sc, TIMER_SOURCE, mask, 0);
	if (error == 0)
		error = k3timer_write(sc, TIMER_MODE, 1U << n, 1U << n);
	if (error == 0)
		error = k3timer_write(sc, TIMER_RELOAD(n), MATCH_BITS, 0);
	if (error == 0)
		error = k3timer_write(sc, TIMER_LOAD(n), UINT32_MAX, 0);
	return (error);
}

static int
k3timer_start(struct eventtimer *et, sbintime_t first, sbintime_t period)
{
	struct k3timer_softc *sc = et->et_priv;
	uint32_t n, ticks;
	int error;

	if (period != 0 || first <= 0 || first > et->et_max_period)
		return (EINVAL);
	ticks = ((uint64_t)first * et->et_frequency) >> 32;
	ticks = MAX(ticks, MIN_TICKS);
	n = sc->id;
	mtx_lock_spin(&sc->lock);
	error = k3timer_quiesce(sc);
	if (error == 0)
		error = k3timer_write(sc, TIMER_MATCH0(n), UINT32_MAX,
		    ticks - 1);
	if (error == 0)
		error = k3timer_write(sc, TIMER_IRQ_ENABLE(n), MATCH_BITS,
		    MATCH0);
	if (error == 0)
		error = k3timer_write(sc, TIMER_ENABLE, 1U << n, 1U << n);
	if (error != 0)
		(void)k3timer_quiesce(sc);
	mtx_unlock_spin(&sc->lock);
	return (error);
}

static int
k3timer_stop(struct eventtimer *et)
{
	struct k3timer_softc *sc = et->et_priv;
	int error;

	mtx_lock_spin(&sc->lock);
	error = k3timer_quiesce(sc);
	mtx_unlock_spin(&sc->lock);
	return (error);
}

static int
k3timer_intr(void *arg)
{
	struct k3timer_softc *sc = arg;
	struct eventtimer *et = &sc->et;
	uint32_t status;

	mtx_lock_spin(&sc->lock);
	status = bus_read_4(sc->mem, TIMER_IRQ_STATUS(sc->id));
	if ((status & MATCH0) == 0) {
		mtx_unlock_spin(&sc->lock);
		return (FILTER_STRAY);
	}
	(void)k3timer_quiesce(sc);
	mtx_unlock_spin(&sc->lock);
	if (et->et_active)
		et->et_event_cb(et, et->et_arg);
	return (FILTER_HANDLED);
}

static int
k3timer_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "spacemit,k3-timer"))
		return (ENXIO);
	device_set_desc(dev, "SpacemiT K3 event timer");
	return (BUS_PROBE_DEFAULT);
}

static int
k3timer_attach(device_t dev)
{
	struct k3timer_softc *sc = device_get_softc(dev);
	phandle_t node = ofw_bus_get_node(dev);
	pcell_t irq[2];
	uint64_t rate;
	int error;

	if (!OF_hasprop(node, "spacemit,counter")) {
		/* Older trees describe only the first output of timer 1. */
		if (bus_get_resource_start(dev, SYS_RES_MEMORY, 0) !=
		    K3_TIMER1_BASE ||
		    OF_getencprop(node, "interrupts", irq, sizeof(irq)) !=
		    sizeof(irq) || irq[0] != K3_TIMER1_COUNTER0_IRQ)
			return (EINVAL);
		sc->id = 0;
	} else if (OF_getencprop(node, "spacemit,counter", &sc->id,
	    sizeof(sc->id)) != sizeof(sc->id) || sc->id > K3_TIMER_MAX_ID)
		return (EINVAL);
	sc->mem = bus_alloc_resource_any(dev, SYS_RES_MEMORY, 0, RF_ACTIVE);
	sc->irq = bus_alloc_resource_any(dev, SYS_RES_IRQ, 0, RF_ACTIVE);
	error = ENXIO;
	if (sc->mem == NULL || sc->irq == NULL ||
	    rman_get_size(sc->mem) < TIMER_COUNT(sc->id) + K3_TIMER_REG_BYTES)
		goto fail;
	if ((error = clk_get_by_ofw_name(dev, node, "bus", &sc->bus)) != 0 ||
	    (error = clk_get_by_ofw_name(dev, node, "func", &sc->func)) != 0 ||
	    (error = hwreset_get_by_ofw_idx(dev, node, 0, &sc->reset)) != 0 ||
	    (error = clk_enable(sc->bus)) != 0 ||
	    (error = hwreset_assert(sc->reset)) != 0)
		goto fail;
	if (OF_hasprop(node, "assigned-clocks") &&
	    (error = clk_set_assigned(dev, node)) != 0)
		goto fail;
	if ((error = clk_enable(sc->func)) != 0 ||
	    (error = hwreset_deassert(sc->reset)) != 0 ||
	    (error = clk_get_freq(sc->func, &rate)) != 0)
		goto fail;
	if (rate < K3_TIMER_MIN_RATE_HZ || rate > UINT32_MAX) {
		error = ERANGE;
		goto fail;
	}
	sc->sync_us = howmany(K3_TIMER_SYNC_RATE_HZ, rate);
	sc->et.et_name = device_get_nameunit(dev);
	sc->et.et_flags = ET_FLAGS_ONESHOT;
	sc->et.et_quality = K3_TIMER_QUALITY;
	sc->et.et_frequency = rate;
	sc->et.et_min_period = howmany((uint64_t)MIN_TICKS << 32, rate);
	sc->et.et_max_period = (K3_TIMER_MAX_TICKS << 32) / rate;
	sc->et.et_start = k3timer_start;
	sc->et.et_stop = k3timer_stop;
	sc->et.et_priv = sc;
	error = k3timer_setup(sc);
	if (error != 0)
		goto fail;
	mtx_init(&sc->lock, device_get_nameunit(dev), NULL, MTX_SPIN);
	error = bus_setup_intr(dev, sc->irq, INTR_TYPE_CLK | INTR_MPSAFE,
	    k3timer_intr, NULL, sc, &sc->cookie);
	if (error == 0)
		return (et_register(&sc->et));
	mtx_destroy(&sc->lock);
fail:
	if (sc->reset != NULL)
		hwreset_release(sc->reset);
	if (sc->func != NULL)
		clk_release(sc->func);
	if (sc->bus != NULL)
		clk_release(sc->bus);
	if (sc->irq != NULL)
		bus_release_resource(dev, sc->irq);
	if (sc->mem != NULL)
		bus_release_resource(dev, sc->mem);
	return (error);
}

static int
k3timer_resume(device_t dev)
{
	struct k3timer_softc *sc = device_get_softc(dev);
	int error;

	mtx_lock_spin(&sc->lock);
	error = k3timer_setup(sc);
	mtx_unlock_spin(&sc->lock);
	return (error);
}

static device_method_t k3timer_methods[] = {
	DEVMETHOD(device_probe,		k3timer_probe),
	DEVMETHOD(device_attach,	k3timer_attach),
	DEVMETHOD(device_resume,	k3timer_resume),
	DEVMETHOD_END
};

static driver_t k3timer_driver = {
	"k3timer", k3timer_methods, sizeof(struct k3timer_softc)
};
DRIVER_MODULE(k3timer, simplebus, k3timer_driver, 0, 0);
