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
#include <sys/sx.h>

#include <machine/bus.h>

#include <dev/clk/clk.h>
#include <dev/fdt/fdt_pinctrl.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/spibus/spi.h>
#include <dev/spibus/spibusvar.h>

#include "spibus_if.h"

#define	SSP_TOP_CTRL		0x00
#define	 TOP_SSE		(1U << 0)
#define	 TOP_DSS(bits)		(((bits) - 1) << 5)
#define	 TOP_SPO		(1U << 10)
#define	 TOP_SPH		(1U << 11)
#define	 TOP_HOLD_FRAME_LOW	(1U << 14)
#define	SSP_FIFO_CTRL		0x04
#define	 FIFO_TX_THRESHOLD(n)	((n) - 1)
#define	 FIFO_RX_THRESHOLD(n)	(((n) - 1) << 5)
#define	SSP_INT_EN		0x08
#define	 INT_TIMEOUT		(1U << 1)
#define	 INT_RX			(1U << 2)
#define	 INT_TX			(1U << 3)
#define	 INT_OVERRUN		(1U << 4)
#define	 INT_UNDERRUN		(1U << 5)
#define	 INT_BIT_COUNT		(1U << 6)
#define	 INT_ERROR		(INT_OVERRUN | INT_UNDERRUN | INT_BIT_COUNT)
#define	SSP_TIMEOUT		0x0c
#define	 TIMEOUT_MAX		0xffffff
#define	SSP_DATAR		0x10
#define	SSP_STATUS		0x14
#define	 STATUS_BSY		(1U << 0)
#define	 STATUS_TNF		(1U << 6)
#define	 STATUS_TUR		(1U << 12)
#define	 STATUS_RNE		(1U << 14)
#define	 STATUS_RX_LEVEL(s)	((((s) >> 15) & 0x1f) + 1)
#define	 STATUS_ROR		(1U << 20)
#define	 STATUS_BCE		(1U << 21)
#define	 STATUS_ERROR		(STATUS_TUR | STATUS_ROR | STATUS_BCE)
#define	SSP_FIFO_DEPTH		32
#define	SSP_THRESHOLD		(SSP_FIFO_DEPTH / 2)
#define	SSP_RX_IDLE_WORDS	3

struct k3spi_pio {
	const uint8_t	*tx;
	uint8_t		*rx;
	uint32_t	ntx;
	uint32_t	nrx;
	uint32_t	sent;
	uint32_t	received;
	int		error;
};

struct k3spi_softc {
	struct resource	*res;
	struct resource	*irq;
	void		*cookie;
	clk_t		core;
	clk_t		bus;
	hwreset_t	reset;
	struct sx	lock;		/* Serialize complete SPI commands. */
	struct mtx	mtx;		/* Protect the current FIFO transfer. */
	struct k3spi_pio *pio;
	uint64_t	rate;
	uint64_t	bus_rate;
	uint32_t	request;
	bool		core_on;
	bool		bus_on;
	bool		reset_deasserted;
};

static struct ofw_compat_data k3spi_compat[] = {
	{ "spacemit,k3-spi", 1 },
	{ "spacemit,k1-spi", 1 },
	{ NULL, 0 }
};

static int
k3spi_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    ofw_bus_search_compatible(dev, k3spi_compat)->ocd_data == 0)
		return (ENXIO);
	device_set_desc(dev, "SpacemiT K3 SPI controller");
	return (BUS_PROBE_DEFAULT);
}

static int
k3spi_speed(struct k3spi_softc *sc, uint32_t hz, bool nosleep)
{
	int error, rv;

	if (sc->core_on && sc->rate != 0 &&
	    (hz == 0 || hz == sc->request || hz == sc->rate))
		return (0);
	if (hz == 0)
		return (ERANGE);
	/* Clock operations take the sleepable clock topology lock. */
	if (nosleep)
		return (EWOULDBLOCK);
	/* The APBC source selector can only change with the gate closed. */
	if (sc->core_on) {
		error = clk_disable(sc->core);
		if (error != 0)
			return (error);
		sc->core_on = false;
	}
	sc->request = 0;
	sc->rate = 0;
	error = clk_set_freq(sc->core, hz, CLK_SET_ROUND_DOWN);
	rv = clk_enable(sc->core);
	if (rv != 0)
		return (rv);
	sc->core_on = true;
	if (error != 0)
		return (error);
	error = clk_get_freq(sc->core, &sc->rate);
	if (error != 0)
		return (error);
	if (sc->rate == 0 || sc->rate > hz)
		return (ERANGE);
	sc->request = hz;
	return (0);
}

static int
k3spi_wait(struct resource *res, uint32_t mask, uint32_t want, sbintime_t limit)
{
	sbintime_t deadline;
	uint32_t status;

	deadline = sbinuptime() + limit;
	do {
		status = bus_read_4(res, SSP_STATUS);
		if ((status & STATUS_ERROR) != 0)
			return (EIO);
		if ((status & mask) == want)
			return (0);
		DELAY(1);
	} while (sbinuptime() < deadline);
	return (ETIMEDOUT);
}

static int
k3spi_drain(struct resource *res)
{
	u_int i;

	/* A byte can arrive after a receive timeout. Keep CS inactive. */
	for (i = 0; (bus_read_4(res, SSP_STATUS) & STATUS_RNE) != 0; i++) {
		if (i == SSP_FIFO_DEPTH)
			return (EIO);
		(void)bus_read_4(res, SSP_DATAR);
	}
	return (0);
}

static int
k3spi_service(struct k3spi_softc *sc, struct k3spi_pio *x)
{
	struct resource *res = sc->res;
	uint32_t count, length, mask, status;
	uint8_t data;

	status = bus_read_4(res, SSP_STATUS);
	bus_write_4(res, SSP_STATUS, status);
	if ((status & STATUS_ERROR) != 0)
		return (EIO);

	length = MAX(x->ntx, x->nrx);
	if ((status & STATUS_RNE) != 0) {
		count = STATUS_RX_LEVEL(status);
		if (count > x->sent - x->received)
			return (EIO);
		while (count-- != 0) {
			data = bus_read_4(res, SSP_DATAR);
			if (x->rx != NULL && x->received < x->nrx)
				x->rx[x->received] = data;
			x->received++;
		}
		if (x->received == length)
			return (0);
	}

	/* Reserve an RX slot for every byte queued, including dummy bytes. */
	count = SSP_FIFO_DEPTH - (x->sent - x->received);
	if ((status & STATUS_TNF) != 0) {
		count = MIN(count, length - x->sent);
		while (count-- != 0) {
			data = x->tx != NULL && x->sent < x->ntx ?
			    x->tx[x->sent] : 0;
			bus_write_4(res, SSP_DATAR, data);
			x->sent++;
		}
	}
	if (sc->pio != NULL) {
		mask = INT_RX | INT_TIMEOUT | INT_ERROR;
		if (x->sent < length && x->sent - x->received < SSP_FIFO_DEPTH)
			mask |= INT_TX;
		bus_write_4(res, SSP_INT_EN, mask);
	}
	return (EINPROGRESS);
}

static void
k3spi_intr(void *arg)
{
	struct k3spi_softc *sc = arg;
	struct k3spi_pio *x;

	mtx_lock(&sc->mtx);
	x = sc->pio;
	if (x != NULL) {
		x->error = k3spi_service(sc, x);
		if (x->error != EINPROGRESS) {
			bus_write_4(sc->res, SSP_INT_EN, 0);
			sc->pio = NULL;
			wakeup(sc);
		}
	}
	mtx_unlock(&sc->mtx);
}

static int
k3spi_io(struct k3spi_softc *sc, const uint8_t *tx, uint32_t ntx, uint8_t *rx,
    uint32_t nrx, sbintime_t limit, bool poll)
{
	struct k3spi_pio x = { .tx = tx, .rx = rx, .ntx = ntx, .nrx = nrx };
	sbintime_t deadline;
	uint32_t received;

	if (ntx == 0 && nrx == 0)
		return (0);
	/* Bound stalls independently of the length of the transfer. */
	limit *= SSP_FIFO_DEPTH;
	if (poll) {
		deadline = sbinuptime() + limit;
		do {
			received = x.received;
			x.error = k3spi_service(sc, &x);
			if (x.error != EINPROGRESS)
				return (x.error);
			if (x.received != received)
				deadline = sbinuptime() + limit;
			else
				DELAY(1);
		} while (sbinuptime() < deadline);
		return (ETIMEDOUT);
	}

	mtx_lock(&sc->mtx);
	sc->pio = &x;
	x.error = k3spi_service(sc, &x);
	while (x.error == EINPROGRESS) {
		received = x.received;
		if (msleep_sbt(sc, &sc->mtx, 0, "k3spi", limit, 0, 0) != 0 &&
		    x.error == EINPROGRESS && received == x.received)
			x.error = ETIMEDOUT;
	}
	bus_write_4(sc->res, SSP_INT_EN, 0);
	sc->pio = NULL;
	mtx_unlock(&sc->mtx);
	return (x.error);
}

static int
k3spi_transfer(device_t dev, device_t child, struct spi_command *cmd)
{
	struct k3spi_softc *sc = device_get_softc(dev);
	struct resource *res = sc->res;
	sbintime_t limit;
	uint64_t timeout;
	uint32_t ctrl, cs, hz, mode;
	bool nosleep, poll;
	int error;

	if (cmd == NULL || spibus_get_cs(child, &cs) != 0 || cs != 0 ||
	    spibus_get_mode(child, &mode) != 0 || mode > SPIBUS_MODE_CPOL_CPHA ||
	    spibus_get_clock(child, &hz) != 0)
		return (EINVAL);
	nosleep = (cmd->flags & SPI_FLAG_NO_SLEEP) != 0 || SCHEDULER_STOPPED();
	if (nosleep) {
		if (!sx_try_xlock(&sc->lock))
			return (EBUSY);
	} else
		sx_xlock(&sc->lock);
	error = k3spi_speed(sc, hz, nosleep);
	if (error != 0)
		goto out;

	/* Allow one byte time plus a millisecond for the controller. */
	limit = SBT_1MS + howmany(CHAR_BIT * SBT_1S, sc->rate);
	poll = nosleep || cold || sc->cookie == NULL;
	/* Signal a short final RX batch after three idle word times. */
	timeout = howmany(SSP_RX_IDLE_WORDS * CHAR_BIT * sc->bus_rate,
	    sc->rate);
	bus_write_4(res, SSP_TIMEOUT, MIN(timeout, TIMEOUT_MAX));
	ctrl = TOP_DSS(CHAR_BIT) | TOP_HOLD_FRAME_LOW | TOP_SSE;
	if ((mode & SPIBUS_MODE_CPOL) != 0)
		ctrl |= TOP_SPO;
	if ((mode & SPIBUS_MODE_CPHA) != 0)
		ctrl |= TOP_SPH;
	bus_write_4(res, SSP_STATUS, STATUS_ERROR);
	error = k3spi_drain(res);
	if (error != 0)
		goto out;
	bus_write_4(res, SSP_TOP_CTRL, ctrl);
	error = k3spi_io(sc, cmd->tx_cmd, cmd->tx_cmd_sz, cmd->rx_cmd,
	    cmd->rx_cmd_sz, limit, poll);
	if (error == 0)
		error = k3spi_io(sc, cmd->tx_data, cmd->tx_data_sz,
		    cmd->rx_data, cmd->rx_data_sz, limit, poll);
	if (error == 0)
		error = k3spi_wait(res, STATUS_BSY, 0, limit);
out:
	/* The native frame signal can stay asserted with the port idle. */
	if (error == 0 && (cmd->flags & SPI_FLAG_KEEP_CS) != 0)
		bus_write_4(res, SSP_TOP_CTRL, ctrl & ~TOP_SSE);
	else
		bus_write_4(res, SSP_TOP_CTRL, 0);
	sx_xunlock(&sc->lock);
	return (error);
}

static phandle_t
k3spi_get_node(device_t bus, device_t child)
{

	return (ofw_bus_get_node(bus));
}

static void
k3spi_release(device_t dev)
{
	struct k3spi_softc *sc = device_get_softc(dev);

	if (sc->cookie != NULL)
		bus_teardown_intr(dev, sc->irq, sc->cookie);
	if (sc->irq != NULL)
		bus_release_resource(dev, sc->irq);
	if (sc->reset_deasserted)
		(void)hwreset_assert(sc->reset);
	if (sc->core_on)
		(void)clk_disable(sc->core);
	if (sc->bus_on)
		(void)clk_disable(sc->bus);
	if (sc->reset != NULL)
		hwreset_release(sc->reset);
	if (sc->core != NULL)
		clk_release(sc->core);
	if (sc->bus != NULL)
		clk_release(sc->bus);
	if (sc->res != NULL)
		bus_release_resource(dev, sc->res);
	mtx_destroy(&sc->mtx);
	sx_destroy(&sc->lock);
}

static int
k3spi_attach(device_t dev)
{
	struct k3spi_softc *sc = device_get_softc(dev);
	int error;

	sc->res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, 0, RF_ACTIVE);
	if (sc->res == NULL)
		return (ENXIO);
	sx_init(&sc->lock, "K3 SPI");
	mtx_init(&sc->mtx, device_get_nameunit(dev), NULL, MTX_DEF);
	error = clk_get_by_ofw_name(dev, 0, "bus", &sc->bus);
	if (error != 0)
		goto fail;
	error = clk_get_by_ofw_name(dev, 0, "core", &sc->core);
	if (error != 0)
		goto fail;
	error = hwreset_get_by_ofw_idx(dev, 0, 0, &sc->reset);
	if (error != 0)
		goto fail;
	error = clk_enable(sc->bus);
	if (error != 0)
		goto fail;
	sc->bus_on = true;
	error = clk_enable(sc->core);
	if (error != 0)
		goto fail;
	sc->core_on = true;
	error = hwreset_deassert(sc->reset);
	if (error != 0)
		goto fail;
	sc->reset_deasserted = true;
	error = clk_get_freq(sc->core, &sc->rate);
	if (error != 0)
		goto fail;
	error = clk_get_freq(sc->bus, &sc->bus_rate);
	if (error != 0)
		goto fail;
	if (sc->bus_rate == 0) {
		error = ERANGE;
		goto fail;
	}
	bus_write_4(sc->res, SSP_TOP_CTRL, 0);
	bus_write_4(sc->res, SSP_FIFO_CTRL, FIFO_TX_THRESHOLD(SSP_THRESHOLD) |
	    FIFO_RX_THRESHOLD(SSP_THRESHOLD));
	bus_write_4(sc->res, SSP_INT_EN, 0);
	bus_write_4(sc->res, SSP_TIMEOUT, 0);
	bus_write_4(sc->res, SSP_STATUS, STATUS_ERROR);
	if (OF_hasprop(ofw_bus_get_node(dev), "pinctrl-0")) {
		error = fdt_pinctrl_configure_by_name(dev, "default");
		if (error != 0)
			goto fail;
	}
	sc->irq = bus_alloc_resource_any(dev, SYS_RES_IRQ, 0,
	    RF_ACTIVE | RF_SHAREABLE);
	if (sc->irq != NULL && bus_setup_intr(dev, sc->irq,
	    INTR_TYPE_MISC | INTR_MPSAFE, NULL, k3spi_intr, sc,
	    &sc->cookie) != 0) {
		bus_release_resource(dev, sc->irq);
		sc->irq = NULL;
		device_printf(dev, "Cannot set up interrupt, using polling\n");
	}
	if (device_add_child(dev, "spibus", DEVICE_UNIT_ANY) == NULL) {
		error = ENXIO;
		goto fail;
	}
	bus_attach_children(dev);
	return (0);
fail:
	k3spi_release(dev);
	return (error);
}

static int
k3spi_detach(device_t dev)
{
	int error;

	error = bus_generic_detach(dev);
	if (error != 0)
		return (error);
	error = device_delete_children(dev);
	if (error != 0)
		return (error);
	k3spi_release(dev);
	return (0);
}

static device_method_t k3spi_methods[] = {
	DEVMETHOD(device_probe,		k3spi_probe),
	DEVMETHOD(device_attach,	k3spi_attach),
	DEVMETHOD(device_detach,	k3spi_detach),
	DEVMETHOD(ofw_bus_get_node,	k3spi_get_node),
	DEVMETHOD(spibus_transfer,	k3spi_transfer),
	DEVMETHOD_END
};

static driver_t k3spi_driver = {
	"k3spi", k3spi_methods, sizeof(struct k3spi_softc)
};

DRIVER_MODULE(k3spi, simplebus, k3spi_driver, 0, 0);
DRIVER_MODULE(ofw_spibus, k3spi, ofw_spibus_driver, 0, 0);
MODULE_DEPEND(k3spi, ofw_spibus, 1, 1, 1);
SIMPLEBUS_PNP_INFO(k3spi_compat);
