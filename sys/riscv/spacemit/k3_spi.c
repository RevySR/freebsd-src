/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include "opt_xdma.h"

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
#ifdef DEV_XDMA
#include <dev/xdma/xdma.h>
#endif

#include "spibus_if.h"

#define	SSP_TOP_CTRL		0x00
#define	 TOP_SSE		(1U << 0)
#define	 TOP_DSS(bits)		(((bits) - 1) << 5)
#define	 TOP_SPO		(1U << 10)
#define	 TOP_SPH		(1U << 11)
#define	 TOP_TRAIL		(1U << 13)
#define	 TOP_HOLD_FRAME_LOW	(1U << 14)
#define	SSP_FIFO_CTRL		0x04
#define	 FIFO_TX_THRESHOLD(n)	((n) - 1)
#define	 FIFO_RX_THRESHOLD(n)	(((n) - 1) << 5)
#define	 FIFO_TX_DMA		(1U << 10)
#define	 FIFO_RX_DMA		(1U << 11)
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

#ifdef DEV_XDMA
/* Split one contiguous DMA page between the two directions. */
#define	SSP_DMA_MAX		(PAGE_SIZE / 2)

struct k3spi_channel {
	struct k3spi_softc *sc;
	xdma_controller_t *dma;
	xdma_channel_t	*chan;
	bool		done;
};
#endif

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
#ifdef DEV_XDMA
	struct k3spi_channel rx;
	struct k3spi_channel tx;
	bus_dma_tag_t	tag;
	bus_dmamap_t	map;
	bus_addr_t	addr;
	uint8_t		*buf;
	uint32_t	dma_len;
	int		dma_error;
	bool		loaded;
	bool		dma_failed;
	bool		dma_busy;
#endif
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

#ifdef DEV_XDMA
static int
k3spi_dma_done(void *arg, xdma_transfer_status_t *status)
{
	struct k3spi_channel *ch = arg;
	struct k3spi_softc *sc = ch->sc;

	mtx_lock(&sc->mtx);
	ch->done = true;
	if (status->error != 0 || status->transferred != sc->dma_len)
		sc->dma_error = EIO;
	if (sc->dma_error != 0 || (sc->rx.done && sc->tx.done))
		wakeup(sc);
	mtx_unlock(&sc->mtx);
	return (0);
}

static int
k3spi_dma_channel(device_t dev, struct k3spi_channel *ch, const char *name)
{

	ch->sc = device_get_softc(dev);
	ch->dma = xdma_ofw_get(dev, name);
	if (ch->dma == NULL)
		return (ENXIO);
	ch->chan = xdma_channel_alloc(ch->dma, 0);
	if (ch->chan == NULL)
		return (ENXIO);
	return (xdma_setup_intr(ch->chan, 0, k3spi_dma_done, ch, NULL));
}

static void
k3spi_dma_map(void *arg, bus_dma_segment_t *segs, int nseg, int error)
{
	struct k3spi_softc *sc = arg;

	if (error == 0 && nseg == 1) {
		sc->addr = segs[0].ds_addr;
		sc->loaded = true;
	}
}

static int
k3spi_dma_drop(struct k3spi_channel *ch)
{

	if (ch->chan != NULL) {
		if (xdma_channel_free(ch->chan) != 0)
			return (EBUSY);
		ch->chan = NULL;
	}
	if (ch->dma != NULL) {
		xdma_put(ch->dma);
		ch->dma = NULL;
	}
	return (0);
}

static int
k3spi_dma_free(struct k3spi_softc *sc)
{
	int rxerr, txerr;

	/* Keep the mapping until neither channel can access the page. */
	if (sc->dma_busy) {
		rxerr = xdma_control(sc->rx.chan, XDMA_CMD_TERMINATE);
		txerr = xdma_control(sc->tx.chan, XDMA_CMD_TERMINATE);
		if (rxerr != 0 || txerr != 0)
			return (EBUSY);
		bus_dmamap_sync(sc->tag, sc->map,
		    BUS_DMASYNC_POSTREAD | BUS_DMASYNC_POSTWRITE);
		sc->dma_busy = false;
	}
	if (k3spi_dma_drop(&sc->rx) != 0 || k3spi_dma_drop(&sc->tx) != 0)
		return (EBUSY);
	if (sc->loaded) {
		bus_dmamap_unload(sc->tag, sc->map);
		sc->loaded = false;
	}
	if (sc->buf != NULL) {
		bus_dmamem_free(sc->tag, sc->buf, sc->map);
		sc->buf = NULL;
	}
	if (sc->tag != NULL) {
		bus_dma_tag_destroy(sc->tag);
		sc->tag = NULL;
	}
	return (0);
}

static void
k3spi_dma_init(device_t dev)
{
	struct k3spi_softc *sc = device_get_softc(dev);
	int error;

	if (sc->cookie == NULL || !OF_hasprop(ofw_bus_get_node(dev), "dmas"))
		return;
	if (k3spi_dma_channel(dev, &sc->rx, "rx") != 0 ||
	    k3spi_dma_channel(dev, &sc->tx, "tx") != 0 ||
	    sc->rx.dma->dma_dev != sc->tx.dma->dma_dev)
		goto fail;

	error = bus_dma_tag_create(bus_get_dma_tag(sc->rx.dma->dma_dev),
	    PAGE_SIZE, 0, BUS_SPACE_MAXADDR, BUS_SPACE_MAXADDR, NULL, NULL,
	    PAGE_SIZE, 1, PAGE_SIZE, 0, NULL, NULL, &sc->tag);
	if (error != 0)
		goto fail;
	error = bus_dmamem_alloc(sc->tag, (void **)&sc->buf,
	    BUS_DMA_WAITOK | BUS_DMA_ZERO, &sc->map);
	if (error != 0)
		goto fail;
	error = bus_dmamap_load(sc->tag, sc->map, sc->buf, PAGE_SIZE,
	    k3spi_dma_map, sc, BUS_DMA_NOWAIT);
	if (error == 0 && sc->loaded)
		return;
fail:
	k3spi_dma_free(sc);
	device_printf(dev, "DMA unavailable, using programmed I/O\n");
}

static int
k3spi_dma_request(struct k3spi_softc *sc, struct k3spi_channel *ch)
{
	struct xdma_request req;
	bus_addr_t fifo;
	bool tx;

	fifo = rman_get_start(sc->res) + SSP_DATAR;
	tx = ch == &sc->tx;
	req = (struct xdma_request) {
		.operation = XDMA_FIFO,
		.req_type = XR_TYPE_PHYS,
		.direction = tx ? XDMA_MEM_TO_DEV : XDMA_DEV_TO_MEM,
		.src_addr = tx ? sc->addr : fifo,
		.dst_addr = tx ? fifo : sc->addr + SSP_DMA_MAX,
		.src_width = sizeof(uint8_t),
		.dst_width = sizeof(uint8_t),
		.burst_bytes = SSP_THRESHOLD,
		.block_num = 1,
		.block_len = sc->dma_len,
	};
	return (xdma_request(ch->chan, &req));
}

static int
k3spi_dma_io(struct k3spi_softc *sc, const uint8_t *tx, uint32_t ntx,
    uint8_t *rx, uint32_t nrx, sbintime_t limit)
{
	struct resource *res = sc->res;
	sbintime_t timeout;
	uint32_t fifo, top;
	int error;

	sc->dma_len = MAX(ntx, nrx);
	if (tx == NULL)
		ntx = 0;
	if (ntx != 0)
		memcpy(sc->buf, tx, ntx);
	memset(sc->buf + ntx, 0, sc->dma_len - ntx);
	bus_dmamap_sync(sc->tag, sc->map,
	    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);
	sc->dma_busy = true;
	sc->rx.done = sc->tx.done = false;
	sc->dma_error = 0;

	/* Arm both channels before the SSP can issue the first TX request. */
	if (k3spi_dma_request(sc, &sc->rx) != 0 ||
	    k3spi_dma_request(sc, &sc->tx) != 0 ||
	    xdma_control(sc->rx.chan, XDMA_CMD_BEGIN) != 0 ||
	    xdma_control(sc->tx.chan, XDMA_CMD_BEGIN) != 0) {
		sc->dma_failed = true;
		if (k3spi_dma_free(sc) != 0)
			return (EIO);
		return (EAGAIN);
	}

	top = bus_read_4(res, SSP_TOP_CTRL);
	fifo = bus_read_4(res, SSP_FIFO_CTRL);
	bus_write_4(res, SSP_TOP_CTRL, top | TOP_TRAIL);
	bus_write_4(res, SSP_FIFO_CTRL, fifo | FIFO_RX_DMA | FIFO_TX_DMA);

	timeout = limit +
	    howmany(sc->dma_len * CHAR_BIT * SBT_1S, sc->rate);
	mtx_lock(&sc->mtx);
	while (sc->dma_error == 0 && (!sc->rx.done || !sc->tx.done)) {
		if (msleep_sbt(sc, &sc->mtx, 0, "k3spidma", timeout,
		    0, 0) != 0 && sc->dma_error == 0 &&
		    (!sc->rx.done || !sc->tx.done))
			sc->dma_error = ETIMEDOUT;
	}
	error = sc->dma_error;
	mtx_unlock(&sc->mtx);

	bus_write_4(res, SSP_FIFO_CTRL, fifo);
	bus_write_4(res, SSP_TOP_CTRL, top);
	if ((bus_read_4(res, SSP_STATUS) & STATUS_ERROR) != 0)
		error = EIO;
	if (error != 0) {
		/* Some bytes may have reached the device.  Never replay them. */
		sc->dma_failed = true;
		k3spi_dma_free(sc);
		return (error);
	}

	bus_dmamap_sync(sc->tag, sc->map,
	    BUS_DMASYNC_POSTREAD | BUS_DMASYNC_POSTWRITE);
	sc->dma_busy = false;
	if (rx != NULL && nrx != 0)
		memcpy(rx, sc->buf + SSP_DMA_MAX, nrx);
	return (0);
}
#endif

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
#ifdef DEV_XDMA
	if (!poll && sc->loaded && !sc->dma_failed &&
	    MAX(ntx, nrx) >= SSP_THRESHOLD &&
	    MAX(ntx, nrx) <= SSP_DMA_MAX) {
		int error;

		error = k3spi_dma_io(sc, tx, ntx, rx, nrx, limit);
		if (error != EAGAIN)
			return (error);
	}
#endif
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
#ifdef DEV_XDMA
	/* A late callback from a failed transfer must not reach a new one. */
	if (sc->dma_failed && !nosleep && k3spi_dma_free(sc) == 0) {
		sc->dma_failed = false;
		k3spi_dma_init(dev);
	}
	if (sc->dma_busy) {
		sx_xunlock(&sc->lock);
		return (EBUSY);
	}
#endif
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
#ifdef DEV_XDMA
	k3spi_dma_init(dev);
#endif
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
#ifdef DEV_XDMA
	error = k3spi_dma_free(device_get_softc(dev));
	if (error != 0)
		return (error);
#endif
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
