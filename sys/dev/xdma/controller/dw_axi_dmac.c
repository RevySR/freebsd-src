/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/*
 * DesignWare AXI DMAC with the eight-channel register layout.
 * The FDT DMA specifier selects a peripheral handshake, not a channel.
 */

#include "opt_platform.h"

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/endian.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>

#include <machine/bus.h>

#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/xdma/xdma.h>

#include "xdma_if.h"

#define	DW_CFG			0x010
#define	 CFG_ENABLE		(1U << 0)
#define	 CFG_INTERRUPT		(1U << 1)
#define	DW_CHEN			0x018
#define	 CH_ENABLE(n)		(1U << (n))
#define	 CH_ENABLE_WE(n)	(1U << (8 + (n)))
#define	 CH_SUSPEND(n)		(1U << (16 + (n)))
#define	 CH_SUSPEND_WE(n)	(1U << (24 + (n)))
#define	DW_CH_BASE(n)		(0x100 * ((n) + 1))
#define	CH_CFG_LO		0x020
#define	 CFG_SRC_LL		(3U << 0)
#define	 CFG_DST_LL		(3U << 2)
#define	CH_CFG_HI		0x024
#define	 CFG_MEM_TO_PER		1U
#define	 CFG_PER_TO_MEM		2U
#define	 CFG_SRC_PER(n)		((n) << 7)
#define	 CFG_DST_PER(n)		((n) << 12)
#define	 CFG_PRIORITY(n)	((n) << 17)
#define	CH_LLP_LO		0x028
#define	CH_LLP_HI		0x02c
#define	CH_STATUS_ENABLE	0x080
#define	CH_STATUS		0x088
#define	CH_SIGNAL_ENABLE	0x090
#define	CH_CLEAR		0x098
#define	 IRQ_DONE		(1U << 1)
#define	 IRQ_TRANSFER_ERRORS	(0x3ffU << 5)
#define	 IRQ_REGISTER_ERRORS	(0x3fU << 16)
#define	 IRQ_SUSPENDED		(1U << 29)
#define	 IRQ_ERRORS		(IRQ_TRANSFER_ERRORS | IRQ_REGISTER_ERRORS)
#define	 IRQ_MASK		(IRQ_DONE | IRQ_ERRORS)

/* Each linked list item occupies one 64-byte hardware slot. */
struct dwaxi_lli {
	uint64_t		src;
	uint64_t		dst;
	uint64_t		block_ts;
	uint64_t		next;
	uint32_t		ctl_lo;
	uint32_t		ctl_hi;
	uint32_t		status[4];
	uint32_t		reserved[2];
};
CTASSERT(sizeof(struct dwaxi_lli) == 64);

#define	CTL_DST_MASTER1		(1U << 2)
#define	CTL_SRC_FIXED		(1U << 4)
#define	CTL_DST_FIXED		(1U << 6)
#define	CTL_SRC_WIDTH(w)	((w) << 8)
#define	CTL_DST_WIDTH(w)	((w) << 11)
#define	CTL_SRC_BURST4		(1U << 14)
#define	CTL_DST_BURST4		(1U << 18)
#define	CTL_ARLEN_EN		(1U << 6)
#define	CTL_ARLEN(n)		(((n) - 1) << 7)
#define	CTL_AWLEN_EN		(1U << 15)
#define	CTL_AWLEN(n)		(((n) - 1) << 16)
#define	CTL_LAST		(1U << 30)
#define	CTL_VALID		(1U << 31)

#define	DW_MAX_CHANNELS		8
#define	DW_MAX_HANDSHAKE	15
#define	DW_MAX_BLOCK		(1U << 21)
#define	DW_MAX_WIDTH		6	/* log2 of 64 bytes per AXI beat */
#define	DW_MAX_BURST		256
#define	DW_STOP_TIMEOUT_US	50000
#define	DW_PAUSE_TIMEOUT_US	40
#define	DW_NLLI			(PAGE_SIZE / sizeof(struct dwaxi_lli))

struct dwaxi_softc;

struct dwaxi_channel {
	struct dwaxi_softc	*sc;
	struct xdma_channel	*xchan;
	u_int			index;
	uint32_t		priority;
	uint32_t		block;
	struct dwaxi_lli	*lli;
	bus_dmamap_t		map;
	bus_addr_t		addr;
	bool			loaded;
	bool			running;
	bool			paused;
	bool			notifying;

	struct xdma_sglist	direct;
	struct xdma_sglist	*sg;
	uint32_t		nseg;
	uint32_t		cursor;
	size_t			offset;
	uint32_t		period;
	uint32_t		periods;
};

struct dwaxi_softc {
	device_t		dev;
	struct mtx		lock;
	struct resource		*regs;
	struct resource		*irq[DW_MAX_CHANNELS];
	void			*cookie[DW_MAX_CHANNELS];
	u_int			nirq;
	clk_t			clks[2];
	u_int			enabled;
	hwreset_t		reset;
	bool			reset_deasserted;
	bool			detaching;
	bus_dma_tag_t		tag;
	uint32_t		nchan;
	uint32_t		masters;
	uint32_t		width;
	uint32_t		burst;
	struct dwaxi_channel	ch[DW_MAX_CHANNELS];
};

static inline uint32_t
dwaxi_read(struct dwaxi_channel *ch, bus_size_t reg)
{

	return (bus_read_4(ch->sc->regs, DW_CH_BASE(ch->index) + reg));
}

static inline void
dwaxi_write(struct dwaxi_channel *ch, bus_size_t reg, uint32_t value)
{

	bus_write_4(ch->sc->regs, DW_CH_BASE(ch->index) + reg, value);
}

static bool
dwaxi_enabled(struct dwaxi_channel *ch)
{

	return ((bus_read_4(ch->sc->regs, DW_CHEN) &
	    CH_ENABLE(ch->index)) != 0);
}

static int
dwaxi_validate(struct dwaxi_channel *ch, const struct xdma_sglist *sg)
{
	bus_addr_t src, dst;
	u_int width;

	src = sg->src_addr;
	dst = sg->dst_addr;
	if (sg->len == 0 || sg->len > UINT32_MAX)
		return (EINVAL);
	if ((sg->direction != XDMA_DEV_TO_MEM &&
	    sg->len - 1 > BUS_SPACE_MAXADDR - src) ||
	    (sg->direction != XDMA_MEM_TO_DEV &&
	    sg->len - 1 > BUS_SPACE_MAXADDR - dst))
		return (EOVERFLOW);

	switch (sg->direction) {
	case XDMA_MEM_TO_MEM:
		return (0);
	case XDMA_DEV_TO_MEM:
		width = sg->src_width;
		break;
	case XDMA_MEM_TO_DEV:
		width = sg->dst_width;
		break;
	default:
		return (EOPNOTSUPP);
	}
	if (ch->xchan->xdma->data == NULL || width == 0 ||
	    !powerof2(width) || width > (1U << ch->sc->width) ||
	    ((src | dst | sg->len) & (width - 1)) != 0)
		return (EINVAL);
	return (0);
}

/* BLOCK_TS counts source transfers minus one, not bytes. */
static size_t
dwaxi_block(struct dwaxi_channel *ch, struct dwaxi_lli *lli,
    const struct xdma_sglist *sg, size_t offset)
{
	struct dwaxi_softc *sc;
	bus_addr_t src, dst;
	size_t bytes, len;
	uint32_t ctl, width;

	sc = ch->sc;
	src = sg->src_addr;
	dst = sg->dst_addr;
	len = sg->len - offset;
	ctl = CTL_SRC_BURST4 | CTL_DST_BURST4;
	if (sg->direction == XDMA_MEM_TO_DEV) {
		src += offset;
		width = ffs(sg->dst_width) - 1;
		ctl |= CTL_DST_FIXED;
	} else if (sg->direction == XDMA_DEV_TO_MEM) {
		dst += offset;
		width = ffs(sg->src_width) - 1;
		ctl |= CTL_SRC_FIXED;
	} else {
		src += offset;
		dst += offset;
		width = ffsll(src | dst | len | (1U << sc->width)) - 1;
		if (sc->masters > 1)
			ctl |= CTL_DST_MASTER1;
	}
	bytes = MIN(len, (size_t)ch->block << width);
	memset(lli, 0, sizeof(*lli));
	lli->src = htole64(src);
	lli->dst = htole64(dst);
	lli->block_ts = htole64((bytes >> width) - 1);
	lli->ctl_lo = htole32(ctl | CTL_SRC_WIDTH(width) |
	    CTL_DST_WIDTH(width));
	lli->ctl_hi = htole32(CTL_VALID | sc->burst);
	return (bytes);
}

/* A page of descriptors can be reused once the channel has gone idle. */
static void
dwaxi_start(struct dwaxi_channel *ch)
{
	struct dwaxi_softc *sc;
	struct dwaxi_lli *lli;
	const struct xdma_sglist *sg;
	enum xdma_direction dir;
	uint32_t cfg, *request;
	u_int i;

	sc = ch->sc;
	mtx_assert(&sc->lock, MA_OWNED);
	KASSERT(!ch->running && ch->sg != NULL, ("invalid DMA state"));

	cfg = CFG_PRIORITY(ch->priority);
	request = ch->xchan->xdma->data;
	dir = ch->sg[ch->cursor].direction;
	if (dir == XDMA_MEM_TO_DEV)
		cfg |= CFG_MEM_TO_PER | CFG_DST_PER(*request);
	else if (dir == XDMA_DEV_TO_MEM)
		cfg |= CFG_PER_TO_MEM | CFG_SRC_PER(*request);

	for (i = 0; i < DW_NLLI; i++) {
		lli = &ch->lli[i];
		sg = &ch->sg[ch->cursor];
		ch->offset += dwaxi_block(ch, lli, sg, ch->offset);
		if (ch->offset == sg->len) {
			ch->cursor++;
			ch->offset = 0;
		}
		/* The direction and handshake are per channel, not per LLI. */
		if (ch->cursor == ch->nseg || i == DW_NLLI - 1 ||
		    ch->sg[ch->cursor].direction != dir) {
			lli->ctl_hi |= htole32(CTL_LAST);
			break;
		}
		lli->next = htole64(ch->addr + (i + 1) * sizeof(*lli));
	}
	bus_dmamap_sync(sc->tag, ch->map,
	    BUS_DMASYNC_PREWRITE | BUS_DMASYNC_PREREAD);
	dwaxi_write(ch, CH_CFG_LO, CFG_SRC_LL | CFG_DST_LL);
	dwaxi_write(ch, CH_CFG_HI, cfg);
	dwaxi_write(ch, CH_LLP_LO, (uint32_t)ch->addr);
	dwaxi_write(ch, CH_LLP_HI, (uint64_t)ch->addr >> 32);
	dwaxi_write(ch, CH_CLEAR, UINT32_MAX);
	dwaxi_write(ch, CH_STATUS_ENABLE, IRQ_MASK | IRQ_SUSPENDED);
	dwaxi_write(ch, CH_SIGNAL_ENABLE, IRQ_MASK);
	ch->running = true;
	bus_barrier(sc->regs, 0, rman_get_size(sc->regs),
	    BUS_SPACE_BARRIER_WRITE);
	bus_write_4(sc->regs, DW_CHEN,
	    CH_ENABLE_WE(ch->index) | CH_ENABLE(ch->index));
}

/* Do not return a buffer to the caller while DMA may still access it. */
static int
dwaxi_stop(struct dwaxi_channel *ch)
{
	struct dwaxi_softc *sc;
	u_int us;

	sc = ch->sc;
	mtx_assert(&sc->lock, MA_OWNED);
	if (!ch->running)
		return (0);
	if (dwaxi_enabled(ch) || ch->paused) {
		bus_write_4(sc->regs, DW_CHEN,
		    CH_ENABLE_WE(ch->index) | CH_SUSPEND_WE(ch->index));
		for (us = 0; dwaxi_enabled(ch); us++) {
			if (us == DW_STOP_TIMEOUT_US)
				return (ETIMEDOUT);
			DELAY(1);
		}
	}
	dwaxi_write(ch, CH_SIGNAL_ENABLE, 0);
	dwaxi_write(ch, CH_STATUS_ENABLE, 0);
	dwaxi_write(ch, CH_CLEAR, UINT32_MAX);
	bus_dmamap_sync(sc->tag, ch->map,
	    BUS_DMASYNC_POSTWRITE | BUS_DMASYNC_POSTREAD);
	ch->running = false;
	ch->paused = false;
	return (0);
}

static int
dwaxi_pause(struct dwaxi_channel *ch)
{
	u_int us;

	if (!ch->running)
		return (EINVAL);
	if (ch->paused)
		return (0);
	dwaxi_write(ch, CH_CLEAR, IRQ_SUSPENDED);
	bus_write_4(ch->sc->regs, DW_CHEN,
	    CH_SUSPEND_WE(ch->index) | CH_SUSPEND(ch->index));
	for (us = 0; us < DW_PAUSE_TIMEOUT_US; us++) {
		if ((dwaxi_read(ch, CH_STATUS) & IRQ_SUSPENDED) != 0) {
			dwaxi_write(ch, CH_CLEAR, IRQ_SUSPENDED);
			ch->paused = true;
			return (0);
		}
		DELAY(1);
	}
	bus_write_4(ch->sc->regs, DW_CHEN, CH_SUSPEND_WE(ch->index));
	return (ETIMEDOUT);
}

/*
 * xDMA retires a request on its last mapped segment.  A segment may span
 * several hardware blocks, but must only be returned once.
 */
static uint32_t
dwaxi_sg_done(xdma_channel_t *xchan, struct xdma_sglist *sg,
    uint32_t nseg, int error)
{
	struct xdma_transfer_status status;
	uint32_t i, total;

	status.error = error;
	status.transferred = total = 0;
	for (i = 0; i < nseg; i++) {
		if (error == 0) {
			status.transferred += sg[i].len;
			total += sg[i].len;
		}
		xchan_seg_done(xchan, &status);
		if (sg[i].last)
			status.transferred = 0;
	}
	return (total);
}

static void
dwaxi_complete(struct dwaxi_channel *ch, int error)
{
	struct xdma_transfer_status status;
	struct xdma_sglist *sg;
	bus_addr_t *addr;

	sg = ch->sg;
	if (error == 0 && ch->cursor < ch->nseg) {
		dwaxi_start(ch);
		return;
	}
	status.error = error;
	if (sg != &ch->direct)
		status.transferred = dwaxi_sg_done(ch->xchan, sg, ch->nseg,
		    error);
	else
		status.transferred = error == 0 ? sg->len : 0;
	if (error == 0 && ch->periods != 0) {
		/* Advance the memory end only, wrapping at the last period. */
		addr = sg->direction == XDMA_DEV_TO_MEM ?
		    &sg->dst_addr : &sg->src_addr;
		if (++ch->period == ch->periods) {
			*addr -= (ch->periods - 1) * sg->len;
			ch->period = 0;
		} else
			*addr += sg->len;
		ch->cursor = 0;
		dwaxi_start(ch);
	} else
		ch->sg = NULL;

	/* A completion handler can submit another request on this channel. */
	ch->notifying = true;
	mtx_unlock(&ch->sc->lock);
	xdma_callback(ch->xchan, &status);
	mtx_lock(&ch->sc->lock);
	ch->notifying = false;
}

static void
dwaxi_intr(void *arg)
{
	struct dwaxi_softc *sc;
	struct dwaxi_channel *ch, *first;
	uint32_t stat;
	u_int i, end;
	int error;

	first = arg;
	sc = first->sc;
	end = sc->nirq == 1 ? sc->nchan : first->index + 1;
	mtx_lock(&sc->lock);
	for (i = first->index; i < end; i++) {
		ch = &sc->ch[i];
		stat = dwaxi_read(ch, CH_STATUS) & IRQ_MASK;
		if (stat == 0)
			continue;
		dwaxi_write(ch, CH_CLEAR, stat);
		if (!ch->running)
			continue;
		error = (stat & IRQ_ERRORS) != 0 ? EIO : 0;
		if (dwaxi_stop(ch) != 0) {
			device_printf(sc->dev, "channel %u did not stop\n", i);
			continue;
		}
		dwaxi_complete(ch, error);
	}
	mtx_unlock(&sc->lock);
}

static int
dwaxi_ofw_md_data(device_t dev, pcell_t *cells, int ncells, void **data)
{
	uint32_t *request;

	if (ncells != 1 || cells[0] > DW_MAX_HANDSHAKE)
		return (EINVAL);
	request = malloc(sizeof(*request), M_DEVBUF, M_WAITOK);
	*request = cells[0];
	*data = request;
	return (0);
}

static int
dwaxi_channel_alloc(device_t dev, xdma_channel_t *xchan)
{
	struct dwaxi_softc *sc;
	struct dwaxi_channel *ch;
	u_int i;

	sc = device_get_softc(dev);
	mtx_lock(&sc->lock);
	if (sc->detaching) {
		mtx_unlock(&sc->lock);
		return (ENXIO);
	}
	for (i = 0; i < sc->nchan; i++) {
		ch = &sc->ch[i];
		if (ch->xchan != NULL || dwaxi_enabled(ch))
			continue;
		ch->xchan = xchan;
		xchan->chan = ch;
		if ((xchan->caps & (XCHAN_CAP_BOUNCE | XCHAN_CAP_IOMMU)) == 0)
			xchan->caps |= XCHAN_CAP_BUSDMA;
		mtx_unlock(&sc->lock);
		return (0);
	}
	mtx_unlock(&sc->lock);
	return (EBUSY);
}

static int
dwaxi_channel_free(device_t dev, xdma_channel_t *xchan)
{
	struct dwaxi_channel *ch;
	struct dwaxi_softc *sc;

	sc = device_get_softc(dev);
	ch = xchan->chan;
	mtx_lock(&sc->lock);
	if (ch->notifying || ch->sg != NULL || dwaxi_enabled(ch)) {
		mtx_unlock(&sc->lock);
		return (EBUSY);
	}
	ch->xchan = NULL;
	xchan->chan = NULL;
	mtx_unlock(&sc->lock);
	return (0);
}

/* Physical requests use bus addresses already mapped by the consumer. */
static int
dwaxi_channel_request(device_t dev, xdma_channel_t *xchan,
    struct xdma_request *req)
{
	struct dwaxi_softc *sc;
	struct dwaxi_channel *ch;
	struct xdma_sglist sg;
	int error;

	if (req->req_type != XR_TYPE_PHYS ||
	    (xchan->flags & XCHAN_TYPE_SG) != 0)
		return (EOPNOTSUPP);
	if (req->block_len == 0 || req->block_num == 0 ||
	    req->block_num > UINT32_MAX / req->block_len)
		return (EINVAL);
	switch (req->operation) {
	case XDMA_MEMCPY:
		if (req->direction != XDMA_MEM_TO_MEM)
			return (EINVAL);
		break;
	case XDMA_FIFO:
	case XDMA_CYCLIC:
		if (req->direction != XDMA_MEM_TO_DEV &&
		    req->direction != XDMA_DEV_TO_MEM)
			return (EINVAL);
		break;
	default:
		return (EOPNOTSUPP);
	}

	sc = device_get_softc(dev);
	ch = xchan->chan;
	sg = (struct xdma_sglist) {
		.src_addr = req->src_addr,
		.dst_addr = req->dst_addr,
		.src_width = req->src_width,
		.dst_width = req->dst_width,
		.len = req->block_num * req->block_len,
		.direction = req->direction,
	};
	error = dwaxi_validate(ch, &sg);
	if (error != 0)
		return (error);
	if (req->operation == XDMA_CYCLIC) {
		sg.len = req->block_len;
		error = dwaxi_validate(ch, &sg);
		if (error != 0)
			return (error);
	}
	mtx_lock(&sc->lock);
	if (ch->sg != NULL) {
		mtx_unlock(&sc->lock);
		return (EBUSY);
	}
	ch->direct = sg;
	ch->sg = &ch->direct;
	ch->nseg = 1;
	ch->cursor = 0;
	ch->offset = 0;
	ch->period = 0;
	ch->periods = req->operation == XDMA_CYCLIC ? req->block_num : 0;
	mtx_unlock(&sc->lock);
	return (0);
}

static int
dwaxi_channel_prep_sg(device_t dev, xdma_channel_t *xchan)
{
	struct dwaxi_channel *ch;
	int error;

	ch = xchan->chan;
	mtx_lock(&ch->sc->lock);
	error = ch->sg == NULL ? 0 : EBUSY;
	mtx_unlock(&ch->sc->lock);
	return (error);
}

static int
dwaxi_channel_capacity(device_t dev, xdma_channel_t *xchan, uint32_t *capacity)
{
	struct dwaxi_channel *ch;

	ch = xchan->chan;
	mtx_lock(&ch->sc->lock);
	/* Keep xDMA from reusing its list until the entire batch is done. */
	*capacity = ch->sg == NULL ? XDMA_SGLIST_MAXLEN : 0;
	mtx_unlock(&ch->sc->lock);
	return (0);
}

static int
dwaxi_channel_submit_sg(device_t dev, xdma_channel_t *xchan,
    struct xdma_sglist *sg, uint32_t nseg)
{
	struct dwaxi_channel *ch;
	uint32_t i, total;
	int error;

	ch = xchan->chan;
	if (nseg == 0 || nseg > XDMA_SGLIST_MAXLEN)
		return (EINVAL);
	total = 0;
	for (i = 0; i < nseg; i++) {
		error = dwaxi_validate(ch, &sg[i]);
		if (error != 0)
			goto fail;
		if (sg[i].len > UINT32_MAX - total) {
			error = EOVERFLOW;
			goto fail;
		}
		total += sg[i].len;
	}
	mtx_lock(&ch->sc->lock);
	if (ch->sg != NULL) {
		mtx_unlock(&ch->sc->lock);
		return (EBUSY);
	}
	ch->sg = sg;
	ch->nseg = nseg;
	ch->cursor = 0;
	ch->offset = 0;
	ch->periods = 0;
	dwaxi_start(ch);
	mtx_unlock(&ch->sc->lock);
	return (0);
fail:
	/* The framework has already put these requests on its active queue. */
	dwaxi_sg_done(xchan, sg, nseg, error);
	return (error);
}

static int
dwaxi_channel_control(device_t dev, xdma_channel_t *xchan, int cmd)
{
	struct dwaxi_softc *sc;
	struct dwaxi_channel *ch;
	int error;

	sc = device_get_softc(dev);
	ch = xchan->chan;
	mtx_lock(&sc->lock);
	error = 0;
	switch (cmd) {
	case XDMA_CMD_BEGIN:
		if (ch->sg == NULL)
			error = EINVAL;
		else if (ch->paused) {
			bus_write_4(sc->regs, DW_CHEN,
			    CH_SUSPEND_WE(ch->index));
			ch->paused = false;
		} else if (!ch->running)
			dwaxi_start(ch);
		break;
	case XDMA_CMD_PAUSE:
		error = dwaxi_pause(ch);
		break;
	case XDMA_CMD_TERMINATE:
		error = dwaxi_stop(ch);
		if (error == 0 && ch->sg != NULL) {
			if (ch->sg != &ch->direct)
				dwaxi_sg_done(xchan, ch->sg, ch->nseg,
				    ECANCELED);
			ch->sg = NULL;
		}
		break;
	default:
		error = EINVAL;
	}
	mtx_unlock(&sc->lock);
	return (error);
}

static int
dwaxi_parse(struct dwaxi_softc *sc, phandle_t node)
{
	pcell_t priority[DW_MAX_CHANNELS], blocks[DW_MAX_CHANNELS], val;
	u_int i, len;

	if (OF_getencprop(node, "#dma-cells", &val, sizeof(val)) !=
	    sizeof(val) || val != 1)
		return (EINVAL);
	if (OF_getencprop(node, "dma-channels", &val, sizeof(val)) !=
	    sizeof(val) || val == 0 || val > DW_MAX_CHANNELS)
		return (EINVAL);
	sc->nchan = val;
	if (OF_getencprop(node, "snps,dma-masters", &val, sizeof(val)) !=
	    sizeof(val) || (val != 1 && val != 2))
		return (EINVAL);
	sc->masters = val;
	if (OF_getencprop(node, "snps,data-width", &val, sizeof(val)) !=
	    sizeof(val) || val > DW_MAX_WIDTH)
		return (EINVAL);
	sc->width = val;
	if (OF_hasprop(node, "snps,axi-max-burst-len")) {
		if (OF_getencprop(node, "snps,axi-max-burst-len", &val,
		    sizeof(val)) != sizeof(val) || val == 0 ||
		    val > DW_MAX_BURST)
			return (EINVAL);
		sc->burst = CTL_ARLEN_EN | CTL_ARLEN(val) |
		    CTL_AWLEN_EN | CTL_AWLEN(val);
	}
	len = sc->nchan * sizeof(pcell_t);
	if (OF_getencprop(node, "snps,priority", priority,
	    sizeof(priority)) != len ||
	    OF_getencprop(node, "snps,block-size", blocks,
	    sizeof(blocks)) != len)
		return (EINVAL);
	for (i = 0; i < sc->nchan; i++) {
		if (priority[i] >= sc->nchan || blocks[i] == 0 ||
		    blocks[i] > DW_MAX_BLOCK)
			return (EINVAL);
		sc->ch[i].sc = sc;
		sc->ch[i].index = i;
		sc->ch[i].priority = priority[i];
		sc->ch[i].block = blocks[i];
	}
	return (0);
}

static void
dwaxi_map(void *arg, bus_dma_segment_t *segs, int nseg, int error)
{
	struct dwaxi_channel *ch;

	ch = arg;
	if (error == 0) {
		KASSERT(nseg == 1, ("non-contiguous descriptor page"));
		ch->addr = segs[0].ds_addr;
		ch->loaded = true;
	}
}

static int
dwaxi_alloc_desc(struct dwaxi_softc *sc)
{
	struct dwaxi_channel *ch;
	u_int i;
	int error;

	error = bus_dma_tag_create(bus_get_dma_tag(sc->dev),
	    sizeof(struct dwaxi_lli), 0, BUS_SPACE_MAXADDR, BUS_SPACE_MAXADDR,
	    NULL, NULL, PAGE_SIZE, 1, PAGE_SIZE, 0, NULL, NULL, &sc->tag);
	if (error != 0)
		return (error);
	for (i = 0; i < sc->nchan; i++) {
		ch = &sc->ch[i];
		error = bus_dmamem_alloc(sc->tag, (void **)&ch->lli,
		    BUS_DMA_WAITOK | BUS_DMA_ZERO, &ch->map);
		if (error != 0)
			return (error);
		error = bus_dmamap_load(sc->tag, ch->map, ch->lli, PAGE_SIZE,
		    dwaxi_map, ch, BUS_DMA_NOWAIT);
		if (error != 0 || !ch->loaded)
			return (error != 0 ? error : EIO);
	}
	return (0);
}

static void
dwaxi_release(struct dwaxi_softc *sc)
{
	struct dwaxi_channel *ch;
	device_t dev;
	u_int i;

	dev = sc->dev;
	for (i = 0; i < sc->nchan; i++) {
		if (sc->cookie[i] != NULL)
			bus_teardown_intr(dev, sc->irq[i], sc->cookie[i]);
		if (sc->irq[i] != NULL)
			bus_release_resource(dev, SYS_RES_IRQ, i, sc->irq[i]);
	}
	for (i = 0; i < sc->nchan; i++) {
		ch = &sc->ch[i];
		if (ch->loaded)
			bus_dmamap_unload(sc->tag, ch->map);
		if (ch->lli != NULL)
			bus_dmamem_free(sc->tag, ch->lli, ch->map);
	}
	if (sc->tag != NULL)
		bus_dma_tag_destroy(sc->tag);
	if (sc->reset != NULL) {
		if (sc->reset_deasserted)
			(void)hwreset_assert(sc->reset);
		hwreset_release(sc->reset);
	}
	while (sc->enabled != 0)
		(void)clk_disable(sc->clks[--sc->enabled]);
	for (i = 0; i < nitems(sc->clks); i++)
		if (sc->clks[i] != NULL)
			clk_release(sc->clks[i]);
	if (sc->regs != NULL)
		bus_release_resource(dev, SYS_RES_MEMORY, 0, sc->regs);
	mtx_destroy(&sc->lock);
}

static int
dwaxi_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "snps,axi-dma-1.01a"))
		return (ENXIO);
	device_set_desc(dev, "Synopsys DesignWare AXI DMA controller");
	return (BUS_PROBE_DEFAULT);
}

static int
dwaxi_attach(device_t dev)
{
	static const char *const names[] = { "core-clk", "cfgr-clk" };
	struct dwaxi_softc *sc;
	struct dwaxi_channel *ch;
	phandle_t node;
	u_int i;
	int error, rid;

	sc = device_get_softc(dev);
	sc->dev = dev;
	node = ofw_bus_get_node(dev);
	error = dwaxi_parse(sc, node);
	if (error != 0)
		return (error);

	mtx_init(&sc->lock, device_get_nameunit(dev), NULL, MTX_DEF);
	rid = 0;
	sc->regs = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (sc->regs == NULL || rman_get_size(sc->regs) <
	    DW_CH_BASE(sc->nchan - 1) + CH_CLEAR + sizeof(uint32_t)) {
		error = ENXIO;
		goto fail;
	}
	for (i = 0; i < nitems(names); i++) {
		error = clk_get_by_ofw_name(dev, node, names[i], &sc->clks[i]);
		if (error != 0)
			goto fail;
		error = clk_enable(sc->clks[i]);
		if (error != 0)
			goto fail;
		sc->enabled++;
	}
	if (OF_hasprop(node, "resets")) {
		error = hwreset_get_by_ofw_idx(dev, node, 0, &sc->reset);
		if (error != 0)
			goto fail;
		error = hwreset_deassert(sc->reset);
		if (error != 0)
			goto fail;
		sc->reset_deasserted = true;
	}

	/* Do not take over channels that firmware is still using. */
	for (i = 0; i < sc->nchan; i++) {
		if (dwaxi_enabled(&sc->ch[i])) {
			error = EBUSY;
			goto fail;
		}
	}
	error = dwaxi_alloc_desc(sc);
	if (error != 0)
		goto fail;
	for (i = 0; i < sc->nchan; i++) {
		ch = &sc->ch[i];
		dwaxi_write(ch, CH_SIGNAL_ENABLE, 0);
		dwaxi_write(ch, CH_STATUS_ENABLE, 0);
		dwaxi_write(ch, CH_CLEAR, UINT32_MAX);
	}

	/* A synthesis option selects a combined IRQ or one per channel. */
	sc->nirq = bus_get_resource_count(dev, SYS_RES_IRQ, 1) != 0 ?
	    sc->nchan : 1;
	for (i = 0; i < sc->nirq; i++) {
		rid = i;
		sc->irq[i] = bus_alloc_resource_any(dev, SYS_RES_IRQ, &rid,
		    RF_ACTIVE);
		if (sc->irq[i] == NULL) {
			error = ENXIO;
			goto fail;
		}
		error = bus_setup_intr(dev, sc->irq[i],
		    INTR_TYPE_MISC | INTR_MPSAFE, NULL, dwaxi_intr,
		    &sc->ch[i], &sc->cookie[i]);
		if (error != 0)
			goto fail;
	}
	bus_write_4(sc->regs, DW_CFG, CFG_ENABLE | CFG_INTERRUPT);
	OF_device_register_xref(OF_xref_from_node(node), dev);
	return (0);
fail:
	dwaxi_release(sc);
	return (error);
}

static int
dwaxi_detach(device_t dev)
{
	struct dwaxi_softc *sc;
	u_int i;

	sc = device_get_softc(dev);
	mtx_lock(&sc->lock);
	for (i = 0; i < sc->nchan; i++) {
		if (sc->ch[i].xchan != NULL || dwaxi_enabled(&sc->ch[i])) {
			mtx_unlock(&sc->lock);
			return (EBUSY);
		}
	}
	sc->detaching = true;
	bus_write_4(sc->regs, DW_CFG, 0);
	mtx_unlock(&sc->lock);
	OF_device_register_xref(OF_xref_from_node(ofw_bus_get_node(dev)), NULL);
	dwaxi_release(sc);
	return (0);
}

static device_method_t dwaxi_methods[] = {
	DEVMETHOD(device_probe,			dwaxi_probe),
	DEVMETHOD(device_attach,		dwaxi_attach),
	DEVMETHOD(device_detach,		dwaxi_detach),
	DEVMETHOD(xdma_ofw_md_data,		dwaxi_ofw_md_data),
	DEVMETHOD(xdma_channel_alloc,		dwaxi_channel_alloc),
	DEVMETHOD(xdma_channel_free,		dwaxi_channel_free),
	DEVMETHOD(xdma_channel_request,		dwaxi_channel_request),
	DEVMETHOD(xdma_channel_prep_sg,		dwaxi_channel_prep_sg),
	DEVMETHOD(xdma_channel_capacity,	dwaxi_channel_capacity),
	DEVMETHOD(xdma_channel_submit_sg,	dwaxi_channel_submit_sg),
	DEVMETHOD(xdma_channel_control,		dwaxi_channel_control),
	DEVMETHOD_END
};

static driver_t dwaxi_driver = {
	"dwaxi", dwaxi_methods, sizeof(struct dwaxi_softc)
};
DRIVER_MODULE(dwaxi, simplebus, dwaxi_driver, 0, 0);
