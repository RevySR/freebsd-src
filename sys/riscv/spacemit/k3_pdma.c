/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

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

#define K3_PDMA_DCSR(n) ((n) * sizeof(uint32_t))
#define K3_PDMA_DALGN 0x00a0
#define K3_PDMA_DINT 0x00f0
#define K3_PDMA_DRCMR_BASE 0x0100
#define K3_PDMA_DRCMR_EXT 0x1100
#define K3_PDMA_DRCMR_LIMIT 64U
/* QSPI TX is the last request in the K3 peripheral request map. */
#define K3_PDMA_LAST_REQUEST 85U
#define K3_PDMA_DRCMR_VALID (1U << 7)
#define K3_PDMA_DDADR(n) (0x0200 + ((n) << 4))
#define K3_PDMA_DSADR(n) (0x0204 + ((n) << 4))
#define K3_PDMA_DTADR(n) (0x0208 + ((n) << 4))
#define K3_PDMA_DDADRH(n) (0x0300 + ((n) << 4))
#define K3_PDMA_DSADRH(n) (0x0304 + ((n) << 4))
#define K3_PDMA_DTADRH(n) (0x0308 + ((n) << 4))
#define K3_PDMA_DCSR_RUN (1U << 31)
#define K3_PDMA_DCSR_EORIRQ (1U << 28)
#define K3_PDMA_DCSR_EORSTOP (1U << 26)
#define K3_PDMA_DCSR_LPAE (1U << 21)
#define K3_PDMA_DCSR_EORINTR (1U << 9)
#define K3_PDMA_DCSR_STARTINTR (1U << 1)
#define K3_PDMA_DCSR_STOPSTATE (1U << 3)
#define K3_PDMA_DCSR_ENDINTR (1U << 2)
#define K3_PDMA_DCSR_BUSERR (1U << 0)
#define K3_PDMA_DCSR_DONE (K3_PDMA_DCSR_EORINTR | K3_PDMA_DCSR_ENDINTR | \
    K3_PDMA_DCSR_BUSERR)
#define K3_PDMA_DCSR_ACK (K3_PDMA_DCSR_DONE | K3_PDMA_DCSR_STARTINTR)
#define K3_PDMA_STOP_TIMEOUT_US 1000
#define K3_PDMA_DDADR_STOP 1U
#define K3_PDMA_DCMD_SRC_INC (1U << 31)
#define K3_PDMA_DCMD_DST_INC (1U << 30)
#define K3_PDMA_DCMD_SRC_FLOW (1U << 29)
#define K3_PDMA_DCMD_DST_FLOW (1U << 28)
#define K3_PDMA_DCMD_ENDIRQ (1U << 21)
#define K3_PDMA_DCMD_BURST8 (1U << 16)
#define K3_PDMA_DCMD_BURST16 (2U << 16)
#define K3_PDMA_DCMD_BURST32 (3U << 16)
#define K3_PDMA_DCMD_WIDTH1 (1U << 14)
#define K3_PDMA_DCMD_WIDTH2 (2U << 14)
#define K3_PDMA_DCMD_WIDTH4 (3U << 14)
#define K3_PDMA_DCMD_LENGTH_MASK 0x1fffU
#define K3_PDMA_ALIGNMENT sizeof(uint64_t)
#define K3_PDMA_MAX_CHANNELS 16U
#define K3_PDMA_DESC_BYTES 32U
#define K3_PDMA_CAPACITY (PAGE_SIZE / sizeof(struct k3pdma_desc))

struct k3pdma_desc {
    uint32_t ddadr;
    uint32_t dsadr;
    uint32_t dtadr;
    uint32_t dcmd;
    uint32_t ddadrh;
    uint32_t dsadrh;
    uint32_t dtadrh;
    uint32_t reserved;
} __aligned(K3_PDMA_DESC_BYTES);
CTASSERT(sizeof(struct k3pdma_desc) == K3_PDMA_DESC_BYTES);

struct k3pdma_softc;

struct k3pdma_chan {
    struct k3pdma_softc *sc;
    xdma_channel_t *xchan;
    struct k3pdma_desc *desc;
    bus_addr_t desc_addr;
    bus_dmamap_t map;
    bool loaded;
    u_int index;
    uint32_t *request;
    struct xdma_sglist direct;
    struct xdma_sglist *sg;
    u_int nseg;
    u_int ndesc;
    u_int cursor;
    size_t offset;
    uint32_t bytes;
    uint32_t page_start;
    uint32_t period;
    uint32_t burst;
    bool running;
    bool notifying;
    bool mapped;
};

struct k3pdma_softc {
    device_t dev;
    struct resource *res;
    struct resource *irq;
    void *cookie;
    clk_t clk;
    hwreset_t reset;
    struct mtx lock;
    struct k3pdma_chan *channels;
    u_int channel_count;
    bus_dma_tag_t tag;
    bool clk_on;
    bool reset_deasserted;
    bool detaching;
};

static struct ofw_compat_data k3pdma_compat[] = {
    { "spacemit,k3-pdma", 1 },
    { NULL, 0 }
};

static uint32_t
k3pdma_read(struct k3pdma_softc *sc, bus_size_t offset)
{

    return (bus_read_4(sc->res, offset));
}

static void
k3pdma_write(struct k3pdma_softc *sc, bus_size_t offset, uint32_t value)
{

    bus_write_4(sc->res, offset, value);
}

static bus_size_t
k3pdma_drcmr(uint32_t request)
{

    if (request < K3_PDMA_DRCMR_LIMIT)
        return (K3_PDMA_DRCMR_BASE + request * sizeof(uint32_t));
    return (K3_PDMA_DRCMR_EXT +
        (request - K3_PDMA_DRCMR_LIMIT) * sizeof(uint32_t));
}

static uint32_t
k3pdma_width(uint8_t width)
{

    switch (width) {
    case 1:
        return (K3_PDMA_DCMD_WIDTH1);
    case 2:
        return (K3_PDMA_DCMD_WIDTH2);
    case 4:
        return (K3_PDMA_DCMD_WIDTH4);
    default:
        return (0);
    }
}

static void
k3pdma_map_desc(void *arg, bus_dma_segment_t *segs, int nseg, int error)
{
    struct k3pdma_chan *chan = arg;

    if (error != 0)
        return;
    KASSERT(nseg == 1, ("non-contiguous PDMA descriptor page"));
    chan->desc_addr = segs[0].ds_addr;
    chan->loaded = true;
}

/* Channel allocation runs with the xDMA controller mutex held. */
static int
k3pdma_alloc_desc(struct k3pdma_softc *sc)
{
    struct k3pdma_chan *chan;
    u_int i;
    int error;

    error = bus_dma_tag_create(bus_get_dma_tag(sc->dev),
        K3_PDMA_DESC_BYTES, 0, BUS_SPACE_MAXADDR, BUS_SPACE_MAXADDR,
        NULL, NULL, PAGE_SIZE, 1, PAGE_SIZE, 0, NULL, NULL, &sc->tag);
    if (error != 0)
        return (error);
    for (i = 0; i < sc->channel_count; i++) {
        chan = &sc->channels[i];
        chan->sc = sc;
        chan->index = i;
        error = bus_dmamem_alloc(sc->tag, (void **)&chan->desc,
            BUS_DMA_WAITOK | BUS_DMA_ZERO, &chan->map);
        if (error != 0)
            return (error);
        error = bus_dmamap_load(sc->tag, chan->map, chan->desc, PAGE_SIZE,
            k3pdma_map_desc, chan, BUS_DMA_NOWAIT);
        if (error != 0 || !chan->loaded)
            return (error != 0 ? error : EIO);
    }
    return (0);
}

static int
k3pdma_channel_alloc(device_t dev, xdma_channel_t *xchan)
{
    struct k3pdma_softc *sc = device_get_softc(dev);
    struct k3pdma_chan *chan;
    uint32_t *request = xchan->xdma->data;
    u_int i;

    mtx_lock(&sc->lock);
    if (sc->detaching) {
        mtx_unlock(&sc->lock);
        return (ENXIO);
    }
    /* One request line can only be routed to one channel. */
    if (request != NULL) {
        for (i = 0; i < sc->channel_count; i++) {
            chan = &sc->channels[i];
            if (chan->request != NULL &&
                *chan->request == *request) {
                mtx_unlock(&sc->lock);
                return (EBUSY);
            }
        }
    }
    for (i = 0; i < sc->channel_count; i++) {
        chan = &sc->channels[i];
        if (chan->xchan != NULL ||
            (k3pdma_read(sc, K3_PDMA_DCSR(i)) &
            K3_PDMA_DCSR_RUN) != 0)
            continue;
        chan->xchan = xchan;
        chan->request = request;
        xchan->chan = chan;
        if ((xchan->caps & (XCHAN_CAP_BOUNCE | XCHAN_CAP_IOMMU)) == 0)
            xchan->caps |= XCHAN_CAP_BUSDMA;
        mtx_unlock(&sc->lock);
        return (0);
    }
    mtx_unlock(&sc->lock);
    return (EBUSY);
}

static int
k3pdma_channel_free(device_t dev, xdma_channel_t *xchan)
{
    struct k3pdma_chan *chan = xchan->chan;
    struct k3pdma_softc *sc = chan->sc;
    bus_size_t reg;

    reg = K3_PDMA_DCSR(chan->index);
    mtx_lock(&sc->lock);
    if (chan->sg != NULL || chan->notifying ||
        (k3pdma_read(sc, reg) & K3_PDMA_DCSR_RUN) != 0) {
        mtx_unlock(&sc->lock);
        return (EBUSY);
    }
    chan->request = NULL;
    chan->xchan = NULL;
    xchan->chan = NULL;
    mtx_unlock(&sc->lock);
    return (0);
}

static int
k3pdma_channel_capacity(device_t dev, xdma_channel_t *xchan,
    uint32_t *capacity)
{
    struct k3pdma_chan *chan = xchan->chan;

    mtx_lock(&chan->sc->lock);
    *capacity = chan->sg == NULL ? XDMA_SGLIST_MAXLEN : 0;
    mtx_unlock(&chan->sc->lock);
    return (0);
}

static int
k3pdma_channel_prep_sg(device_t dev, xdma_channel_t *xchan)
{
    struct k3pdma_chan *chan = xchan->chan;
    int error;

    mtx_lock(&chan->sc->lock);
    error = chan->sg != NULL ? EBUSY : 0;
    mtx_unlock(&chan->sc->lock);
    return (error);
}

static int
k3pdma_validate(const struct xdma_sglist *sg, bool has_request)
{
    u_int width;

    if (sg->len == 0 || sg->len > UINT32_MAX)
        return (EINVAL);
    if ((sg->direction != XDMA_DEV_TO_MEM &&
        sg->len - 1 > BUS_SPACE_MAXADDR - sg->src_addr) ||
        (sg->direction != XDMA_MEM_TO_DEV &&
        sg->len - 1 > BUS_SPACE_MAXADDR - sg->dst_addr))
        return (EOVERFLOW);

    switch (sg->direction) {
    case XDMA_MEM_TO_MEM:
        return (0);
    case XDMA_DEV_TO_MEM:
        width = sg->src_width;
        if (k3pdma_width(width) == 0 || sg->src_addr % width != 0)
            return (EINVAL);
        break;
    case XDMA_MEM_TO_DEV:
        width = sg->dst_width;
        if (k3pdma_width(width) == 0 || sg->dst_addr % width != 0)
            return (EINVAL);
        break;
    default:
        return (EOPNOTSUPP);
    }
    if (!has_request || sg->len % width != 0)
        return (EINVAL);
    return (0);
}

static void
k3pdma_link(struct k3pdma_desc *desc, bus_addr_t next)
{

    desc->ddadr = htole32((uint32_t)next);
    desc->ddadrh = htole32(next >> 32);
}

/* Keep the next memory address aligned when splitting a long segment. */
static size_t
k3pdma_block(struct k3pdma_desc *desc, const struct xdma_sglist *sg,
    size_t offset, size_t len, uint32_t burst, bool *unaligned)
{
    bus_addr_t src, dst, mem;
    uint32_t cmd;

    src = sg->src_addr;
    dst = sg->dst_addr;
    if (len > K3_PDMA_DCMD_LENGTH_MASK)
        len = rounddown2(K3_PDMA_DCMD_LENGTH_MASK, K3_PDMA_ALIGNMENT);

    if (sg->direction == XDMA_DEV_TO_MEM) {
        dst += offset;
        mem = dst;
        cmd = K3_PDMA_DCMD_DST_INC | K3_PDMA_DCMD_SRC_FLOW |
            burst | k3pdma_width(sg->src_width);
    } else if (sg->direction == XDMA_MEM_TO_DEV) {
        src += offset;
        mem = src;
        cmd = K3_PDMA_DCMD_SRC_INC | K3_PDMA_DCMD_DST_FLOW |
            burst | k3pdma_width(sg->dst_width);
    } else {
        src += offset;
        dst += offset;
        mem = src | dst;
        cmd = K3_PDMA_DCMD_SRC_INC | K3_PDMA_DCMD_DST_INC |
            K3_PDMA_DCMD_BURST32;
    }
    if ((mem & (K3_PDMA_ALIGNMENT - 1)) != 0)
        *unaligned = true;

    memset(desc, 0, sizeof(*desc));
    desc->dsadr = htole32((uint32_t)src);
    desc->dsadrh = htole32(src >> 32);
    desc->dtadr = htole32((uint32_t)dst);
    desc->dtadrh = htole32(dst >> 32);
    desc->dcmd = htole32(cmd | len);
    return (len);
}

static void
k3pdma_run(struct k3pdma_chan *chan, bool unaligned, bool peripheral)
{
    struct k3pdma_softc *sc = chan->sc;
    uint32_t align, bit;

    mtx_assert(&sc->lock, MA_OWNED);
    k3pdma_write(sc, K3_PDMA_DCSR(chan->index), K3_PDMA_DCSR_ACK);
    bit = 1U << chan->index;
    align = k3pdma_read(sc, K3_PDMA_DALGN);
    k3pdma_write(sc, K3_PDMA_DALGN, unaligned ? align | bit : align & ~bit);
    if (peripheral) {
        chan->mapped = true;
        k3pdma_write(sc, k3pdma_drcmr(*chan->request),
            K3_PDMA_DRCMR_VALID | chan->index);
    }
    chan->running = true;
    bus_dmamap_sync(sc->tag, chan->map, BUS_DMASYNC_PREWRITE);
    k3pdma_write(sc, K3_PDMA_DDADR(chan->index), (uint32_t)chan->desc_addr);
    k3pdma_write(sc, K3_PDMA_DDADRH(chan->index), chan->desc_addr >> 32);
    bus_barrier(sc->res, 0, rman_get_size(sc->res), BUS_SPACE_BARRIER_WRITE);
    k3pdma_write(sc, K3_PDMA_DCSR(chan->index),
        K3_PDMA_DCSR_RUN | K3_PDMA_DCSR_LPAE |
        K3_PDMA_DCSR_EORIRQ | K3_PDMA_DCSR_EORSTOP);
}

static void
k3pdma_start(struct k3pdma_chan *chan)
{
    const struct xdma_sglist *sg;
    struct k3pdma_desc *desc;
    bool unaligned;
    enum xdma_direction dir;
    size_t len;
    u_int i;

    mtx_assert(&chan->sc->lock, MA_OWNED);
    unaligned = false;
    chan->page_start = chan->bytes;
    dir = chan->sg[chan->cursor].direction;
    for (i = 0; i < K3_PDMA_CAPACITY; i++) {
        sg = &chan->sg[chan->cursor];
        desc = &chan->desc[i];
        len = k3pdma_block(desc, sg, chan->offset, sg->len - chan->offset,
            chan->burst, &unaligned);
        chan->offset += len;
        chan->bytes += len;
        if (chan->offset == sg->len) {
            chan->cursor++;
            chan->offset = 0;
        }
        if (chan->cursor == chan->nseg || i == K3_PDMA_CAPACITY - 1 ||
            chan->sg[chan->cursor].direction != dir) {
            desc->ddadr = htole32(K3_PDMA_DDADR_STOP);
            desc->dcmd |= htole32(K3_PDMA_DCMD_ENDIRQ);
            chan->ndesc = i + 1;
            break;
        }
        k3pdma_link(desc, chan->desc_addr + (i + 1) * sizeof(*desc));
    }
    k3pdma_run(chan, unaligned, dir != XDMA_MEM_TO_MEM);
}

/* xDMA consumes one completion per mapped segment, not per descriptor. */
static void
k3pdma_retire(xdma_channel_t *xchan, const struct xdma_sglist *sg,
    u_int nseg, int error, uint32_t bytes)
{
    xdma_transfer_status_t st;
    uint32_t len;
    u_int i;

    st.error = error;
    st.transferred = 0;
    for (i = 0; i < nseg; i++) {
        len = MIN(bytes, sg[i].len);
        bytes -= len;
        st.transferred += len;
        xchan_seg_done(xchan, &st);
        if (sg[i].last) {
            st.transferred = 0;
            if (bytes == 0 && error == 0)
                st.error = ECANCELED;
        }
    }
}

static int
k3pdma_channel_submit_sg(device_t dev, xdma_channel_t *xchan,
    struct xdma_sglist *sg, uint32_t nseg)
{
    struct k3pdma_chan *chan = xchan->chan;
    struct k3pdma_softc *sc = chan->sc;
    uint32_t total;
    u_int i;
    int error;

    if (nseg == 0 || nseg > XDMA_SGLIST_MAXLEN)
        return (EINVAL);
    total = 0;
    for (i = 0; i < nseg; i++) {
        error = k3pdma_validate(&sg[i], chan->request != NULL);
        if (error != 0)
            goto fail;
        if (sg[i].len > UINT32_MAX - total) {
            error = EOVERFLOW;
            goto fail;
        }
        total += sg[i].len;
    }

    mtx_lock(&sc->lock);
    if (chan->sg != NULL) {
        mtx_unlock(&sc->lock);
        return (EBUSY);
    }
    chan->sg = sg;
    chan->burst = K3_PDMA_DCMD_BURST8;
    chan->period = 0;
    chan->nseg = nseg;
    chan->cursor = 0;
    chan->offset = 0;
    chan->bytes = 0;
    k3pdma_start(chan);
    mtx_unlock(&sc->lock);
    return (0);
fail:
    /* xDMA has already mapped and queued the entire batch. */
    k3pdma_retire(xchan, sg, nseg, error, 0);
    return (error);
}

/* Wait for the controller to stop fetching before reusing the list. */
static int
k3pdma_stop(struct k3pdma_chan *chan)
{
    struct k3pdma_softc *sc = chan->sc;
    bus_size_t reg;
    uint32_t dcsr;
    u_int us;

    mtx_assert(&sc->lock, MA_OWNED);
    if (!chan->running)
        return (0);
    reg = K3_PDMA_DCSR(chan->index);
    dcsr = k3pdma_read(sc, reg);
    if ((dcsr & K3_PDMA_DCSR_RUN) != 0)
        k3pdma_write(sc, reg, dcsr & ~K3_PDMA_DCSR_RUN);
    for (us = 0; ; us++) {
        dcsr = k3pdma_read(sc, reg);
        if ((dcsr & K3_PDMA_DCSR_STOPSTATE) != 0 &&
            (dcsr & K3_PDMA_DCSR_RUN) == 0)
            break;
        if (us == K3_PDMA_STOP_TIMEOUT_US)
            return (ETIMEDOUT);
        DELAY(1);
    }
    k3pdma_write(sc, reg, dcsr & K3_PDMA_DCSR_ACK);
    if (chan->mapped) {
        k3pdma_write(sc, k3pdma_drcmr(*chan->request), 0);
        chan->mapped = false;
    }
    bus_dmamap_sync(sc->tag, chan->map, BUS_DMASYNC_POSTWRITE);
    chan->running = false;
    return (0);
}

/* EOR can stop reception part way through a descriptor. */
static int
k3pdma_received(struct k3pdma_chan *chan, uint32_t *bytes)
{
    struct k3pdma_softc *sc = chan->sc;
    const struct k3pdma_desc *desc;
    bus_addr_t pos, start;
    uint32_t len, done;
    u_int i;

    pos = k3pdma_read(sc, K3_PDMA_DTADR(chan->index));
    pos |= (uint64_t)k3pdma_read(sc, K3_PDMA_DTADRH(chan->index)) << 32;
    done = chan->page_start;
    for (i = 0; i < chan->ndesc; i++) {
        desc = &chan->desc[i];
        len = le32toh(desc->dcmd) & K3_PDMA_DCMD_LENGTH_MASK;
        start = ((uint64_t)le32toh(desc->dtadrh) << 32) |
            le32toh(desc->dtadr);
        if ((le32toh(desc->dcmd) & K3_PDMA_DCMD_SRC_FLOW) != 0 &&
            pos >= start && pos - start <= len) {
            *bytes = done + (pos - start);
            return (0);
        }
        done += len;
    }
    return (EIO);
}

/* A period may span several descriptors. Only the final one interrupts. */
static void
k3pdma_cyclic(struct k3pdma_chan *chan)
{
    const struct xdma_sglist *sg = &chan->direct;
    struct k3pdma_desc *desc;
    size_t end, offset, len;
    bool unaligned;

    unaligned = false;
    chan->ndesc = 0;
    offset = 0;
    while (offset < sg->len) {
        end = offset + chan->period;
        while (offset < end) {
            desc = &chan->desc[chan->ndesc++];
            len = k3pdma_block(desc, sg, offset, end - offset,
                chan->burst, &unaligned);
            offset += len;
            if (offset == end)
                desc->dcmd |= htole32(K3_PDMA_DCMD_ENDIRQ);
            if (offset == sg->len)
                k3pdma_link(desc, chan->desc_addr);
            else
                k3pdma_link(desc, chan->desc_addr +
                    chan->ndesc * sizeof(*desc));
        }
    }
    k3pdma_run(chan, unaligned, true);
}

/* Physical xDMA requests contain bus addresses mapped by the consumer. */
static int
k3pdma_channel_request(device_t dev, xdma_channel_t *xchan,
    struct xdma_request *req)
{
    struct k3pdma_chan *chan = xchan->chan;
    struct k3pdma_softc *sc = chan->sc;
    struct xdma_sglist sg;
    size_t blocks;
    uint32_t burst;
    int error;

    if (req->req_type != XR_TYPE_PHYS ||
        (xchan->flags & XCHAN_TYPE_SG) != 0)
        return (EOPNOTSUPP);
    if (req->block_num == 0 || req->block_len == 0 ||
        req->block_num > UINT32_MAX / req->block_len)
        return (EINVAL);
    switch (req->operation) {
    case XDMA_MEMCPY:
        if (req->direction != XDMA_MEM_TO_MEM)
            return (EINVAL);
        burst = K3_PDMA_DCMD_BURST32;
        break;
    case XDMA_CYCLIC:
    case XDMA_FIFO:
        if (req->direction != XDMA_MEM_TO_DEV &&
            req->direction != XDMA_DEV_TO_MEM)
            return (EINVAL);
        switch (req->burst_bytes) {
        case 0:
        case 8:
            burst = K3_PDMA_DCMD_BURST8;
            break;
        case 16:
            burst = K3_PDMA_DCMD_BURST16;
            break;
        case 32:
            burst = K3_PDMA_DCMD_BURST32;
            break;
        default:
            return (EINVAL);
        }
        break;
    default:
        return (EOPNOTSUPP);
    }
    sg = (struct xdma_sglist) {
        .src_addr = req->src_addr,
        .dst_addr = req->dst_addr,
        .src_width = req->src_width,
        .dst_width = req->dst_width,
        .len = req->block_len * req->block_num,
        .direction = req->direction,
    };
    error = k3pdma_validate(&sg, chan->request != NULL);
    if (error != 0)
        return (error);
    if (req->operation == XDMA_CYCLIC) {
        sg.len = req->block_len;
        error = k3pdma_validate(&sg, chan->request != NULL);
        if (error != 0)
            return (error);
        blocks = 1;
        if (sg.len > K3_PDMA_DCMD_LENGTH_MASK)
            blocks += howmany(sg.len - K3_PDMA_DCMD_LENGTH_MASK,
                rounddown2(K3_PDMA_DCMD_LENGTH_MASK, K3_PDMA_ALIGNMENT));
        if (req->block_num > K3_PDMA_CAPACITY / blocks)
            return (EFBIG);
        sg.len *= req->block_num;
    }

    mtx_lock(&sc->lock);
    if (chan->sg != NULL) {
        mtx_unlock(&sc->lock);
        return (EBUSY);
    }
    chan->period = req->operation == XDMA_CYCLIC ? req->block_len : 0;
    chan->burst = burst;
    chan->direct = sg;
    chan->sg = &chan->direct;
    chan->nseg = 1;
    chan->cursor = 0;
    chan->offset = 0;
    chan->bytes = 0;
    mtx_unlock(&sc->lock);
    return (0);
}

static int
k3pdma_channel_control(device_t dev, xdma_channel_t *xchan, int command)
{
    struct k3pdma_chan *chan = xchan->chan;
    struct k3pdma_softc *sc = chan->sc;
    int error;

    mtx_lock(&sc->lock);
    switch (command) {
    case XDMA_CMD_BEGIN:
        error = 0;
        if (chan->sg == NULL)
            error = EINVAL;
        else if (!chan->running) {
            if (chan->period != 0)
                k3pdma_cyclic(chan);
            else
                k3pdma_start(chan);
        }
        break;
    case XDMA_CMD_TERMINATE:
        error = k3pdma_stop(chan);
        if (error == 0 && chan->sg != NULL) {
            if (chan->sg != &chan->direct)
                k3pdma_retire(xchan, chan->sg, chan->nseg,
                    ECANCELED, 0);
            chan->sg = NULL;
        }
        break;
    case XDMA_CMD_PAUSE:
        /* Clearing RUN discards progress within the active descriptor. */
        error = EOPNOTSUPP;
        break;
    default:
        error = EINVAL;
        break;
    }
    mtx_unlock(&sc->lock);
    return (error);
}

static void
k3pdma_notify(struct k3pdma_chan *chan, xdma_transfer_status_t *status)
{

    /* xdma_callback() can submit the next batch synchronously. */
    chan->notifying = true;
    mtx_unlock(&chan->sc->lock);
    xdma_callback(chan->xchan, status);
    mtx_lock(&chan->sc->lock);
    chan->notifying = false;
}

static void
k3pdma_intr(void *arg)
{
    struct k3pdma_softc *sc = arg;
    struct k3pdma_chan *chan;
    xdma_transfer_status_t status;
    uint32_t pending, dcsr;
    u_int i;

    mtx_lock(&sc->lock);
    pending = k3pdma_read(sc, K3_PDMA_DINT);
    for (i = 0; i < sc->channel_count; i++) {
        if ((pending & (1U << i)) == 0)
            continue;
        chan = &sc->channels[i];
        dcsr = k3pdma_read(sc, K3_PDMA_DCSR(i));
        k3pdma_write(sc, K3_PDMA_DCSR(i), dcsr);
        if (!chan->running || (dcsr & K3_PDMA_DCSR_DONE) == 0)
            continue;
        if (chan->period != 0 && (dcsr & K3_PDMA_DCSR_RUN) != 0 &&
            (dcsr & K3_PDMA_DCSR_DONE) == K3_PDMA_DCSR_ENDINTR) {
            status.error = 0;
            status.transferred = chan->period;
            k3pdma_notify(chan, &status);
            continue;
        }
        if (k3pdma_stop(chan) != 0) {
            device_printf(sc->dev, "channel %u did not stop\n", i);
            continue;
        }
        status.error = 0;
        status.transferred = 0;
        if (chan->period != 0 || (dcsr & K3_PDMA_DCSR_BUSERR) != 0)
            status.error = EIO;
        else if ((dcsr & (K3_PDMA_DCSR_EORINTR |
            K3_PDMA_DCSR_ENDINTR)) == K3_PDMA_DCSR_EORINTR)
            status.error = k3pdma_received(chan, &status.transferred);
        else if (chan->cursor < chan->nseg) {
            k3pdma_start(chan);
            continue;
        } else
            status.transferred = chan->bytes;

        if (chan->sg != &chan->direct)
            k3pdma_retire(chan->xchan, chan->sg, chan->nseg,
                status.error, status.transferred);
        chan->sg = NULL;
        k3pdma_notify(chan, &status);
    }
    mtx_unlock(&sc->lock);
}


static int
k3pdma_probe(device_t dev)
{

    if (!ofw_bus_status_okay(dev) ||
        !ofw_bus_search_compatible(dev, k3pdma_compat)->ocd_data)
        return (ENXIO);
    device_set_desc(dev, "SpacemiT K3 PDMA controller");
    return (BUS_PROBE_DEFAULT);
}

static int
k3pdma_ofw_md_data(device_t dev, pcell_t *cells, int ncells, void **ptr)
{
    uint32_t *request;

    if (ncells != 1 || cells[0] > K3_PDMA_LAST_REQUEST)
        return (EINVAL);
    request = malloc(sizeof(*request), M_DEVBUF, M_WAITOK | M_ZERO);
    *request = cells[0];
    *ptr = request;
    return (0);
}

static void k3pdma_release(struct k3pdma_softc *sc);

static int
k3pdma_attach(device_t dev)
{
    struct k3pdma_softc *sc = device_get_softc(dev);
    phandle_t node;
    pcell_t channels, cells;
    int error;

    sc->dev = dev;
    mtx_init(&sc->lock, device_get_nameunit(dev), NULL, MTX_DEF);
    node = ofw_bus_get_node(dev);
    if (OF_getencprop(node, "#dma-cells", &cells, sizeof(cells)) !=
        sizeof(cells) || cells != 1 ||
        OF_getencprop(node, "dma-channels", &channels,
        sizeof(channels)) != sizeof(channels) || channels == 0 ||
        channels > K3_PDMA_MAX_CHANNELS) {
        error = ERANGE;
        goto fail;
    }
    sc->channel_count = channels;
    sc->res = bus_alloc_resource_any(dev, SYS_RES_MEMORY, 0, RF_ACTIVE);
    sc->irq = bus_alloc_resource_any(dev, SYS_RES_IRQ, 0, RF_ACTIVE);
    if (sc->res == NULL || sc->irq == NULL ||
        rman_get_size(sc->res) < k3pdma_drcmr(K3_PDMA_LAST_REQUEST) +
        sizeof(uint32_t)) {
        error = ENXIO;
        goto fail;
    }
    error = clk_get_by_ofw_index(dev, 0, 0, &sc->clk);
    if (error != 0)
        goto fail;
    error = clk_enable(sc->clk);
    if (error != 0)
        goto fail;
    sc->clk_on = true;
    error = hwreset_get_by_ofw_idx(dev, 0, 0, &sc->reset);
    if (error != 0)
        goto fail;
    error = hwreset_deassert(sc->reset);
    if (error != 0)
        goto fail;
    sc->reset_deasserted = true;
    sc->channels = malloc(sizeof(*sc->channels) * sc->channel_count,
        M_XDMA, M_WAITOK | M_ZERO);
    error = k3pdma_alloc_desc(sc);
    if (error != 0)
        goto fail;
    error = bus_setup_intr(dev, sc->irq, INTR_TYPE_MISC | INTR_MPSAFE,
        NULL, k3pdma_intr, sc, &sc->cookie);
    if (error != 0)
        goto fail;
    OF_device_register_xref(OF_xref_from_node(node), dev);
    return (0);
fail:
    k3pdma_release(sc);
    return (error);
}

static void
k3pdma_release(struct k3pdma_softc *sc)
{
    device_t dev = sc->dev;
    struct k3pdma_chan *chan;
    u_int i;

    if (sc->cookie != NULL)
        bus_teardown_intr(dev, sc->irq, sc->cookie);
    if (sc->channels != NULL) {
        for (i = 0; i < sc->channel_count; i++) {
            chan = &sc->channels[i];
            if (chan->loaded)
                bus_dmamap_unload(sc->tag, chan->map);
            if (chan->desc != NULL)
                bus_dmamem_free(sc->tag, chan->desc, chan->map);
        }
        free(sc->channels, M_XDMA);
    }
    if (sc->tag != NULL)
        bus_dma_tag_destroy(sc->tag);
    if (sc->reset != NULL) {
        if (sc->reset_deasserted)
            (void)hwreset_assert(sc->reset);
        hwreset_release(sc->reset);
    }
    if (sc->clk != NULL) {
        if (sc->clk_on)
            (void)clk_disable(sc->clk);
        clk_release(sc->clk);
    }
    if (sc->irq != NULL)
        bus_release_resource(dev, SYS_RES_IRQ, 0, sc->irq);
    if (sc->res != NULL)
        bus_release_resource(dev, SYS_RES_MEMORY, 0, sc->res);
    mtx_destroy(&sc->lock);
}

static int
k3pdma_detach(device_t dev)
{
    struct k3pdma_softc *sc = device_get_softc(dev);
    u_int i;

    mtx_lock(&sc->lock);
    for (i = 0; i < sc->channel_count; i++) {
        if (sc->channels[i].xchan != NULL) {
            mtx_unlock(&sc->lock);
            return (EBUSY);
        }
    }
    sc->detaching = true;
    mtx_unlock(&sc->lock);
    OF_device_register_xref(OF_xref_from_node(ofw_bus_get_node(dev)), NULL);
    k3pdma_release(sc);
    return (0);
}

static device_method_t k3pdma_methods[] = {
    DEVMETHOD(device_probe, k3pdma_probe),
    DEVMETHOD(device_attach, k3pdma_attach),
    DEVMETHOD(device_detach, k3pdma_detach),
    DEVMETHOD(xdma_channel_alloc, k3pdma_channel_alloc),
    DEVMETHOD(xdma_channel_free, k3pdma_channel_free),
    DEVMETHOD(xdma_channel_capacity, k3pdma_channel_capacity),
    DEVMETHOD(xdma_channel_prep_sg, k3pdma_channel_prep_sg),
    DEVMETHOD(xdma_channel_submit_sg, k3pdma_channel_submit_sg),
    DEVMETHOD(xdma_channel_request, k3pdma_channel_request),
    DEVMETHOD(xdma_channel_control, k3pdma_channel_control),
    DEVMETHOD(xdma_ofw_md_data, k3pdma_ofw_md_data),
    DEVMETHOD_END
};

static driver_t k3pdma_driver = {
    "k3pdma", k3pdma_methods, sizeof(struct k3pdma_softc)
};

EARLY_DRIVER_MODULE(k3pdma, simplebus, k3pdma_driver, 0, 0,
    BUS_PASS_INTERRUPT + BUS_PASS_ORDER_LATE);
