/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/* SpacemiT K1 Ethernet MAC. The DMA engine uses 32-bit bus addresses. */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/callout.h>
#include <sys/gpio.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/mbuf.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>
#include <sys/socket.h>
#include <sys/sockio.h>

#include <machine/bus.h>
#include <machine/atomic.h>

#include <net/bpf.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <net/if_dl.h>
#include <net/if_var.h>
#include <net/if_media.h>
#include <net/if_types.h>

#include <dev/clk/clk.h>
#include <dev/fdt/fdt_pinctrl.h>
#include <dev/gpio/gpiobusvar.h>
#include <dev/hwreset/hwreset.h>
#include <dev/mii/mii.h>
#include <dev/mii/miivar.h>
#include <dev/mii/mii_fdt.h>
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/syscon/syscon.h>

#include "miibus_if.h"
#include "syscon_if.h"

#define	APMU_EMAC0		0x3e4
#define	APMU_EMAC1		0x3ec
#define	APMU_RGMII		(1U << 2)
#define	APMU_REF_CLK_SEL	(1U << 3)
#define	APMU_TX_CLK_SEL		(1U << 8)
#define	APMU_AXI_SINGLE_ID	(1U << 13)
#define	APMU_DLINE		0x04
#define	 DLINE_ENABLE		(1U << 0)
#define	 DLINE_STEP		(3U << 4)
#define	 DLINE_CODE		(0xffU << 8)
#define	 DLINE_TX_SHIFT		16
#define	 DLINE_UNIT_FS		15600

#define	DMA_CFG			0x000
#define	 DMA_RESET		(1U << 0)
#define	 DMA_BURST_16		(1U << 5)
#define	 DMA_STRICT		(1U << 17)
#define	 DMA_WIDTH_64		(1U << 18)
#define	DMA_CTRL		0x004
#define	 DMA_TX			(1U << 0)
#define	 DMA_RX			(1U << 1)
#define	DMA_STATUS		0x008
#define	 IRQ_TX			(1U << 0)
#define	 IRQ_RX			(1U << 4)
#define	 IRQ_RX_EMPTY		(1U << 5)
#define	 IRQ_RX_MISSED		(1U << 7)
#define	 DMA_IRQS		(IRQ_TX | IRQ_RX | IRQ_RX_EMPTY | IRQ_RX_MISSED)
#define	DMA_INT_EN		0x00c
#define	DMA_AUTO_POLL		0x010
#define	DMA_TX_POLL		0x014
#define	DMA_RX_POLL		0x018
#define	DMA_TX_BASE		0x01c
#define	DMA_RX_BASE		0x020
#define	DMA_RX_MITIGATION	0x02c
#define	 RX_MITIGATION_EN	(1U << 31)
#define	 RX_TIMEOUT_SHIFT	8
#define	 RX_COALESCE_FRAMES	64
#define	 RX_COALESCE_US		600
#define	 RX_TICKS_PER_US	312
#define	MAC_CTRL		0x100
#define	 MAC_100		(1U << 0)
#define	 MAC_1000		(1U << 1)
#define	 MAC_FULL_DUPLEX	(1U << 2)
#define	MAC_TX			0x104
#define	 TX_ENABLE		(1U << 0)
#define	 TX_RETRY		(1U << 3)
#define	MAC_RX			0x108
#define	 RX_ENABLE		(1U << 0)
#define	 RX_STORE_FORWARD	(1U << 3)
#define	MAC_MAX_FRAME		0x10c
#define	MAC_TX_JABBER		0x110
#define	MAC_RX_JABBER		0x114
#define	MAC_FILTER		0x118
#define	 FILTER_ADDR1		(1U << 0)
#define	 FILTER_PROMISC		(1U << 8)
#define	MAC_ADDR1		0x120
#define	MAC_HASH		0x150
#define	MAC_HASH_WORDS		4
#define	MAC_MDIO		0x1a0
#define	 MDIO_REG_SHIFT		5
#define	 MDIO_READ		(1U << 10)
#define	 MDIO_START		(1U << 15)
#define	MAC_MDIO_DATA		0x1a4
#define	MAC_TX_ALMOST_FULL	0x1c0
#define	 TX_FIFO_LIMIT		0x1f8
#define	MAC_TX_THRESH		0x1c4
#define	MAC_RX_THRESH		0x1c8
#define	 RX_START_BYTES		12
#define	MAC_INT_EN		0x1e4

struct k1_desc {
	uint32_t status;
	uint32_t control;
	uint32_t addr;
	uint32_t addr2;
};

#define	DESC_OWN		(1U << 31)
#define	DESC_END		(1U << 26)
#define	DESC_FIRST		(1U << 29)
#define	DESC_LAST		(1U << 30)
#define	TX_INTERRUPT		(1U << 31)
#define	RX_LENGTH		0x3fffU
#define	RX_ALIGN_ERR		(1U << 14)
#define	RX_RUNT			(1U << 15)
#define	RX_BAD_FRAME		(0xfU << 20)

#define	K1_RING_COUNT		128
#define	K1_RING_SIZE		(K1_RING_COUNT * sizeof(struct k1_desc))
#define	K1_NEXT(i)		(((i) + 1) % K1_RING_COUNT)
#define	K1_FRAME_SIZE		(ETHER_MAX_LEN + ETHER_VLAN_ENCAP_LEN)
#define	K1_MDIO_POLL_US		100
#define	K1_MDIO_TIMEOUT_US	10000
#define	K1_DMA_RESET_US		10000

struct k1_buf {
	void			*buf;
	bus_dmamap_t		map;
	bus_addr_t		addr;
};

struct k1_ring {
	struct k1_buf		mem;
	struct k1_buf		data[K1_RING_COUNT];
	u_int			head;
	u_int			tail;
};

struct k1mac_softc {
	device_t		dev;
	device_t		miibus;
	if_t			ifp;
	struct resource		*regs;
	struct resource		*irq;
	void			*cookie;
	struct mtx		lock;
	struct callout		tick;
	clk_t			clk;
	hwreset_t		reset;
	gpio_pin_t		phy_reset;
	bus_dma_tag_t		desc_tag;
	bus_dma_tag_t		buf_tag;
	struct k1_ring		tx;
	struct k1_ring		rx;
	bool			link;
	bool			attached;
};

#define	RD(sc, off)	bus_read_4((sc)->regs, (off))
#define	WR(sc, off, v)	bus_write_4((sc)->regs, (off), (v))
#define	RUNNING(sc)	((if_getdrvflags((sc)->ifp) & IFF_DRV_RUNNING) != 0)

static void k1mac_start_locked(struct k1mac_softc *);

static void
k1mac_map(void *arg, bus_dma_segment_t *seg, int nseg, int error)
{
	struct k1_buf *b = arg;

	if (error == 0) {
		KASSERT(nseg == 1, ("fragmented EMAC buffer"));
		b->addr = seg[0].ds_addr;
	}
}

static int
k1mac_alloc(bus_dma_tag_t tag, struct k1_buf *b, bus_size_t size, int flags)
{
	int error;

	error = bus_dmamem_alloc(tag, &b->buf, BUS_DMA_WAITOK | flags, &b->map);
	if (error != 0)
		return (error);
	error = bus_dmamap_load(tag, b->map, b->buf, size, k1mac_map, b,
	    BUS_DMA_NOWAIT);
	if (error != 0) {
		bus_dmamem_free(tag, b->buf, b->map);
		b->buf = NULL;
	}
	return (error);
}

static void
k1mac_free(bus_dma_tag_t tag, struct k1_buf *b)
{

	if (b->buf != NULL) {
		bus_dmamap_unload(tag, b->map);
		bus_dmamem_free(tag, b->buf, b->map);
	}
}

static int
k1mac_dma(struct k1mac_softc *sc)
{
	struct k1_ring *rings[] = { &sc->tx, &sc->rx };
	bus_dma_tag_t parent = bus_get_dma_tag(sc->dev);
	int error;

	error = bus_dma_tag_create(parent, CACHE_LINE_SIZE, 0,
	    BUS_SPACE_MAXADDR_32BIT, BUS_SPACE_MAXADDR, NULL, NULL,
	    K1_RING_SIZE, 1, K1_RING_SIZE, 0, NULL, NULL, &sc->desc_tag);
	if (error != 0)
		return (error);
	error = bus_dma_tag_create(parent, CACHE_LINE_SIZE, 0,
	    BUS_SPACE_MAXADDR_32BIT, BUS_SPACE_MAXADDR, NULL, NULL,
	    MCLBYTES, 1, MCLBYTES, 0, NULL, NULL, &sc->buf_tag);
	if (error != 0)
		return (error);
	for (u_int i = 0; i < nitems(rings); i++) {
		error = k1mac_alloc(sc->desc_tag, &rings[i]->mem,
		    K1_RING_SIZE, BUS_DMA_COHERENT | BUS_DMA_ZERO);
		if (error != 0)
			return (error);
		for (u_int j = 0; j < K1_RING_COUNT; j++) {
			error = k1mac_alloc(sc->buf_tag, &rings[i]->data[j],
			    MCLBYTES, 0);
			if (error != 0)
				return (error);
		}
	}
	return (0);
}

static int
k1mac_mdio(device_t dev, int phy, int reg, int value, bool read)
{
	struct k1mac_softc *sc = device_get_softc(dev);
	uint32_t cmd;

	cmd = MDIO_START | (reg << MDIO_REG_SHIFT) | phy;
	if (read)
		cmd |= MDIO_READ;
	WR(sc, MAC_MDIO_DATA, value);
	WR(sc, MAC_MDIO, cmd);
	for (int t = 0; t < K1_MDIO_TIMEOUT_US; t += K1_MDIO_POLL_US) {
		if ((RD(sc, MAC_MDIO) & MDIO_START) == 0)
			return (read ? RD(sc, MAC_MDIO_DATA) & UINT16_MAX : 0);
		DELAY(K1_MDIO_POLL_US);
	}
	return (read ? UINT16_MAX : ETIMEDOUT);
}

static int
k1mac_readreg(device_t dev, int phy, int reg)
{

	return (k1mac_mdio(dev, phy, reg, 0, true));
}

static int
k1mac_writereg(device_t dev, int phy, int reg, int value)
{

	return (k1mac_mdio(dev, phy, reg, value, false));
}

static void
k1mac_statchg(device_t dev)
{
	struct k1mac_softc *sc = device_get_softc(dev);
	struct mii_data *mii;
	uint32_t ctl;

	if (sc->miibus == NULL)
		return;
	mii = device_get_softc(sc->miibus);
	sc->link = (mii->mii_media_status & IFM_ACTIVE) != 0;
	if (!sc->link)
		return;
	ctl = RD(sc, MAC_CTRL) & ~(MAC_FULL_DUPLEX | MAC_100 | MAC_1000);
	switch (IFM_SUBTYPE(mii->mii_media_active)) {
	case IFM_1000_T:
		ctl |= MAC_1000;
		break;
	case IFM_100_TX:
		ctl |= MAC_100;
		break;
	case IFM_10_T:
		break;
	default:
		sc->link = false;
		return;
	}
	if ((mii->mii_media_active & IFM_FDX) != 0)
		ctl |= MAC_FULL_DUPLEX;
	WR(sc, MAC_CTRL, ctl);
}

static void
k1mac_media_status(if_t ifp, struct ifmediareq *req)
{
	struct k1mac_softc *sc = if_getsoftc(ifp);
	struct mii_data *mii = device_get_softc(sc->miibus);

	mtx_lock(&sc->lock);
	mii_pollstat(mii);
	req->ifm_status = mii->mii_media_status;
	req->ifm_active = mii->mii_media_active;
	mtx_unlock(&sc->lock);
}

static int
k1mac_media_change(if_t ifp)
{
	struct k1mac_softc *sc = if_getsoftc(ifp);
	int error;

	mtx_lock(&sc->lock);
	error = mii_mediachg(device_get_softc(sc->miibus));
	mtx_unlock(&sc->lock);
	return (error);
}

static u_int
k1mac_hash(void *arg, struct sockaddr_dl *sdl, u_int count)
{
	uint16_t *table = arg;
	uint32_t hash;

	/* The upper six CRC bits index four 16-bit multicast registers. */
	hash = ether_crc32_be(LLADDR(sdl), ETHER_ADDR_LEN) >> 26;
	table[hash / 16] |= 1U << (hash % 16);
	return (1);
}

static void
k1mac_filter(struct k1mac_softc *sc)
{
	if_t ifp = sc->ifp;
	const uint8_t *addr = if_getlladdr(ifp);
	uint32_t filter = FILTER_ADDR1;
	uint16_t table[MAC_HASH_WORDS] = {};

	for (u_int i = 0; i < ETHER_ADDR_LEN; i += 2)
		WR(sc, MAC_ADDR1 + i / 2 * sizeof(uint32_t),
		    addr[i] | (addr[i + 1] << 8));
	if ((if_getflags(ifp) & IFF_PROMISC) != 0)
		filter |= FILTER_PROMISC;
	if ((if_getflags(ifp) & IFF_ALLMULTI) != 0)
		memset(table, 0xff, sizeof(table));
	else
		if_foreach_llmaddr(ifp, k1mac_hash, table);
	WR(sc, MAC_FILTER, filter);
	for (u_int i = 0; i < MAC_HASH_WORDS; i++)
		WR(sc, MAC_HASH + i * sizeof(uint32_t), table[i]);
}

static void
k1mac_rxbuf(struct k1mac_softc *sc, u_int idx)
{
	struct k1_desc *ring = sc->rx.mem.buf;
	struct k1_buf *b = &sc->rx.data[idx];

	bus_dmamap_sync(sc->buf_tag, b->map, BUS_DMASYNC_PREREAD);
	ring[idx].addr = b->addr;
	ring[idx].control = MCLBYTES |
	    (idx == K1_RING_COUNT - 1 ? DESC_END : 0);
	atomic_store_rel_32(&ring[idx].status, DESC_OWN);
}

static void
k1mac_rx(struct k1mac_softc *sc)
{
	struct k1_desc *ring = sc->rx.mem.buf;
	struct k1_buf *b;
	struct mbuf *m;
	uint32_t status, len;
	u_int idx;

	for (u_int n = 0; n < K1_RING_COUNT && RUNNING(sc); n++) {
		idx = sc->rx.head;
		status = atomic_load_acq_32(&ring[idx].status);
		if ((status & DESC_OWN) != 0)
			break;
		b = &sc->rx.data[idx];
		bus_dmamap_sync(sc->buf_tag, b->map, BUS_DMASYNC_POSTREAD);
		len = status & RX_LENGTH;
		m = NULL;
		if ((status & (RX_ALIGN_ERR | RX_RUNT | RX_BAD_FRAME |
		    DESC_FIRST | DESC_LAST)) != (DESC_FIRST | DESC_LAST) ||
		    len < ETHER_HDR_LEN + ETHER_CRC_LEN || len > MCLBYTES)
			if_inc_counter(sc->ifp, IFCOUNTER_IERRORS, 1);
		else {
			m = m_devget(b->buf, len - ETHER_CRC_LEN, ETHER_ALIGN,
			    sc->ifp, NULL);
			if_inc_counter(sc->ifp, m != NULL ? IFCOUNTER_IPACKETS :
			    IFCOUNTER_IQDROPS, 1);
		}
		k1mac_rxbuf(sc, idx);
		sc->rx.head = K1_NEXT(idx);
		if (m != NULL) {
			mtx_unlock(&sc->lock);
			if_input(sc->ifp, m);
			mtx_lock(&sc->lock);
		}
	}
}

static void
k1mac_reclaim(struct k1mac_softc *sc)
{
	struct k1_ring *tx = &sc->tx;
	struct k1_desc *ring = tx->mem.buf;

	while (tx->tail != tx->head) {
		if ((atomic_load_acq_32(&ring[tx->tail].status) & DESC_OWN) != 0)
			break;
		bus_dmamap_sync(sc->buf_tag, tx->data[tx->tail].map,
		    BUS_DMASYNC_POSTWRITE);
		tx->tail = K1_NEXT(tx->tail);
		if_inc_counter(sc->ifp, IFCOUNTER_OPACKETS, 1);
		if_setdrvflagbits(sc->ifp, 0, IFF_DRV_OACTIVE);
	}
}

static void
k1mac_start_locked(struct k1mac_softc *sc)
{
	struct k1_ring *tx = &sc->tx;
	struct k1_desc *ring = tx->mem.buf;
	struct k1_buf *b;
	struct mbuf *m;
	u_int idx, len, start;

	if (!RUNNING(sc) || !sc->link)
		return;
	start = tx->head;
	while (K1_NEXT(tx->head) != tx->tail) {
		m = if_dequeue(sc->ifp);
		if (m == NULL)
			break;
		len = m->m_pkthdr.len;
		if (len > MCLBYTES || len < ETHER_HDR_LEN) {
			if_inc_counter(sc->ifp, IFCOUNTER_OERRORS, 1);
			m_freem(m);
			continue;
		}
		idx = tx->head;
		b = &tx->data[idx];
		m_copydata(m, 0, len, b->buf);
		BPF_MTAP(sc->ifp, m);
		m_freem(m);
		bus_dmamap_sync(sc->buf_tag, b->map, BUS_DMASYNC_PREWRITE);
		ring[idx].addr = b->addr;
		ring[idx].control = len | DESC_FIRST | DESC_LAST | TX_INTERRUPT |
		    (idx == K1_RING_COUNT - 1 ? DESC_END : 0);
		atomic_store_rel_32(&ring[idx].status, DESC_OWN);
		tx->head = K1_NEXT(idx);
	}
	if (K1_NEXT(tx->head) == tx->tail)
		if_setdrvflagbits(sc->ifp, IFF_DRV_OACTIVE, 0);
	if (tx->head != start) {
		fence();
		WR(sc, DMA_TX_POLL, 1);
	}
}

static void
k1mac_start(if_t ifp)
{
	struct k1mac_softc *sc = if_getsoftc(ifp);

	mtx_lock(&sc->lock);
	k1mac_start_locked(sc);
	mtx_unlock(&sc->lock);
}

static void
k1mac_tick(void *arg)
{
	struct k1mac_softc *sc = arg;

	if (!RUNNING(sc))
		return;
	mii_tick(device_get_softc(sc->miibus));
	k1mac_reclaim(sc);
	k1mac_start_locked(sc);
	callout_reset(&sc->tick, hz, k1mac_tick, sc);
}

static void
k1mac_intr(void *arg)
{
	struct k1mac_softc *sc = arg;
	uint32_t status;

	mtx_lock(&sc->lock);
	status = RD(sc, DMA_STATUS) & DMA_IRQS;
	WR(sc, DMA_STATUS, status);
	if (RUNNING(sc)) {
		if (status & IRQ_RX_MISSED)
			if_inc_counter(sc->ifp, IFCOUNTER_IQDROPS, 1);
		if (status & IRQ_TX)
			k1mac_reclaim(sc);
		if (status & (IRQ_RX | IRQ_RX_EMPTY))
			k1mac_rx(sc);
		if (RUNNING(sc) && (status & IRQ_RX_EMPTY)) {
			fence();
			WR(sc, DMA_RX_POLL, 1);
		}
		k1mac_start_locked(sc);
	}
	mtx_unlock(&sc->lock);
}

static void
k1mac_stop(struct k1mac_softc *sc)
{
	struct k1_ring *tx = &sc->tx;

	if (sc->ifp == NULL || !RUNNING(sc))
		return;
	if_setdrvflagbits(sc->ifp, 0, IFF_DRV_RUNNING | IFF_DRV_OACTIVE);
	callout_stop(&sc->tick);
	WR(sc, DMA_INT_EN, 0);
	WR(sc, MAC_RX, 0);
	WR(sc, MAC_TX, 0);
	/* Leave the MAC out of reset for MDIO queries while down. */
	WR(sc, DMA_CTRL, 0);
	WR(sc, DMA_STATUS, RD(sc, DMA_STATUS) & DMA_IRQS);
	while (tx->tail != tx->head) {
		bus_dmamap_sync(sc->buf_tag, tx->data[tx->tail].map,
		    BUS_DMASYNC_POSTWRITE);
		tx->tail = K1_NEXT(tx->tail);
	}
	for (u_int i = 0; i < K1_RING_COUNT; i++)
		bus_dmamap_sync(sc->buf_tag, sc->rx.data[i].map,
		    BUS_DMASYNC_POSTREAD);
	sc->link = false;
}

static void
k1mac_init_locked(struct k1mac_softc *sc)
{

	if (RUNNING(sc))
		return;
	WR(sc, DMA_INT_EN, 0);
	WR(sc, MAC_INT_EN, 0);
	WR(sc, DMA_CTRL, 0);
	WR(sc, DMA_RX_MITIGATION, RX_MITIGATION_EN | RX_COALESCE_FRAMES |
	    ((RX_COALESCE_US * RX_TICKS_PER_US) << RX_TIMEOUT_SHIFT));
	WR(sc, DMA_CFG, DMA_RESET);
	DELAY(K1_DMA_RESET_US);
	WR(sc, DMA_CFG, 0);
	DELAY(K1_DMA_RESET_US);
	WR(sc, DMA_CFG, DMA_STRICT | DMA_WIDTH_64 | DMA_BURST_16);
	sc->rx.head = sc->tx.head = sc->tx.tail = 0;
	bzero(sc->tx.mem.buf, K1_RING_SIZE);
	for (u_int i = 0; i < K1_RING_COUNT; i++)
		k1mac_rxbuf(sc, i);
	fence();
	WR(sc, DMA_TX_BASE, sc->tx.mem.addr);
	WR(sc, DMA_RX_BASE, sc->rx.mem.addr);
	WR(sc, DMA_AUTO_POLL, 0);
	WR(sc, MAC_TX_ALMOST_FULL, TX_FIFO_LIMIT);
	WR(sc, MAC_TX_THRESH, ETHER_MAX_LEN);
	WR(sc, MAC_RX_THRESH, RX_START_BYTES);
	WR(sc, MAC_MAX_FRAME, K1_FRAME_SIZE);
	WR(sc, MAC_TX_JABBER, K1_FRAME_SIZE);
	WR(sc, MAC_RX_JABBER, K1_FRAME_SIZE);
	k1mac_filter(sc);
	WR(sc, MAC_TX, TX_ENABLE | TX_RETRY);
	WR(sc, MAC_RX, RX_ENABLE | RX_STORE_FORWARD);
	WR(sc, DMA_STATUS, DMA_IRQS);
	WR(sc, DMA_CTRL, DMA_TX | DMA_RX);
	WR(sc, DMA_INT_EN, DMA_IRQS);
	if_setdrvflagbits(sc->ifp, IFF_DRV_RUNNING, IFF_DRV_OACTIVE);
	mii_mediachg(device_get_softc(sc->miibus));
	callout_reset(&sc->tick, hz, k1mac_tick, sc);
}

static void
k1mac_init(void *arg)
{
	struct k1mac_softc *sc = arg;

	mtx_lock(&sc->lock);
	k1mac_init_locked(sc);
	mtx_unlock(&sc->lock);
}

static int
k1mac_ioctl(if_t ifp, u_long cmd, caddr_t data)
{
	struct k1mac_softc *sc = if_getsoftc(ifp);
	struct mii_data *mii = device_get_softc(sc->miibus);
	int error = 0;

	switch (cmd) {
	case SIOCSIFFLAGS:
		mtx_lock(&sc->lock);
		if ((if_getflags(ifp) & IFF_UP) == 0)
			k1mac_stop(sc);
		else if (RUNNING(sc))
			k1mac_filter(sc);
		else
			k1mac_init_locked(sc);
		mtx_unlock(&sc->lock);
		break;
	case SIOCADDMULTI:
	case SIOCDELMULTI:
		mtx_lock(&sc->lock);
		if (RUNNING(sc))
			k1mac_filter(sc);
		mtx_unlock(&sc->lock);
		break;
	case SIOCSIFMEDIA:
	case SIOCGIFMEDIA:
		error = ifmedia_ioctl(ifp, (struct ifreq *)data,
		    &mii->mii_media, cmd);
		break;
	default:
		error = ether_ioctl(ifp, cmd, data);
		break;
	}
	return (error);
}

static int
k1mac_delay(phandle_t node, const char *prop, uint32_t *setting)
{
	uint32_t ps, code;

	/* RGMII still routes its clock through the delay line at tap zero. */
	*setting = DLINE_ENABLE;
	if (OF_getencprop(node, prop, &ps, sizeof(ps)) != sizeof(ps))
		return (0);
	code = ((uint64_t)ps * 1000 + DLINE_UNIT_FS / 2) / DLINE_UNIT_FS;
	if (code > UINT8_MAX)
		return (ERANGE);
	*setting = DLINE_ENABLE | (code << 8);
	return (0);
}

static int
k1mac_configure(struct k1mac_softc *sc, int *phyaddr, int *flags)
{
	device_t dev = sc->dev;
	struct syscon *apmu;
	phandle_t node, phy, mdio;
	pcell_t regs[2], xref, addr, delay;
	uint32_t tx, rx, mask;
	int error;

	node = ofw_bus_get_node(dev);
	switch (mii_fdt_get_contype(node)) {
	case MII_CONTYPE_RGMII_ID:
		*flags = MIIF_RX_DELAY | MIIF_TX_DELAY;
		break;
	case MII_CONTYPE_RGMII:
		*flags = 0;
		break;
	default:
		return (EOPNOTSUPP);
	}
	if (OF_getencprop(node, "spacemit,apmu", regs, sizeof(regs)) !=
	    sizeof(regs) || (regs[1] != APMU_EMAC0 && regs[1] != APMU_EMAC1))
		return (EINVAL);
	error = syscon_get_by_ofw_node(dev, OF_node_from_xref(regs[0]), &apmu);
	if (error != 0)
		return (error);
	if (OF_getencprop(node, "phy-handle", &xref, sizeof(xref)) !=
	    sizeof(xref))
		return (ENXIO);
	phy = OF_node_from_xref(xref);
	if (OF_getencprop(phy, "reg", &addr, sizeof(addr)) != sizeof(addr) ||
	    addr >= MII_NPHY)
		return (EINVAL);
	*phyaddr = addr;
	mdio = OF_parent(phy);
	if ((error = k1mac_delay(node, "tx-internal-delay-ps", &tx)) != 0 ||
	    (error = k1mac_delay(node, "rx-internal-delay-ps", &rx)) != 0)
		return (error);
	error = fdt_pinctrl_configure_by_name(dev, "default");
	if (error != 0)
		return (error);
	error = clk_get_by_ofw_index(dev, 0, 0, &sc->clk);
	if (error != 0)
		return (error);
	error = hwreset_get_by_ofw_idx(dev, 0, 0, &sc->reset);
	if (error != 0)
		return (error);
	if ((error = clk_enable(sc->clk)) != 0 ||
	    (error = hwreset_deassert(sc->reset)) != 0)
		return (error);
	error = SYSCON_MODIFY_4(apmu, regs[1], APMU_RGMII | APMU_REF_CLK_SEL |
	    APMU_TX_CLK_SEL | APMU_AXI_SINGLE_ID, APMU_RGMII | APMU_AXI_SINGLE_ID);
	if (error != 0)
		return (error);
	mask = DLINE_ENABLE | DLINE_STEP | DLINE_CODE;
	error = SYSCON_MODIFY_4(apmu, regs[1] + APMU_DLINE,
	    mask | (mask << DLINE_TX_SHIFT), rx | (tx << DLINE_TX_SHIFT));
	if (error != 0 || !OF_hasprop(mdio, "reset-gpios"))
		return (error);
	error = gpio_pin_get_by_ofw_property(dev, mdio, "reset-gpios",
	    &sc->phy_reset);
	if (error != 0)
		return (error);
	if ((error = gpio_pin_set_active(sc->phy_reset, true)) != 0 ||
	    (error = gpio_pin_setflags(sc->phy_reset, GPIO_PIN_OUTPUT)) != 0)
		return (error);
	if (OF_getencprop(mdio, "reset-delay-us", &delay, sizeof(delay)) ==
	    sizeof(delay))
		DELAY(delay);
	error = gpio_pin_set_active(sc->phy_reset, false);
	if (OF_getencprop(mdio, "reset-post-delay-us", &delay, sizeof(delay)) ==
	    sizeof(delay))
		DELAY(delay);
	return (error);
}

static int
k1mac_shutdown(device_t dev)
{
	struct k1mac_softc *sc = device_get_softc(dev);

	mtx_lock(&sc->lock);
	k1mac_stop(sc);
	mtx_unlock(&sc->lock);
	return (0);
}

static int
k1mac_detach(device_t dev)
{
	struct k1mac_softc *sc = device_get_softc(dev);

	if (sc->attached)
		ether_ifdetach(sc->ifp);
	k1mac_shutdown(dev);
	callout_drain(&sc->tick);
	if (sc->cookie != NULL)
		bus_teardown_intr(dev, sc->irq, sc->cookie);
	if (sc->miibus != NULL)
		device_delete_child(dev, sc->miibus);
	if (sc->ifp != NULL)
		if_free(sc->ifp);
	for (u_int i = 0; i < K1_RING_COUNT; i++) {
		k1mac_free(sc->buf_tag, &sc->rx.data[i]);
		k1mac_free(sc->buf_tag, &sc->tx.data[i]);
	}
	k1mac_free(sc->desc_tag, &sc->rx.mem);
	k1mac_free(sc->desc_tag, &sc->tx.mem);
	if (sc->desc_tag != NULL)
		bus_dma_tag_destroy(sc->desc_tag);
	if (sc->buf_tag != NULL)
		bus_dma_tag_destroy(sc->buf_tag);
	if (sc->phy_reset != NULL)
		gpio_pin_release(sc->phy_reset);
	if (sc->reset != NULL)
		hwreset_release(sc->reset);
	if (sc->clk != NULL)
		clk_release(sc->clk);
	if (sc->irq != NULL)
		bus_release_resource(dev, sc->irq);
	if (sc->regs != NULL)
		bus_release_resource(dev, sc->regs);
	mtx_destroy(&sc->lock);
	return (0);
}

static int
k1mac_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "spacemit,k1-emac"))
		return (ENXIO);
	device_set_desc(dev, "SpacemiT K1 Gigabit Ethernet");
	return (BUS_PROBE_DEFAULT);
}

static int
k1mac_attach(device_t dev)
{
	struct k1mac_softc *sc = device_get_softc(dev);
	phandle_t node = ofw_bus_get_node(dev);
	struct ether_addr addr;
	int error, phyaddr, flags;
	if_t ifp;

	sc->dev = dev;
	mtx_init(&sc->lock, device_get_nameunit(dev), MTX_NETWORK_LOCK, MTX_DEF);
	callout_init_mtx(&sc->tick, &sc->lock, 0);
	sc->regs = bus_alloc_resource_any(dev, SYS_RES_MEMORY, 0, RF_ACTIVE);
	sc->irq = bus_alloc_resource_any(dev, SYS_RES_IRQ, 0, RF_ACTIVE);
	sc->ifp = ifp = if_alloc(IFT_ETHER);
	if (sc->regs == NULL || sc->irq == NULL || ifp == NULL ||
	    rman_get_size(sc->regs) < MAC_INT_EN + sizeof(uint32_t)) {
		error = ENXIO;
		goto fail;
	}
	error = k1mac_configure(sc, &phyaddr, &flags);
	if (error != 0)
		goto fail;
	WR(sc, DMA_INT_EN, 0);
	WR(sc, MAC_INT_EN, 0);
	error = k1mac_dma(sc);
	if (error != 0)
		goto fail;
	if_setsoftc(ifp, sc);
	if_initname(ifp, device_get_name(dev), device_get_unit(dev));
	if_setflags(ifp, IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST);
	if_setstartfn(ifp, k1mac_start);
	if_setioctlfn(ifp, k1mac_ioctl);
	if_setinitfn(ifp, k1mac_init);
	if_setsendqlen(ifp, K1_RING_COUNT - 1);
	if_setsendqready(ifp);
	if_setcapabilities(ifp, IFCAP_VLAN_MTU);
	if_setcapenable(ifp, if_getcapabilities(ifp));
	if (OF_getprop(node, "mac-address", &addr, sizeof(addr)) !=
	    sizeof(addr) || ETHER_IS_MULTICAST(addr.octet) ||
	    ETHER_IS_ZERO(addr.octet)) {
		if (OF_getprop(node, "local-mac-address", &addr, sizeof(addr)) !=
		    sizeof(addr) || ETHER_IS_MULTICAST(addr.octet) ||
		    ETHER_IS_ZERO(addr.octet))
			ether_gen_addr(ifp, &addr);
	}
	error = mii_attach(dev, &sc->miibus, ifp, k1mac_media_change,
	    k1mac_media_status, BMSR_DEFCAPMASK, phyaddr, MII_OFFSET_ANY, flags);
	if (error != 0)
		goto fail;
	error = bus_setup_intr(dev, sc->irq, INTR_TYPE_NET | INTR_MPSAFE,
	    NULL, k1mac_intr, sc, &sc->cookie);
	if (error != 0)
		goto fail;
	ether_ifattach(ifp, addr.octet);
	sc->attached = true;
	return (0);
fail:
	k1mac_detach(dev);
	return (error);
}

static device_method_t k1mac_methods[] = {
	DEVMETHOD(device_probe,		k1mac_probe),
	DEVMETHOD(device_attach,	k1mac_attach),
	DEVMETHOD(device_detach,	k1mac_detach),
	DEVMETHOD(device_shutdown,	k1mac_shutdown),
	DEVMETHOD(miibus_readreg,	k1mac_readreg),
	DEVMETHOD(miibus_writereg,	k1mac_writereg),
	DEVMETHOD(miibus_statchg,	k1mac_statchg),
	DEVMETHOD(miibus_linkchg,	k1mac_statchg),
	DEVMETHOD_END
};

static driver_t k1mac_driver = {
	"k1emac", k1mac_methods, sizeof(struct k1mac_softc)
};
DRIVER_MODULE(k1emac, simplebus, k1mac_driver, 0, 0);
DRIVER_MODULE(miibus, k1emac, miibus_driver, 0, 0);
MODULE_DEPEND(k1emac, miibus, 1, 1, 1);
MODULE_DEPEND(k1emac, ether, 1, 1, 1);
MODULE_VERSION(k1emac, 1);
