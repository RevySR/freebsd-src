/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2022 Soren Schmidt <sos@deepcore.dk>
 * Copyright (c) 2022 Jared McNeill <jmcneill@invisible.ca>
 * All rights reserved.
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
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 *
 * $Id: eqos.c 1059 2022-12-08 19:32:32Z sos $
 */

/*
 * DesignWare Ethernet Quality-of-Service controller
 */

#include "opt_platform.h"

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/rman.h>
#include <sys/endian.h>
#include <sys/module.h>
#include <sys/bus.h>
#include <sys/callout.h>
#include <sys/socket.h>
#include <sys/sockio.h>
#include <sys/mbuf.h>
#include <sys/sysctl.h>
#include <machine/bus.h>

#include <net/ethernet.h>
#include <net/if.h>
#include <net/if_dl.h>
#include <net/if_media.h>
#include <net/if_types.h>
#include <net/bpf.h>
#include <netinet/in.h>
#include <netinet/ip.h>
#include <netinet/ip6.h>
#include <netinet/tcp.h>

#include <dev/mii/mii.h>
#include <dev/mii/miivar.h>

#include "miibus_if.h"
#include "if_eqos_if.h"

#ifdef FDT
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/clk/clk.h>
#endif

#include <dev/eqos/if_eqos_reg.h>
#include <dev/eqos/if_eqos_var.h>

#define	DESC_BOUNDARY		(1ULL << 32)
#define	DESC_ALIGN		sizeof(struct eqos_dma_desc)
#define	DESC_OFFSET(n)		((n) * sizeof(struct eqos_dma_desc))

#define	TX_DESC_COUNT		EQOS_DMA_DESC_COUNT
#define	TX_DESC_SIZE		(TX_DESC_COUNT * DESC_ALIGN)
#define	TX_MAX_SEGS		(TX_DESC_COUNT / 2)
/* A TSO packet needs an MSS context and may split the first segment. */
#define	TX_TSO_EXTRA		2
#define	TX_NEXT(n)		(((n) + 1 ) % TX_DESC_COUNT)
#define	TX_QUEUED(h, t)		((((h) - (t)) + TX_DESC_COUNT) % TX_DESC_COUNT)

/* Leave room for ETHER_ALIGN and round down to a whole 128-bit beat. */
#define	RX_BUF_SIZE		rounddown2(MCLBYTES - ETHER_ALIGN, 16)
#define	EQOS_RXCSUM		(IFCAP_RXCSUM | IFCAP_RXCSUM_IPV6)
#define	EQOS_RX_BUDGET		64
#define	RX_DESC_COUNT		EQOS_DMA_DESC_COUNT
#define	RX_DESC_SIZE		(RX_DESC_COUNT * DESC_ALIGN)
#define	RX_NEXT(n)		(((n) + 1) % RX_DESC_COUNT)

#define	MII_BUSY_RETRY		1000

#define	RD4(sc, o)		bus_read_4(sc->res[EQOS_RES_MEM], (o))
#define	WR4(sc, o, v)		bus_write_4(sc->res[EQOS_RES_MEM], (o), (v))

#define	DMA_REG(q, r)	((r) + 0x80 * (q)->index)
#define	MTL_REG(q, r)	((r) + 0x40 * (q)->index)
#define	FLOW_REG(q)	(GMAC_MAC_Q0_TX_FLOW_CTRL + 4 * (q)->index)

static struct resource_spec eqos_spec[] = {
	{ SYS_RES_MEMORY,	0,	RF_ACTIVE },
	{ SYS_RES_IRQ,		0,	RF_ACTIVE },
	{ -1, 0 }
};

static void eqos_tick(void *softc);
static void eqos_axi_configure(struct eqos_softc *sc);


static int
eqos_miibus_readreg(device_t dev, int phy, int reg)
{
	struct eqos_softc *sc = device_get_softc(dev);
	uint32_t addr;
	int retry, val;

	addr = sc->csr_clock_range |
	    (phy << GMAC_MAC_MDIO_ADDRESS_PA_SHIFT) |
	    (reg << GMAC_MAC_MDIO_ADDRESS_RDA_SHIFT) |
	    GMAC_MAC_MDIO_ADDRESS_GOC_READ |
	    GMAC_MAC_MDIO_ADDRESS_GB;
	WR4(sc, GMAC_MAC_MDIO_ADDRESS, addr);

	DELAY(100);

	for (retry = MII_BUSY_RETRY; retry > 0; retry--) {
		addr = RD4(sc, GMAC_MAC_MDIO_ADDRESS);
		if (!(addr & GMAC_MAC_MDIO_ADDRESS_GB)) {
			val = RD4(sc, GMAC_MAC_MDIO_DATA) & 0xFFFF;
			break;
		}
		DELAY(10);
	}
	if (!retry) {
		device_printf(dev, "phy read timeout, phy=%d reg=%d\n",
		    phy, reg);
		return (ETIMEDOUT);
	}
	return (val);
}

static int
eqos_miibus_writereg(device_t dev, int phy, int reg, int val)
{
	struct eqos_softc *sc = device_get_softc(dev);
	uint32_t addr;
	int retry;

	WR4(sc, GMAC_MAC_MDIO_DATA, val);

	addr = sc->csr_clock_range |
	    (phy << GMAC_MAC_MDIO_ADDRESS_PA_SHIFT) |
	    (reg << GMAC_MAC_MDIO_ADDRESS_RDA_SHIFT) |
	    GMAC_MAC_MDIO_ADDRESS_GOC_WRITE |
	    GMAC_MAC_MDIO_ADDRESS_GB;
	WR4(sc, GMAC_MAC_MDIO_ADDRESS, addr);

	DELAY(100);

	for (retry = MII_BUSY_RETRY; retry > 0; retry--) {
		addr = RD4(sc, GMAC_MAC_MDIO_ADDRESS);
		if (!(addr & GMAC_MAC_MDIO_ADDRESS_GB))
			break;
		DELAY(10);
	}
	if (!retry) {
		device_printf(dev, "phy write timeout, phy=%d reg=%d\n",
		    phy, reg);
		return (ETIMEDOUT);
	}
	return (0);
}

static void
eqos_set_flow_control(struct eqos_softc *sc, int media)
{
	uint32_t rx, tx;
	u_int i;

	EQOS_ASSERT_LOCKED(sc);

	rx = tx = 0;
	if ((media & IFM_FDX) != 0) {
		if ((media & IFM_ETH_RXPAUSE) != 0)
			rx = GMAC_MAC_RX_FLOW_CTRL_RFE;
		if ((media & IFM_ETH_TXPAUSE) != 0)
			tx = GMAC_MAC_Q0_TX_FLOW_CTRL_TFE |
			    GMAC_MAC_Q0_TX_FLOW_CTRL_PT_MASK;
	}
	WR4(sc, GMAC_MAC_RX_FLOW_CTRL, rx);
	for (i = 0; i < sc->nqueues; i++)
		WR4(sc, FLOW_REG(&sc->queues[i]), tx);
}

static void
eqos_miibus_statchg(device_t dev)
{
	struct eqos_softc *sc = device_get_softc(dev);
	struct mii_data *mii = device_get_softc(sc->miibus);
	uint32_t reg;

	EQOS_ASSERT_LOCKED(sc);

	sc->link_up = (mii->mii_media_status & IFM_ACTIVE) != 0;
	if (!sc->link_up) {
		eqos_set_flow_control(sc, 0);
		return;
	}

	reg = RD4(sc, GMAC_MAC_CONFIGURATION);

	switch (IFM_SUBTYPE(mii->mii_media_active)) {
	case IFM_10_T:
		reg |= GMAC_MAC_CONFIGURATION_PS;
		reg &= ~GMAC_MAC_CONFIGURATION_FES;
		break;
	case IFM_100_TX:
		reg |= GMAC_MAC_CONFIGURATION_PS;
		reg |= GMAC_MAC_CONFIGURATION_FES;
		break;
	case IFM_1000_T:
	case IFM_1000_SX:
		reg &= ~GMAC_MAC_CONFIGURATION_PS;
		reg &= ~GMAC_MAC_CONFIGURATION_FES;
		break;
	case IFM_2500_T:
	case IFM_2500_SX:
		reg &= ~GMAC_MAC_CONFIGURATION_PS;
		reg |= GMAC_MAC_CONFIGURATION_FES;
		break;
	default:
		sc->link_up = false;
		eqos_set_flow_control(sc, 0);
		return;
	}

	if ((IFM_OPTIONS(mii->mii_media_active) & IFM_FDX))
		reg |= GMAC_MAC_CONFIGURATION_DM;
	else
		reg &= ~GMAC_MAC_CONFIGURATION_DM;

	WR4(sc, GMAC_MAC_CONFIGURATION, reg);
	eqos_set_flow_control(sc, mii->mii_media_active);

	IF_EQOS_SET_SPEED(dev, IFM_SUBTYPE(mii->mii_media_active));

	WR4(sc, GMAC_MAC_1US_TIC_COUNTER, (sc->csr_clock / 1000000) - 1);
}

static void
eqos_miibus_linkchg(device_t dev)
{
	struct eqos_softc *sc = device_get_softc(dev);
	struct mii_data *mii = device_get_softc(sc->miibus);

	EQOS_ASSERT_LOCKED(sc);

	/* The PHY can report a carrier change without a media change. */
	if (sc->link_up != ((mii->mii_media_status & IFM_ACTIVE) != 0))
		eqos_miibus_statchg(dev);
}

static void
eqos_media_status(if_t ifp, struct ifmediareq *ifmr)
{
	struct eqos_softc *sc = if_getsoftc(ifp);
	struct mii_data *mii = device_get_softc(sc->miibus);

	EQOS_LOCK(sc);
	mii_pollstat(mii);
	ifmr->ifm_active = mii->mii_media_active;
	ifmr->ifm_status = mii->mii_media_status;
	EQOS_UNLOCK(sc);
}

static int
eqos_media_change(if_t ifp)
{
	struct eqos_softc *sc = if_getsoftc(ifp);
	int error;

	EQOS_LOCK(sc);
	error = mii_mediachg(device_get_softc(sc->miibus));
	EQOS_UNLOCK(sc);
	return (error);
}

static void
eqos_setup_txdesc(struct eqos_queue *q, int index, uint32_t flags,
    bus_addr_t paddr, u_int len, u_int total_len)
{
	uint32_t tdes2;

	tdes2 = (flags & EQOS_TDES3_LD) ? EQOS_TDES2_IOC : 0;
	q->tx.desc_ring[index].des0 = htole32((uint32_t)paddr);
	q->tx.desc_ring[index].des1 = htole32((uint32_t)(paddr >> 32));
	q->tx.desc_ring[index].des2 = htole32(tdes2 | len);
	q->tx.desc_ring[index].des3 = htole32(flags | total_len);
}

/*
 * DMA expects the complete link, network and TCP headers in buffer one.
 * m_copydata() also handles packets whose headers cross mbuf boundaries.
 */
static int
eqos_tso_header(struct mbuf *m, u_int *hlen, u_int *thlen)
{
	uint8_t hdr[256];
	u_int len, off, type, proto, size;

	if (m->m_pkthdr.len < ETHER_HDR_LEN || m->m_pkthdr.tso_segsz < 64 ||
	    m->m_pkthdr.tso_segsz > 0x3fff)
		return (EINVAL);
	len = MIN(sizeof(hdr), m->m_pkthdr.len);
	m_copydata(m, 0, len, hdr);
	off = ETHER_HDR_LEN;
	type = be16dec(hdr + off - 2);
	while (type == ETHERTYPE_VLAN || type == ETHERTYPE_QINQ) {
		off += ETHER_VLAN_ENCAP_LEN;
		if (off > len)
			return (EINVAL);
		type = be16dec(hdr + off - 2);
	}
	if (type == ETHERTYPE_IP) {
		if (off + sizeof(struct ip) > len || (hdr[off] >> 4) != 4)
			return (EINVAL);
		size = (hdr[off] & 15) * 4;
		if (size < sizeof(struct ip))
			return (EINVAL);
		proto = hdr[off + offsetof(struct ip, ip_p)];
		off += size;
	} else if (type == ETHERTYPE_IPV6) {
		if (off + sizeof(struct ip6_hdr) > len || (hdr[off] >> 4) != 6)
			return (EINVAL);
		proto = hdr[off + offsetof(struct ip6_hdr, ip6_nxt)];
		off += sizeof(struct ip6_hdr);
		while (proto == IPPROTO_HOPOPTS || proto == IPPROTO_ROUTING ||
		    proto == IPPROTO_DSTOPTS) {
			if (off + 2 > len)
				return (EINVAL);
			proto = hdr[off];
			off += (hdr[off + 1] + 1) * 8;
		}
	} else
		return (EINVAL);
	if (proto != IPPROTO_TCP || off + sizeof(struct tcphdr) > len)
		return (EINVAL);
	*thlen = (hdr[off + 12] >> 4) * 4;
	*hlen = off + *thlen;
	if (*thlen < sizeof(struct tcphdr) || *hlen > len ||
	    *hlen + m->m_pkthdr.tso_segsz >= 0x3fff ||
	    *hlen >= m->m_pkthdr.len || m->m_pkthdr.len - *hlen > 0x3ffff)
		return (EINVAL);
	return (0);
}

static int
eqos_setup_txbuf(struct eqos_queue *q, struct mbuf **mp, bool stamp)
{
	struct eqos_softc *sc = q->sc;
	bus_dma_segment_t segs[TX_MAX_SEGS];
	struct mbuf *m = *mp;
	bus_dmamap_t map;
	int first = q->tx.head;
	int error, last, nsegs, idx, needed;
	u_int hlen = 0, thlen = 0;
	uint32_t flags, len;

	if (m->m_pkthdr.csum_flags & CSUM_TSO) {
		if (!sc->tso || eqos_tso_header(m, &hlen, &thlen) != 0)
			return (EINVAL);
	}

	error = bus_dmamap_load_mbuf_sg(q->tx.buf_tag,
	    q->tx.buf_map[first].map, m, segs, &nsegs, 0);
	if (error == EFBIG ||
	    (error == 0 && nsegs > 0 && hlen > segs[0].ds_len)) {
		struct mbuf *mb;

		/* A failed load can leave part of the packet mapped. */
		bus_dmamap_unload(q->tx.buf_tag, q->tx.buf_map[first].map);
		mb = m_defrag(m, M_NOWAIT);
		if (mb == NULL)
			return (ENOMEM);
		*mp = m = mb;
		error = bus_dmamap_load_mbuf_sg(q->tx.buf_tag,
		    q->tx.buf_map[first].map, m, segs, &nsegs, 0);
	}
	if (error != 0) {
		bus_dmamap_unload(q->tx.buf_tag, q->tx.buf_map[first].map);
		return (error);
	}

	if (nsegs == 0 || segs[0].ds_len < hlen) {
		bus_dmamap_unload(q->tx.buf_tag, q->tx.buf_map[first].map);
		return (EINVAL);
	}
	needed = nsegs;
	if (hlen != 0)
		needed += 1 + (segs[0].ds_len > hlen);
	if (TX_QUEUED(q->tx.head, q->tx.tail) + needed >= TX_DESC_COUNT) {
		bus_dmamap_unload(q->tx.buf_tag, q->tx.buf_map[first].map);
		return (ENOBUFS);
	}

	bus_dmamap_sync(q->tx.buf_tag, q->tx.buf_map[first].map,
	    BUS_DMASYNC_PREWRITE);

	/* Retain the entire DMA mapping until the last segment completes. */
	last = (first + needed - 1) % TX_DESC_COUNT;
	if (first != last) {
		map = q->tx.buf_map[last].map;
		q->tx.buf_map[last].map = q->tx.buf_map[first].map;
		q->tx.buf_map[first].map = map;
	}
	q->tx.buf_map[last].mbuf = m;
	q->tx_tap[last] = stamp;

	flags = EQOS_TDES3_FD;
	len = m->m_pkthdr.len;
	idx = 0;
	if (hlen != 0) {
		struct eqos_dma_desc *ctx = &q->tx.desc_ring[first];

		ctx->des0 = ctx->des1 = 0;
		ctx->des2 = htole32(m->m_pkthdr.tso_segsz);
		ctx->des3 = htole32(EQOS_TDES3_CONTEXT | EQOS_TDES3_MSS_VALID);
		q->tx.head = TX_NEXT(first);
		flags |= EQOS_TDES3_OWN | EQOS_TDES3_TSE |
		    ((thlen / 4) << EQOS_TDES3_THL_SHIFT);
		eqos_setup_txdesc(q, q->tx.head, flags, segs[0].ds_addr,
		    hlen, len - hlen);
		q->tx.head = TX_NEXT(q->tx.head);
		segs[0].ds_addr += hlen;
		segs[0].ds_len -= hlen;
		if (segs[0].ds_len == 0)
			idx++;
		flags = EQOS_TDES3_OWN;
		len = 0;
	} else if (sc->tso) {
		if (m->m_pkthdr.csum_flags &
		    (CSUM_DELAY_DATA | CSUM_DELAY_DATA_IPV6))
			flags |= EQOS_TDES3_CIC_FULL;
		else if (m->m_pkthdr.csum_flags & CSUM_IP)
			flags |= EQOS_TDES3_CIC_IP;
	}
	for (; idx < nsegs; idx++) {
		if (idx == nsegs - 1)
			flags |= EQOS_TDES3_LD;
		eqos_setup_txdesc(q, q->tx.head, flags, segs[idx].ds_addr,
		    segs[idx].ds_len, len);
		flags = EQOS_TDES3_OWN;
		q->tx.head = TX_NEXT(q->tx.head);
	}

	/* Request the timestamp on the first data descriptor. */
	if (stamp)
		q->tx.desc_ring[first].des2 |= htole32(EQOS_TDES2_TTSE);

	/*
	 * Defer setting OWN bit on the first descriptor
	 * until all descriptors have been updated
	 */
	bus_dmamap_sync(q->tx.desc_tag, q->tx.desc_map, BUS_DMASYNC_PREWRITE);
	atomic_store_rel_32(&q->tx.desc_ring[first].des3,
	    q->tx.desc_ring[first].des3 | htole32(EQOS_TDES3_OWN));

	return (0);
}

static void
eqos_setup_rxdesc(struct eqos_queue *q, int index, bus_addr_t paddr)
{

	q->rx.desc_ring[index].des0 = htole32((uint32_t)paddr);
	q->rx.desc_ring[index].des1 = htole32((uint32_t)(paddr >> 32));
	q->rx.desc_ring[index].des2 = htole32(0);
	bus_dmamap_sync(q->rx.desc_tag, q->rx.desc_map, BUS_DMASYNC_PREWRITE);
	atomic_store_rel_32(&q->rx.desc_ring[index].des3,
	    htole32(EQOS_RDES3_OWN | EQOS_RDES3_IOC | EQOS_RDES3_BUF1V));
	bus_dmamap_sync(q->rx.desc_tag, q->rx.desc_map,
	    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);
}

static uint32_t
eqos_rx_csum_config(uint32_t config, int caps)
{

	if ((caps & EQOS_RXCSUM) != 0)
		return (config | GMAC_MAC_CONFIGURATION_IPC);
	return (config & ~GMAC_MAC_CONFIGURATION_IPC);
}

static void
eqos_rx_csum(struct eqos_softc *sc, const struct eqos_dma_desc *desc,
    struct mbuf *m, int caps)
{
	uint32_t status, protocol;

	if ((le32toh(desc->des3) & EQOS_RDES3_RDES1_VALID) == 0)
		return;
	status = le32toh(desc->des1);
	if ((status & (EQOS_RDES1_CSUM_BYPASS |
	    EQOS_RDES1_IP_HEADER_ERROR)) != 0)
		return;
	switch (status & (EQOS_RDES1_IPV4 | EQOS_RDES1_IPV6)) {
	case EQOS_RDES1_IPV4:
		if ((caps & IFCAP_RXCSUM) == 0)
			return;
		m->m_pkthdr.csum_flags |= CSUM_IP_CHECKED | CSUM_IP_VALID;
		sc->rx_ipv4_checksums++;
		break;
	case EQOS_RDES1_IPV6:
		if ((caps & IFCAP_RXCSUM_IPV6) == 0)
			return;
		break;
	default:
		return;
	}

	/* Leave unrecognized or failed checksums to the network stack. */
	protocol = status & EQOS_RDES1_PAYLOAD_MASK;
	if ((status & EQOS_RDES1_IP_PAYLOAD_ERROR) != 0 ||
	    (protocol != EQOS_RDES1_TCP && protocol != EQOS_RDES1_UDP))
		return;
	m->m_pkthdr.csum_flags |= CSUM_DATA_VALID | CSUM_PSEUDO_HDR;
	m->m_pkthdr.csum_data = 0xffff;
	sc->rx_transport_checksums++;
}

static int
eqos_setup_rxbuf(struct eqos_queue *q, int index, struct mbuf *m)
{
	struct eqos_bufmap *slot = &q->rx.buf_map[index];
	bus_dma_segment_t seg;
	bus_dmamap_t map;
	int error, nsegs;

	m_adj(m, ETHER_ALIGN);
	KASSERT(m->m_len >= RX_BUF_SIZE, ("short EQOS receive buffer"));
	m->m_pkthdr.len = m->m_len = RX_BUF_SIZE;

	/* Keep the old buffer mapped until a replacement is ready. */
	error = bus_dmamap_load_mbuf_sg(q->rx.buf_tag, q->rx_spare,
	    m, &seg, &nsegs, BUS_DMA_NOWAIT);
	if (error != 0) {
		bus_dmamap_unload(q->rx.buf_tag, q->rx_spare);
		return (error);
	}
	KASSERT(nsegs == 1 && seg.ds_len >= RX_BUF_SIZE,
	    ("invalid EQOS RX mapping"));
	if (slot->mbuf != NULL) {
		int caps = if_getcapenable(q->sc->ifp);

		/*
		 * Read the completion before returning the descriptor to DMA.
		 * Leave the original mbuf untouched if the new mapping fails.
		 */
		if ((caps & EQOS_RXCSUM) != 0)
			eqos_rx_csum(q->sc, &q->rx.desc_ring[index],
			    slot->mbuf, caps);
		if ((caps & IFCAP_HWRXTSTMP) != 0)
			eqos_ptp_rx(q, index, slot->mbuf);
		bus_dmamap_unload(q->rx.buf_tag, slot->map);
	}
	map = slot->map;
	slot->map = q->rx_spare;
	q->rx_spare = map;
	slot->mbuf = m;
	slot->addr = seg.ds_addr;
	bus_dmamap_sync(q->rx.buf_tag, slot->map, BUS_DMASYNC_PREREAD);
	eqos_setup_rxdesc(q, index, slot->addr);

	return (0);
}

static struct mbuf *
eqos_alloc_mbufcl(struct eqos_softc *sc)
{
	struct mbuf *m;

	if ((m = m_getcl(M_NOWAIT, MT_DATA, M_PKTHDR)))
		m->m_pkthdr.len = m->m_len = m->m_ext.ext_size;
	return (m);
}

static void
eqos_enable_intr(struct eqos_queue *q)
{
	struct eqos_softc *sc = q->sc;

	WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_INTR_ENABLE),
	    GMAC_DMA_CHAN0_INTR_ENABLE_NIE |
	    GMAC_DMA_CHAN0_INTR_ENABLE_AIE |
	    GMAC_DMA_CHAN0_INTR_ENABLE_FBE |
	    GMAC_DMA_CHAN0_INTR_ENABLE_RIE |
	    GMAC_DMA_CHAN0_INTR_ENABLE_TIE);
}

static void
eqos_disable_intr(struct eqos_queue *q)
{
	struct eqos_softc *sc = q->sc;

	WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_INTR_ENABLE), 0);
}

static uint32_t
eqos_bitrev32(uint32_t x)
{

	x = (((x & 0xaaaaaaaa) >> 1) | ((x & 0x55555555) << 1));
	x = (((x & 0xcccccccc) >> 2) | ((x & 0x33333333) << 2));
	x = (((x & 0xf0f0f0f0) >> 4) | ((x & 0x0f0f0f0f) << 4));
	x = (((x & 0xff00ff00) >> 8) | ((x & 0x00ff00ff) << 8));
	return ((x >> 16) | (x << 16));
}

static u_int
eqos_hash_maddr(void *arg, struct sockaddr_dl *sdl, u_int cnt)
{
	uint32_t crc, *hash = arg;

	crc = ether_crc32_le(LLADDR(sdl), ETHER_ADDR_LEN);
	crc &= 0x7f;
	crc = eqos_bitrev32(~crc) >> 26;
	hash[crc >> 5] |= 1 << (crc & 0x1f);
	return (1);
}

static void
eqos_setup_rxfilter(struct eqos_softc *sc)
{
	if_t ifp = sc->ifp;
	uint32_t pfil, hash[2];
	const uint8_t *eaddr;
	uint32_t val;
	int flags;

	EQOS_ASSERT_LOCKED(sc);

	flags = if_getflags(ifp);
	pfil = RD4(sc, GMAC_MAC_PACKET_FILTER);
	pfil &= ~(GMAC_MAC_PACKET_FILTER_PR |
	    GMAC_MAC_PACKET_FILTER_PM |
	    GMAC_MAC_PACKET_FILTER_HMC |
	    GMAC_MAC_PACKET_FILTER_PCF_MASK);
	hash[0] = hash[1] = 0xffffffff;

	if ((flags & IFF_PROMISC) != 0) {
		pfil |= GMAC_MAC_PACKET_FILTER_PR |
		    GMAC_MAC_PACKET_FILTER_PCF_ALL;
	} else if (sc->no_hash || (flags & IFF_ALLMULTI) != 0) {
		pfil |= GMAC_MAC_PACKET_FILTER_PM;
	} else {
		hash[0] = hash[1] = 0;
		pfil |= GMAC_MAC_PACKET_FILTER_HMC;
		if_foreach_llmaddr(ifp, eqos_hash_maddr, hash);
	}

	/* Write our unicast address */
	eaddr = if_getlladdr(ifp);
	val = eaddr[4] | (eaddr[5] << 8);
	WR4(sc, GMAC_MAC_ADDRESS0_HIGH, val);
	val = eaddr[0] | (eaddr[1] << 8) | (eaddr[2] << 16) | (eaddr[3] << 24);
	WR4(sc, GMAC_MAC_ADDRESS0_LOW, val);

	/* Multicast hash filters */
	if (!sc->no_hash) {
		WR4(sc, GMAC_MAC_HASH_TABLE_REG0, hash[0]);
		WR4(sc, GMAC_MAC_HASH_TABLE_REG1, hash[1]);
	}

	/* Packet filter config */
	WR4(sc, GMAC_MAC_PACKET_FILTER, pfil);
	sc->rx_filter_flags = flags;
}

static int
eqos_reset(struct eqos_softc *sc)
{
	uint32_t val;
	int retry;

	WR4(sc, GMAC_DMA_MODE, GMAC_DMA_MODE_SWR);
	for (retry = 5000; retry > 0; retry--) {
		DELAY(1000);
		val = RD4(sc, GMAC_DMA_MODE);
		if (!(val & GMAC_DMA_MODE_SWR))
			return (0);
	}
	return (ETIMEDOUT);
}

/*
 * Reprogramming ring bases restarts the DMA from descriptor zero. Discard
 * stale completions and pending packets only after the DMA has reset.
 */
static int
eqos_reset_queues(struct eqos_softc *sc)
{
	struct eqos_queue *q;
	struct eqos_bufmap *b;
	u_int i, j;
	int error;

	EQOS_ASSERT_LOCKED(sc);
	error = eqos_reset(sc);
	if (error != 0)
		return (error);
	for (i = 0; i < sc->nqueues; i++) {
		q = &sc->queues[i];
		bus_dmamap_sync(q->tx.desc_tag, q->tx.desc_map,
		    BUS_DMASYNC_POSTREAD | BUS_DMASYNC_POSTWRITE);
		for (j = 0; j < TX_DESC_COUNT; j++) {
			b = &q->tx.buf_map[j];
			if (b->mbuf == NULL)
				continue;
			bus_dmamap_sync(q->tx.buf_tag, b->map,
			    BUS_DMASYNC_POSTWRITE);
			bus_dmamap_unload(q->tx.buf_tag, b->map);
			m_freem(b->mbuf);
			b->mbuf = NULL;
		}
		memset(q->tx.desc_ring, 0, TX_DESC_SIZE);
		bus_dmamap_sync(q->tx.desc_tag, q->tx.desc_map,
		    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);
		bus_dmamap_sync(q->rx.desc_tag, q->rx.desc_map,
		    BUS_DMASYNC_POSTREAD | BUS_DMASYNC_POSTWRITE);
		for (j = 0; j < RX_DESC_COUNT; j++) {
			b = &q->rx.buf_map[j];
			bus_dmamap_sync(q->rx.buf_tag, b->map,
			    BUS_DMASYNC_POSTREAD);
			bus_dmamap_sync(q->rx.buf_tag, b->map,
			    BUS_DMASYNC_PREREAD);
			eqos_setup_rxdesc(q, j, b->addr);
		}
		q->tx.head = q->tx.tail = q->rx.head = 0;
		q->tx_watchdog = 0;
	}
	sc->reset_pending = false;
	eqos_axi_configure(sc);
	return (0);
}

static void
eqos_init_rings(struct eqos_queue *q)
{
	struct eqos_softc *sc = q->sc;

	WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_TX_BASE_ADDR_HI),
	    (uint32_t)(q->tx.desc_ring_paddr >> 32));
	WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_TX_BASE_ADDR),
	    (uint32_t)q->tx.desc_ring_paddr);
	WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_TX_RING_LEN), TX_DESC_COUNT - 1);

	WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_RX_BASE_ADDR_HI),
	    (uint32_t)(q->rx.desc_ring_paddr >> 32));
	WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_RX_BASE_ADDR),
	    (uint32_t)q->rx.desc_ring_paddr);
	WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_RX_RING_LEN), RX_DESC_COUNT - 1);

	WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_RX_END_ADDR),
	    (uint32_t)q->rx.desc_ring_paddr + DESC_OFFSET(RX_DESC_COUNT));
}

static void
eqos_init_queue(struct eqos_queue *q)
{
	struct eqos_softc *sc = q->sc;
	uint32_t val, mtl_tx_val, mtl_rx_val;

	eqos_init_rings(q);

	/* Set burst and buffer sizes before starting the channel. */
	val = RD4(sc, DMA_REG(q, GMAC_DMA_CHAN0_CONTROL));
	val &= ~GMAC_DMA_CHAN0_CONTROL_DSL_MASK;
	val |= ((DESC_ALIGN - 16) / 8) << GMAC_DMA_CHAN0_CONTROL_DSL_SHIFT;
	if (sc->pblx8)
		val |= GMAC_DMA_CHAN0_CONTROL_PBLX8;
	WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_CONTROL), val);
	val = RD4(sc, DMA_REG(q, GMAC_DMA_CHAN0_TX_CONTROL));
	if (sc->txpbl > 0)
		val |= (sc->txpbl << GMAC_DMA_CHAN0_TXRX_PBL_SHIFT);
	val |= GMAC_DMA_CHAN0_TX_CONTROL_OSP;
	if (sc->tso)
		val |= GMAC_DMA_TX_CONTROL_TSE;
	WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_TX_CONTROL), val);
	val = RD4(sc, DMA_REG(q, GMAC_DMA_CHAN0_RX_CONTROL));
	if (sc->rxpbl > 0)
		val |= (sc->rxpbl << GMAC_DMA_CHAN0_TXRX_PBL_SHIFT);
	val &= ~GMAC_DMA_CHAN0_RX_CONTROL_RBSZ_MASK;
	val |= RX_BUF_SIZE << GMAC_DMA_CHAN0_RX_CONTROL_RBSZ_SHIFT;
	WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_RX_CONTROL), val);

	/* Configure operation modes */
	if (sc->thresh_dma_mode) {
		mtl_tx_val = sc->ttc;
		mtl_rx_val = sc->rtc;
	} else {
		mtl_tx_val = GMAC_MTL_TXQ0_OPERATION_MODE_TSF;
		mtl_rx_val = GMAC_MTL_RXQ0_OPERATION_MODE_RSF;
	}

	/* A single store-and-forward queue also needs a full frame. */
	if (sc->txfifo != 0)
		mtl_tx_val |= (sc->txfifo - 1) << GMAC_MTL_TQS_SHIFT;
	/* Pass checksum failures to software for validation. */
	if ((if_getcapabilities(sc->ifp) & EQOS_RXCSUM) != 0)
		mtl_rx_val |= GMAC_MTL_RXQ0_OPERATION_MODE_DIS_TCP_EF;
	if (sc->rxfifo != 0)
		mtl_rx_val |= (sc->rxfifo - 1) << GMAC_MTL_RQS_SHIFT;
	/*
	 * Leave room for two more frames when requesting PAUSE, or one
	 * on a 4 KiB FIFO.  The MAC gates transmission on negotiated PAUSE.
	 */
	if (sc->rxfifo >= 8192 / GMAC_MTL_FIFO_UNIT)
		mtl_rx_val |= GMAC_MTL_RXQ0_OPERATION_MODE_EHFC |
		    GMAC_MTL_RXQ_RFA_3072 | GMAC_MTL_RXQ_RFD_4608;
	else if (sc->rxfifo >= 4096 / GMAC_MTL_FIFO_UNIT)
		mtl_rx_val |= GMAC_MTL_RXQ0_OPERATION_MODE_EHFC |
		    GMAC_MTL_RXQ_RFA_1536 | GMAC_MTL_RXQ_RFD_2560;
	if (sc->nqueues > 1)
		WR4(sc, MTL_REG(q, GMAC_MTL_TXQ0_WEIGHT), 0x10 + q->index);
	WR4(sc, MTL_REG(q, GMAC_MTL_TXQ0_OPERATION_MODE),
	    mtl_tx_val |
	    GMAC_MTL_TXQ0_OPERATION_MODE_TXQEN_EN);
	WR4(sc, MTL_REG(q, GMAC_MTL_RXQ0_OPERATION_MODE),
	    mtl_rx_val |
	    GMAC_MTL_RXQ0_OPERATION_MODE_FEP |
	    GMAC_MTL_RXQ0_OPERATION_MODE_FUP);
}

static void
eqos_init(void *if_softc)
{
	struct eqos_softc *sc = if_softc;
	if_t ifp = sc->ifp;
	struct mii_data *mii = device_get_softc(sc->miibus);
	struct eqos_queue *q;
	uint32_t val, enable, map, prio;
	u_int i, shift;

	EQOS_LOCK(sc);
	if ((if_getdrvflags(ifp) & IFF_DRV_RUNNING) != 0) {
		EQOS_UNLOCK(sc);
		return;
	}

	if (sc->reset_pending && eqos_reset_queues(sc) != 0) {
		device_printf(sc->dev, "DMA reset timed out\n");
		EQOS_UNLOCK(sc);
		return;
	}
	eqos_ptp_start(sc);
	enable = map = prio = 0;
	for (i = 0; i < sc->nqueues; i++) {
		q = &sc->queues[i];
		eqos_init_queue(q);
		enable |= GMAC_RXQ_CTRL0_EN_DCB << (2 * i);
		if (sc->nqueues == 1)
			continue;
		/* Route each DCB queue to the corresponding DMA channel. */
		shift = 8 * (i % 4);
		map |= i << shift;
		prio |= (1U << i) << shift;
		if (i % 4 == 3 || i + 1 == sc->nqueues) {
			WR4(sc, GMAC_MTL_RXQ_DMA_MAP(i), map);
			WR4(sc, GMAC_RXQ_PRIORITY(i), prio);
			map = prio = 0;
		}
	}

	eqos_setup_rxfilter(sc);

	WR4(sc, GMAC_MAC_1US_TIC_COUNTER, (sc->csr_clock / 1000000) - 1);

	/* Disable counters */
	WR4(sc, GMAC_MMC_CONTROL,
	    GMAC_MMC_CONTROL_CNTFREEZ |
	    GMAC_MMC_CONTROL_CNTPRST |
	    GMAC_MMC_CONTROL_CNTPRSTLVL);

	/* set RX queue mode. must be in DCB mode. */
	if (sc->nqueues == 1)
		enable |= GMAC_RXQ_CTRL0_EN_MASK << 16;
	WR4(sc, GMAC_RXQ_CTRL0, enable);
	for (i = 0; i < sc->nqueues; i++) {
		q = &sc->queues[i];
		val = RD4(sc, DMA_REG(q, GMAC_DMA_CHAN0_TX_CONTROL));
		WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_TX_CONTROL),
		    val | GMAC_DMA_CHAN0_TX_CONTROL_START);
		val = RD4(sc, DMA_REG(q, GMAC_DMA_CHAN0_RX_CONTROL));
		WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_RX_CONTROL),
		    val | GMAC_DMA_CHAN0_RX_CONTROL_START);
	}

	/* Enable transmitter and receiver */
	val = RD4(sc, GMAC_MAC_CONFIGURATION);
	if ((if_getcapabilities(ifp) & EQOS_RXCSUM) != 0)
		val = eqos_rx_csum_config(val, if_getcapenable(ifp));
	val |= GMAC_MAC_CONFIGURATION_BE;
	val |= GMAC_MAC_CONFIGURATION_JD;
	val |= GMAC_MAC_CONFIGURATION_JE;
	val |= GMAC_MAC_CONFIGURATION_DCRS;
	val |= GMAC_MAC_CONFIGURATION_TE;
	val |= GMAC_MAC_CONFIGURATION_RE;
	WR4(sc, GMAC_MAC_CONFIGURATION, val);

	for (i = 0; i < sc->nqueues; i++)
		eqos_enable_intr(&sc->queues[i]);

	if_setdrvflagbits(ifp, IFF_DRV_RUNNING, IFF_DRV_OACTIVE);

	mii_mediachg(mii);
	callout_reset(&sc->callout, hz, eqos_tick, sc);

	EQOS_UNLOCK(sc);
}

static void
eqos_start_locked(if_t ifp)
{
	struct eqos_softc *sc = if_getsoftc(ifp);
	struct mbuf *m;
	struct eqos_queue *q;
	u_int i, pending = 0;
	bool stamp;
	int error;

	if (!sc->link_up)
		return;

	if ((if_getdrvflags(ifp) & (IFF_DRV_RUNNING|IFF_DRV_OACTIVE)) !=
	    IFF_DRV_RUNNING)
		return;

	while ((m = if_dequeue(ifp)) != NULL) {
		i = M_HASHTYPE_GET(m) == M_HASHTYPE_NONE ? 0 :
		    m->m_pkthdr.flowid % sc->nqueues;
		q = &sc->queues[i];
		if (TX_QUEUED(q->tx.head, q->tx.tail) >=
		    TX_DESC_COUNT - TX_MAX_SEGS - (sc->tso ? TX_TSO_EXTRA : 0)) {
			if_sendq_prepend(ifp, m);
			if_setdrvflagbits(ifp, IFF_DRV_OACTIVE, 0);
			break;
		}

		/* A TSO buffer represents multiple wire packets. */
		stamp = sc->ptp != NULL && eqos_ptp_tx_requested(sc) &&
		    (m->m_pkthdr.csum_flags & CSUM_TSO) == 0;
		error = eqos_setup_txbuf(q, &m, stamp);
		if (error != 0) {
			/* An idle ring cannot generate a completion to wake us. */
			if (error == EINVAL || q->tx.head == q->tx.tail) {
				if_inc_counter(ifp, IFCOUNTER_OERRORS, 1);
				m_freem(m);
				continue;
			}
			if_sendq_prepend(ifp, m);
			if_setdrvflagbits(ifp, IFF_DRV_OACTIVE, 0);
			break;
		}
		if (!stamp)
			bpf_mtap_if(ifp, m);
		pending |= 1U << i;
	}

	for (i = 0; i < sc->nqueues; i++) {
		if ((pending & (1U << i)) == 0)
			continue;
		q = &sc->queues[i];
		bus_dmamap_sync(q->tx.desc_tag, q->tx.desc_map,
		    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);

		/* Start and run TX DMA */
		WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_TX_END_ADDR),
		    (uint32_t)q->tx.desc_ring_paddr + DESC_OFFSET(q->tx.head));
		q->tx_watchdog = EQOS_WATCHDOG_TIMEOUT_SECS;
	}
}

static void
eqos_start(if_t ifp)
{
	struct eqos_softc *sc = if_getsoftc(ifp);

	EQOS_LOCK(sc);
	eqos_start_locked(ifp);
	EQOS_UNLOCK(sc);
}

static void
eqos_stop_queue(struct eqos_queue *q)
{
	struct eqos_softc *sc = q->sc;
	uint32_t val;
	int retry;

	eqos_disable_intr(q);
	/* Stop receive DMA */
	val = RD4(sc, DMA_REG(q, GMAC_DMA_CHAN0_RX_CONTROL));
	val &= ~GMAC_DMA_CHAN0_RX_CONTROL_START;
	WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_RX_CONTROL), val);

	/* Stop transmit DMA */
	val = RD4(sc, DMA_REG(q, GMAC_DMA_CHAN0_TX_CONTROL));
	val &= ~GMAC_DMA_CHAN0_TX_CONTROL_START;
	WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_TX_CONTROL), val);

	/* Flush data in the TX FIFO */
	val = RD4(sc, MTL_REG(q, GMAC_MTL_TXQ0_OPERATION_MODE));
	val |= GMAC_MTL_TXQ0_OPERATION_MODE_FTQ;
	WR4(sc, MTL_REG(q, GMAC_MTL_TXQ0_OPERATION_MODE), val);
	for (retry = 10000; retry > 0; retry--) {
		val = RD4(sc, MTL_REG(q, GMAC_MTL_TXQ0_OPERATION_MODE));
		if (!(val & GMAC_MTL_TXQ0_OPERATION_MODE_FTQ))
			break;
		DELAY(10);
	}
	if (!retry)
		device_printf(sc->dev, "timeout flushing TX queue\n");
}

static int
eqos_stop(struct eqos_softc *sc)
{
	if_t ifp = sc->ifp;
	uint32_t val;
	u_int i;
	int error = 0;

	EQOS_LOCK(sc);

	if_setdrvflagbits(ifp, 0, IFF_DRV_RUNNING | IFF_DRV_OACTIVE);

	callout_stop(&sc->callout);

	/* Disable receiver */
	val = RD4(sc, GMAC_MAC_CONFIGURATION);
	val &= ~GMAC_MAC_CONFIGURATION_RE;
	WR4(sc, GMAC_MAC_CONFIGURATION, val);

	for (i = 0; i < sc->nqueues; i++)
		eqos_stop_queue(&sc->queues[i]);

	/* Disable transmitter */
	val = RD4(sc, GMAC_MAC_CONFIGURATION);
	val &= ~GMAC_MAC_CONFIGURATION_TE;
	WR4(sc, GMAC_MAC_CONFIGURATION, val);

	eqos_ptp_stop(sc);
	if (sc->nqueues > 1 || sc->tso || sc->ptp != NULL) {
		sc->reset_pending = true;
		error = eqos_reset_queues(sc);
	}
	EQOS_UNLOCK(sc);
	return (error);
}

static void
eqos_rx_error(struct eqos_softc *sc, uint32_t status, int length, int capacity)
{
	struct eqos_rx_errors *e = &sc->rx_errors;

	/* Only the last descriptor contains the frame error status. */
	if ((status & (EQOS_RDES3_FD | EQOS_RDES3_LD)) !=
	    (EQOS_RDES3_FD | EQOS_RDES3_LD)) {
		e->incomplete++;
		if ((status & EQOS_RDES3_LD) == 0)
			return;
	}
	if (length < ETHER_HDR_LEN + ETHER_CRC_LEN || length > capacity) {
		e->last_length = length;
		e->last_capacity = capacity;
		if (length > capacity)
			e->too_long++;
		else
			e->too_short++;
	}
	if ((status & EQOS_RDES3_CRC) != 0)
		e->crc++;
	if ((status & EQOS_RDES3_OE) != 0)
		e->overflow++;
	if ((status & EQOS_RDES3_GP) != 0)
		e->giant++;
	if ((status & EQOS_RDES3_WATCHDOG) != 0)
		e->watchdog++;
	if ((status & EQOS_RDES3_RE) != 0)
		e->receive++;
	if ((status & EQOS_RDES3_DRIBBLE) != 0)
		e->dribble++;
	if ((status & (EQOS_RDES3_ES | EQOS_RDES3_CRC | EQOS_RDES3_OE |
	    EQOS_RDES3_GP | EQOS_RDES3_WATCHDOG | EQOS_RDES3_RE |
	    EQOS_RDES3_DRIBBLE)) == EQOS_RDES3_ES)
		e->other++;
}

static void
eqos_rx_sysctls(struct eqos_softc *sc)
{
	struct sysctl_ctx_list *ctx;
	struct sysctl_oid *node;

	ctx = device_get_sysctl_ctx(sc->dev);
	if ((if_getcapabilities(sc->ifp) & EQOS_RXCSUM) != 0) {
		SYSCTL_ADD_U64(ctx,
		    SYSCTL_CHILDREN(device_get_sysctl_tree(sc->dev)), OID_AUTO,
		    "rx_ipv4_checksums", CTLFLAG_RD, &sc->rx_ipv4_checksums,
		    0, "IPv4 checksums verified by the MAC");
		SYSCTL_ADD_U64(ctx,
		    SYSCTL_CHILDREN(device_get_sysctl_tree(sc->dev)), OID_AUTO,
		    "rx_transport_checksums", CTLFLAG_RD,
		    &sc->rx_transport_checksums, 0,
		    "TCP and UDP checksums verified by the MAC");
	}
	node = SYSCTL_ADD_NODE(ctx,
	    SYSCTL_CHILDREN(device_get_sysctl_tree(sc->dev)), OID_AUTO,
	    "rx_errors", CTLFLAG_RD | CTLFLAG_MPSAFE, NULL,
	    "Receive error counters");
#define	EQOS_RX_STAT(name, desc)					\
	SYSCTL_ADD_U64(ctx, SYSCTL_CHILDREN(node), OID_AUTO, #name,	\
	    CTLFLAG_RD, &sc->rx_errors.name, 0, desc)
	EQOS_RX_STAT(crc, "Frames with a CRC error");
	EQOS_RX_STAT(overflow, "Frames with a receive FIFO overflow");
	EQOS_RX_STAT(giant, "Giant frames");
	EQOS_RX_STAT(watchdog, "Receive watchdog timeouts");
	EQOS_RX_STAT(receive, "Frames with a receive error indication");
	EQOS_RX_STAT(dribble, "Frames with a dribble error");
	EQOS_RX_STAT(too_short, "Frames shorter than the header and FCS");
	EQOS_RX_STAT(too_long, "Frames larger than the receive buffer");
	EQOS_RX_STAT(incomplete, "Incomplete frame descriptors");
	EQOS_RX_STAT(other, "Other receive error indications");
#undef EQOS_RX_STAT
	SYSCTL_ADD_UINT(ctx, SYSCTL_CHILDREN(node), OID_AUTO, "last_length",
	    CTLFLAG_RD, &sc->rx_errors.last_length, 0,
	    "Length reported for the last invalid frame in bytes");
	SYSCTL_ADD_UINT(ctx, SYSCTL_CHILDREN(node), OID_AUTO, "last_capacity",
	    CTLFLAG_RD, &sc->rx_errors.last_capacity, 0,
	    "Buffer size for the last invalid frame in bytes");
}

static bool
eqos_rxintr(struct eqos_queue *q)
{
	struct eqos_softc *sc = q->sc;
	if_t ifp = sc->ifp;
	struct eqos_bufmap *slot;
	struct mbuf *m, *replacement;
	uint32_t rdes3;
	int head, length;
	u_int n;

	EQOS_ASSERT_LOCKED(sc);
	for (n = 0; n < EQOS_RX_BUDGET; n++) {
		if ((if_getdrvflags(ifp) & IFF_DRV_RUNNING) == 0)
			return (false);
		bus_dmamap_sync(q->rx.desc_tag, q->rx.desc_map,
		    BUS_DMASYNC_POSTREAD | BUS_DMASYNC_POSTWRITE);
		head = q->rx.head;
		rdes3 = eqos_desc_status(&q->rx.desc_ring[head]);
		if ((rdes3 & EQOS_RDES3_OWN) != 0)
			return (false);

		slot = &q->rx.buf_map[head];
		m = slot->mbuf;
		bus_dmamap_sync(q->rx.buf_tag, slot->map, BUS_DMASYNC_POSTREAD);
		length = rdes3 & EQOS_RDES3_LENGTH_MASK;
		if ((rdes3 & EQOS_RDES3_CONTEXT) != 0) {
			/* Recycle the unused buffer without counting a frame. */
			m = NULL;
		} else if ((rdes3 & (EQOS_RDES3_ES |
		    EQOS_RDES3_CRC | EQOS_RDES3_GP | EQOS_RDES3_RE |
		    EQOS_RDES3_OE)) != 0 ||
		    (rdes3 & (EQOS_RDES3_FD | EQOS_RDES3_LD)) !=
		    (EQOS_RDES3_FD | EQOS_RDES3_LD) ||
		    length < ETHER_HDR_LEN + ETHER_CRC_LEN || length > m->m_len) {
			eqos_rx_error(sc, rdes3, length, m->m_len);
			if_inc_counter(ifp, IFCOUNTER_IERRORS, 1);
			m = NULL;
		} else {
			replacement = eqos_alloc_mbufcl(sc);
			if (replacement == NULL ||
			    eqos_setup_rxbuf(q, head, replacement) != 0) {
				if (replacement != NULL)
					m_freem(replacement);
				if_inc_counter(ifp, IFCOUNTER_IQDROPS, 1);
				m = NULL;
			}
		}

		/* On a drop, give the original mapping back to the device. */
		if (m == NULL) {
			bus_dmamap_sync(q->rx.buf_tag, slot->map,
			    BUS_DMASYNC_PREREAD);
			eqos_setup_rxdesc(q, head, slot->addr);
		}
		WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_RX_END_ADDR),
		    (uint32_t)q->rx.desc_ring_paddr + DESC_OFFSET(head));
		q->rx.head = RX_NEXT(head);
		if (m == NULL)
			continue;

		m->m_pkthdr.rcvif = ifp;
		m->m_pkthdr.len = m->m_len = length - ETHER_CRC_LEN;
		m->m_nextpkt = NULL;
		if_inc_counter(ifp, IFCOUNTER_IPACKETS, 1);
		EQOS_UNLOCK(sc);
		if_input(ifp, m);
		EQOS_LOCK(sc);
	}
	return (true);
}

static void
eqos_txintr(struct eqos_queue *q)
{
	struct eqos_softc *sc = q->sc;
	if_t ifp = sc->ifp;
	struct eqos_bufmap *bmap;
	uint32_t tdes3;

	EQOS_ASSERT_LOCKED(sc);

	bus_dmamap_sync(q->tx.desc_tag, q->tx.desc_map,
	    BUS_DMASYNC_POSTREAD | BUS_DMASYNC_POSTWRITE);
	while (q->tx.tail != q->tx.head) {
		tdes3 = eqos_desc_status(&q->tx.desc_ring[q->tx.tail]);
		if ((tdes3 & EQOS_TDES3_OWN))
			break;

		bmap = &q->tx.buf_map[q->tx.tail];
		if (bmap->mbuf) {
			bus_dmamap_sync(q->tx.buf_tag, bmap->map,
			    BUS_DMASYNC_POSTWRITE);
			bus_dmamap_unload(q->tx.buf_tag, bmap->map);
			if (q->tx_tap[q->tx.tail])
				eqos_ptp_tx(q, tdes3, bmap->mbuf);
			m_freem(bmap->mbuf);
			bmap->mbuf = NULL;
		}

		eqos_setup_txdesc(q, q->tx.tail, 0, 0, 0, 0);

		if_setdrvflagbits(ifp, 0, IFF_DRV_OACTIVE);

		/* Last descriptor in a packet contains DMA status */
		if ((tdes3 & EQOS_TDES3_LD)) {
			if ((tdes3 & EQOS_TDES3_DE)) {
				if_inc_counter(ifp, IFCOUNTER_OERRORS, 1);
			} else if ((tdes3 & EQOS_TDES3_ES)) {
				if_inc_counter(ifp, IFCOUNTER_OERRORS, 1);
			} else {
				if_inc_counter(ifp, IFCOUNTER_OPACKETS, 1);
			}
		}
		q->tx.tail = TX_NEXT(q->tx.tail);
	}
	if (q->tx.tail == q->tx.head)
		q->tx_watchdog = 0;
	eqos_start_locked(sc->ifp);
}

static void
eqos_intr_mtl(struct eqos_queue *q, uint32_t mtl_status)
{
	struct eqos_softc *sc = q->sc;
	uint32_t mtl_istat = 0;

	if (mtl_status & (1U << q->index)) {
		uint32_t mtl_clear = 0;

		mtl_istat = RD4(sc, MTL_REG(q, GMAC_MTL_Q0_INTERRUPT_CTRL_STATUS));
		if ((mtl_istat & GMAC_MTL_Q0_INTERRUPT_CTRL_STATUS_RXOVFIS)) {
			mtl_clear |= GMAC_MTL_Q0_INTERRUPT_CTRL_STATUS_RXOVFIS;
		}
		if ((mtl_istat & GMAC_MTL_Q0_INTERRUPT_CTRL_STATUS_TXUNFIS)) {
			mtl_clear |= GMAC_MTL_Q0_INTERRUPT_CTRL_STATUS_TXUNFIS;
		}
		if (mtl_clear) {
			mtl_clear |= (mtl_istat &
			    (GMAC_MTL_Q0_INTERRUPT_CTRL_STATUS_RXOIE |
			    GMAC_MTL_Q0_INTERRUPT_CTRL_STATUS_TXUIE));
			WR4(sc, MTL_REG(q, GMAC_MTL_Q0_INTERRUPT_CTRL_STATUS), mtl_clear);
		}
	}
	if (bootverbose)
		device_printf(sc->dev, "MTL status %#x, queue %u status %#x\n",
		    mtl_status, q->index, mtl_istat);
}

static void
eqos_tick(void *softc)
{
	struct eqos_softc *sc = softc;
	struct mii_data *mii = device_get_softc(sc->miibus);
	bool link_status;

	EQOS_ASSERT_LOCKED(sc);

	for (u_int i = 0; i < sc->nqueues; i++) {
		struct eqos_queue *q = &sc->queues[i];

		if (q->tx_watchdog > 0 && --q->tx_watchdog == 0) {
			device_printf(sc->dev, "TX queue %u timed out\n", i);
			eqos_txintr(q);
		}
	}

	link_status = sc->link_up;
	mii_tick(mii);
	if (sc->link_up && !link_status)
		eqos_start_locked(sc->ifp);

	callout_reset(&sc->callout, hz, eqos_tick, sc);
}

static void
eqos_intr(void *arg)
{
	struct eqos_softc *sc = arg;
	struct eqos_queue *q;
	uint32_t mac_status, mtl_status, dma_status, rx_tx_status;
	u_int i, pending;

	mac_status = RD4(sc, GMAC_MAC_INTERRUPT_STATUS);
	mac_status &= RD4(sc, GMAC_MAC_INTERRUPT_ENABLE);

	if (mac_status)
		device_printf(sc->dev, "MAC interrupt\n");

	mtl_status = RD4(sc, GMAC_MTL_INTERRUPT_STATUS);
	EQOS_LOCK(sc);
	for (i = 0; i < sc->nqueues; i++) {
		if (mtl_status & (1U << i))
			eqos_intr_mtl(&sc->queues[i], mtl_status);
	}

	/*
	 * Input may generate replies on any TX queue. Revisit completions
	 * between RX batches, even if a busy ring never becomes empty.
	 * Keep polling each unfinished ring after acknowledging its IRQ.
	 */
	pending = 0;
	do {
		for (i = 0; i < sc->nqueues; i++) {
			q = &sc->queues[i];
			dma_status = RD4(sc, DMA_REG(q, GMAC_DMA_CHAN0_STATUS));
			dma_status &= RD4(sc,
			    DMA_REG(q, GMAC_DMA_CHAN0_INTR_ENABLE));
			if (dma_status != 0)
				WR4(sc, DMA_REG(q, GMAC_DMA_CHAN0_STATUS),
				    dma_status);
			if ((dma_status & GMAC_DMA_CHAN0_STATUS_TI) != 0)
				eqos_txintr(q);
			if ((dma_status & GMAC_DMA_CHAN0_STATUS_RI) != 0)
				pending |= 1U << i;
			if ((pending & (1U << i)) != 0 && !eqos_rxintr(q))
				pending &= ~(1U << i);
		}
	} while (pending != 0);
	EQOS_UNLOCK(sc);

	if ((rx_tx_status = RD4(sc, GMAC_MAC_RX_TX_STATUS)))
		device_printf(sc->dev, "RX/TX status interrupt\n");
}

static void
eqos_hwassist(if_t ifp)
{
	uint32_t assist = 0;

	if (if_getcapenable(ifp) & IFCAP_TXCSUM)
		assist |= CSUM_IP | CSUM_DELAY_DATA;
	if (if_getcapenable(ifp) & IFCAP_TXCSUM_IPV6)
		assist |= CSUM_DELAY_DATA_IPV6;
	if (if_getcapenable(ifp) & IFCAP_TSO4)
		assist |= CSUM_IP_TSO;
	if (if_getcapenable(ifp) & IFCAP_TSO6)
		assist |= CSUM_IP6_TSO;
	if_sethwassist(ifp, assist);
}

static int
eqos_ioctl(if_t ifp, u_long cmd, caddr_t data)
{
	struct eqos_softc *sc = if_getsoftc(ifp);
	struct ifreq *ifr = (struct ifreq *)data;
	struct mii_data *mii;
	int flags, mask;
	int error = 0;

	switch (cmd) {
	case SIOCSIFFLAGS:
		if (if_getflags(ifp) & IFF_UP) {
			if (if_getdrvflags(ifp) & IFF_DRV_RUNNING) {
				EQOS_LOCK(sc);
				flags = if_getflags(ifp) ^ sc->rx_filter_flags;
				if ((flags & (IFF_PROMISC | IFF_ALLMULTI)) != 0)
					eqos_setup_rxfilter(sc);
				EQOS_UNLOCK(sc);
			} else {
				eqos_init(sc);
			}
		} else {
			if (if_getdrvflags(ifp) & IFF_DRV_RUNNING)
				error = eqos_stop(sc);
		}
		break;

	case SIOCADDMULTI:
	case SIOCDELMULTI:
		if (if_getdrvflags(ifp) & IFF_DRV_RUNNING) {
			EQOS_LOCK(sc);
			eqos_setup_rxfilter(sc);
			EQOS_UNLOCK(sc);
		}
		break;

	case SIOCSIFMEDIA:
	case SIOCGIFMEDIA:
		mii = device_get_softc(sc->miibus);
		error = ifmedia_ioctl(ifp, ifr, &mii->mii_media, cmd);
		break;

	case SIOCSIFCAP:
		mask = ifr->ifr_reqcap & if_getcapabilities(ifp);
		if ((mask & IFCAP_TXCSUM) == 0)
			mask &= ~IFCAP_TSO4;
		if ((mask & IFCAP_TXCSUM_IPV6) == 0)
			mask &= ~IFCAP_TSO6;
		EQOS_LOCK(sc);
		if (((mask ^ if_getcapenable(ifp)) & IFCAP_HWRXTSTMP) != 0 &&
		    (if_getdrvflags(ifp) & IFF_DRV_RUNNING) != 0)
			error = eqos_ptp_enable_rx(sc,
			    (mask & IFCAP_HWRXTSTMP) != 0);
		if (error == 0 && ((mask ^ if_getcapenable(ifp)) &
		    EQOS_RXCSUM) != 0 &&
		    (if_getdrvflags(ifp) & IFF_DRV_RUNNING) != 0) {
			uint32_t conf = RD4(sc, GMAC_MAC_CONFIGURATION);

			WR4(sc, GMAC_MAC_CONFIGURATION,
			    eqos_rx_csum_config(conf, mask));
		}
		if (error == 0) {
			if_setcapenable(ifp, mask);
			eqos_hwassist(ifp);
		}
		EQOS_UNLOCK(sc);
		break;

	default:
		error = ether_ioctl(ifp, cmd, data);
		break;
	}

	return (error);
}

static void
eqos_get_eaddr(struct eqos_softc *sc, uint8_t *eaddr)
{
	uint32_t maclo, machi;

	maclo = htobe32(RD4(sc, GMAC_MAC_ADDRESS0_LOW));
	machi = htobe16(RD4(sc, GMAC_MAC_ADDRESS0_HIGH) & 0xFFFF);

	/* if no valid MAC address generate random */
	if (maclo == 0xffffffff && machi == 0xffff) {
		maclo = 0xf2 | (arc4random() & 0xffff0000);
		machi = arc4random() & 0x0000ffff;
	}
	eaddr[0] = maclo & 0xff;
	eaddr[1] = (maclo >> 8) & 0xff;
	eaddr[2] = (maclo >> 16) & 0xff;
	eaddr[3] = (maclo >> 24) & 0xff;
	eaddr[4] = machi & 0xff;
	eaddr[5] = (machi >> 8) & 0xff;
}

static void
eqos_axi_configure(struct eqos_softc *sc)
{
	uint32_t val;

	val = RD4(sc, GMAC_DMA_SYSBUS_MODE);
	if (sc->dma_limit > BUS_SPACE_MAXADDR_32BIT)
		val |= GMAC_DMA_SYSBUS_MODE_EAME;

	/* Max Write Outstanding Req Limit */
	val &= ~GMAC_DMA_SYSBUS_MODE_WR_OSR_LMT_MASK;
	val |= (sc->axi_wr_limit << GMAC_DMA_SYSBUS_MODE_WR_OSR_LMT_SHIFT) &
	    GMAC_DMA_SYSBUS_MODE_WR_OSR_LMT_MASK;

	/* Max Read Outstanding Req Limit */
	val &= ~GMAC_DMA_SYSBUS_MODE_RD_OSR_LMT_MASK;
	val |= (sc->axi_rd_limit << GMAC_DMA_SYSBUS_MODE_RD_OSR_LMT_SHIFT) &
	    GMAC_DMA_SYSBUS_MODE_RD_OSR_LMT_MASK;

	if (sc->aal)
		val |= GMAC_DMA_SYSBUS_MODE_AAL;
	if (sc->bursts != 0) {
		val &= ~GMAC_DMA_SYSBUS_MODE_BLEN_MASK;
		val |= sc->bursts;
	} else {
		val |= GMAC_DMA_SYSBUS_MODE_BLEN16 |
		    GMAC_DMA_SYSBUS_MODE_BLEN8 | GMAC_DMA_SYSBUS_MODE_BLEN4;
	}

	/* Fixed Burst Length */
	val |= GMAC_DMA_SYSBUS_MODE_MB;

	WR4(sc, GMAC_DMA_SYSBUS_MODE, val);
}

static void
eqos_get1paddr(void *arg, bus_dma_segment_t *segs, int nsegs, int error)
{

	if (!error)
		*(bus_addr_t *)arg = segs[0].ds_addr;
}

static int
eqos_setup_dma(struct eqos_queue *q)
{
	struct eqos_softc *sc = q->sc;
	struct mbuf *m;
	int error, i;

	/* Set up TX descriptor ring, descriptors, and dma maps */
	error = bus_dma_tag_create(
	    bus_get_dma_tag(sc->dev),		/* Parent tag */
	    DESC_ALIGN, DESC_BOUNDARY,		/* alignment, boundary */
	    sc->dma_limit,			/* lowaddr */
	    BUS_SPACE_MAXADDR,			/* highaddr */
	    NULL, NULL,				/* filterfunc, filterarg */
	    TX_DESC_SIZE, 1,			/* maxsize, nsegs */
	    TX_DESC_SIZE,			/* maxsegsize */
	    0,					/* flags */
	    NULL, NULL,				/* lockfunc, lockarg */
	    &q->tx.desc_tag);
	if (error != 0) {
		device_printf(sc->dev, "could not create TX ring DMA tag\n");
		return (error);
	}

	error = bus_dmamem_alloc(q->tx.desc_tag,
	    (void**)&q->tx.desc_ring,
	    BUS_DMA_COHERENT | BUS_DMA_WAITOK | BUS_DMA_ZERO,
	    &q->tx.desc_map);
	if (error != 0) {
		device_printf(sc->dev,
		    "could not allocate TX descriptor ring.\n");
		return (error);
	}


	error = bus_dmamap_load(q->tx.desc_tag, q->tx.desc_map,
	    q->tx.desc_ring, TX_DESC_SIZE,
	    eqos_get1paddr, &q->tx.desc_ring_paddr,
	    0);
	if (error != 0) {
		device_printf(sc->dev,
		    "could not load TX descriptor ring map.\n");
		return (error);
	}

	error = bus_dma_tag_create(
	    bus_get_dma_tag(sc->dev),		/* Parent tag */
	    1, 0,				/* alignment, boundary */
	    sc->dma_limit,			/* lowaddr */
	    BUS_SPACE_MAXADDR,			/* highaddr */
	    NULL, NULL,				/* filterfunc, filterarg */
	    MCLBYTES*TX_MAX_SEGS, TX_MAX_SEGS,	/* maxsize, nsegs */
	    MCLBYTES,				/* maxsegsize */
	    0,					/* flags */
	    NULL, NULL,				/* lockfunc, lockarg */
	    &q->tx.buf_tag);
	if (error != 0) {
		device_printf(sc->dev, "could not create TX buffer DMA tag.\n");
		return (error);
	}

	for (i = 0; i < TX_DESC_COUNT; i++) {
		if ((error = bus_dmamap_create(q->tx.buf_tag, 0,
		    &q->tx.buf_map[i].map))) {
			device_printf(sc->dev, "cannot create TX buffer map\n");
			return (error);
		}
	}

	/* Set up RX descriptor ring, descriptors, dma maps, and mbufs */
	error = bus_dma_tag_create(
	    bus_get_dma_tag(sc->dev),		/* Parent tag */
	    DESC_ALIGN, DESC_BOUNDARY,		/* alignment, boundary */
	    sc->dma_limit,			/* lowaddr */
	    BUS_SPACE_MAXADDR,			/* highaddr */
	    NULL, NULL,				/* filterfunc, filterarg */
	    RX_DESC_SIZE, 1,			/* maxsize, nsegs */
	    RX_DESC_SIZE,			/* maxsegsize */
	    0,					/* flags */
	    NULL, NULL,				/* lockfunc, lockarg */
	    &q->rx.desc_tag);
	if (error != 0) {
		device_printf(sc->dev, "could not create RX ring DMA tag.\n");
		return (error);
	}

	error = bus_dmamem_alloc(q->rx.desc_tag,
	    (void **)&q->rx.desc_ring,
	    BUS_DMA_COHERENT | BUS_DMA_WAITOK | BUS_DMA_ZERO,
	    &q->rx.desc_map);
	if (error != 0) {
		device_printf(sc->dev,
		    "could not allocate RX descriptor ring.\n");
		return (error);
	}

	error = bus_dmamap_load(q->rx.desc_tag, q->rx.desc_map,
	    q->rx.desc_ring, RX_DESC_SIZE,
	    eqos_get1paddr, &q->rx.desc_ring_paddr,
	    0);
	if (error != 0) {
		device_printf(sc->dev,
		    "could not load RX descriptor ring map.\n");
		return (error);
	}

	error = bus_dma_tag_create(
	    bus_get_dma_tag(sc->dev),		/* Parent tag */
	    1, 0,				/* alignment, boundary */
	    sc->dma_limit,			/* lowaddr */
	    BUS_SPACE_MAXADDR,			/* highaddr */
	    NULL, NULL,				/* filterfunc, filterarg */
	    MCLBYTES, 1,			/* maxsize, nsegs */
	    MCLBYTES,				/* maxsegsize */
	    0,					/* flags */
	    NULL, NULL,				/* lockfunc, lockarg */
	    &q->rx.buf_tag);
	if (error != 0) {
		device_printf(sc->dev, "could not create RX buf DMA tag.\n");
		return (error);
	}

	error = bus_dmamap_create(q->rx.buf_tag, 0, &q->rx_spare);
	if (error != 0)
		return (error);
	for (i = 0; i < RX_DESC_COUNT; i++) {
		if ((error = bus_dmamap_create(q->rx.buf_tag, 0,
		    &q->rx.buf_map[i].map))) {
			device_printf(sc->dev, "cannot create RX buffer map\n");
			return (error);
		}
		if (!(m = eqos_alloc_mbufcl(sc))) {
			device_printf(sc->dev, "cannot allocate RX mbuf\n");
			return (ENOMEM);
		}
		if ((error = eqos_setup_rxbuf(q, i, m))) {
			m_freem(m);
			device_printf(sc->dev, "cannot create RX buffer\n");
			return (error);
		}
	}

	if (bootverbose)
		device_printf(sc->dev, "TX ring @ 0x%lx, RX ring @ 0x%lx\n",
		    q->tx.desc_ring_paddr, q->rx.desc_ring_paddr);
	return (0);
}

int
eqos_attach(device_t dev)
{
	struct eqos_softc *sc = device_get_softc(dev);
	if_t ifp;
	uint32_t ver;
	uint8_t eaddr[ETHER_ADDR_LEN];
	u_int userver, snpsver;
	int error;
	int n;

	/* default values */
	sc->dma_limit = BUS_SPACE_MAXADDR_32BIT;
	sc->phy_addr = MII_PHY_ANY;
	sc->nqueues = 1;
	sc->axi_wr_limit = 3;
	sc->axi_rd_limit = 7;
	sc->thresh_dma_mode = false;
	sc->pblx8 = true;
	sc->txpbl = 0;
	sc->rxpbl = 0;
	sc->ttc = 0x10;
	sc->rtc = 0;

	/* setup resources */
	if (bus_alloc_resources(dev, eqos_spec, sc->res)) {
		device_printf(dev, "Could not allocate resources\n");
		bus_release_resources(dev, eqos_spec, sc->res);
		return (ENXIO);
	}

	if ((error = IF_EQOS_INIT(dev)))
		goto fail_res;
	if (sc->nqueues == 0 || sc->nqueues > EQOS_MAX_QUEUES) {
		error = EINVAL;
		goto fail_res;
	}

	sc->dev = dev;
	ver  = RD4(sc, GMAC_MAC_VERSION);
	userver = (ver & GMAC_MAC_VERSION_USERVER_MASK) >>
	    GMAC_MAC_VERSION_USERVER_SHIFT;
	snpsver = ver & GMAC_MAC_VERSION_SNPSVER_MASK;

	if (snpsver != 0x51 && snpsver != 0x52 &&
	    (sc->platform_version == 0 || snpsver != sc->platform_version)) {
		device_printf(dev, "EQOS version 0x%02x not supported\n",
		    snpsver);
		error = ENXIO;
		goto fail_res;
	}

	for (n = 0; n < 4; n++)
		sc->hw_feature[n] = RD4(sc, GMAC_MAC_HW_FEATURE(n));

	if (bootverbose) {
		device_printf(dev, "DesignWare EQOS ver 0x%02x (0x%02x)\n",
		    snpsver, userver);
		device_printf(dev, "hw features %08x %08x %08x %08x\n",
		    sc->hw_feature[0], sc->hw_feature[1],
		    sc->hw_feature[2], sc->hw_feature[3]);
	}

	mtx_init(&sc->lock, "eqos lock", MTX_NETWORK_LOCK, MTX_DEF);
	callout_init_mtx(&sc->callout, &sc->lock, 0);

	if (ETHER_IS_ZERO(sc->mac))
		eqos_get_eaddr(sc, eaddr);
	else
		memcpy(eaddr, sc->mac, sizeof(eaddr));
	if (bootverbose)
		device_printf(sc->dev, "Ethernet address %6D\n", eaddr, ":");

	/* Soft reset EMAC core */
	if ((error = eqos_reset(sc))) {
		device_printf(sc->dev, "reset timeout!\n");
		goto fail;
	}

	/* Configure AXI Bus mode parameters */
	sc->tso = sc->tso && (sc->hw_feature[0] & GMAC_HW_FEATURE0_TXCOSEL) &&
	    (sc->hw_feature[1] & GMAC_HW_FEATURE1_TSOEN);
	eqos_axi_configure(sc);

	/* Setup DMA descriptors */
	if (sc->nqueues > 1) {
		uint32_t feat = sc->hw_feature[2];
		u_int txsz = (sc->hw_feature[1] >> 6) & 31;
		u_int rxsz = sc->hw_feature[1] & 31;

		/* Feature 2 reports counts minus one for queues and channels. */
		sc->nqueues = MIN(sc->nqueues, (feat & 15) + 1);
		sc->nqueues = MIN(sc->nqueues, ((feat >> 6) & 15) + 1);
		sc->nqueues = MIN(sc->nqueues, ((feat >> 12) & 15) + 1);
		sc->nqueues = MIN(sc->nqueues, ((feat >> 18) & 15) + 1);
		/* Hardware reports log2 of 128-byte units. MTL uses 256. */
		if (txsz > 16 || rxsz > 16) {
			error = EINVAL;
			goto fail;
		}
		sc->txfifo = (1U << txsz) / (2 * sc->nqueues);
		sc->rxfifo = (1U << rxsz) / (2 * sc->nqueues);
		if (sc->txfifo == 0 || sc->rxfifo == 0 ||
		    sc->txfifo > 512 || sc->rxfifo > 1024) {
			error = EINVAL;
			goto fail;
		}
	}
	sc->queues = mallocarray(sc->nqueues, sizeof(*sc->queues),
	    M_DEVBUF, M_WAITOK | M_ZERO);
	for (n = 0; n < sc->nqueues; n++) {
		sc->queues[n].sc = sc;
		sc->queues[n].index = n;
		error = eqos_setup_dma(&sc->queues[n]);
		if (error != 0)
			goto fail;
	}

	error = bus_setup_intr(dev, sc->res[EQOS_RES_IRQ0], EQOS_INTR_FLAGS,
	    NULL, eqos_intr, sc, &sc->irq_handle);
	if (error != 0) {
		device_printf(dev, "unable to setup 1st interrupt\n");
		goto fail;
	}

	/* Setup ethernet interface */
	ifp = sc->ifp = if_alloc(IFT_ETHER);
	if (ifp == NULL) {
		error = ENOMEM;
		goto fail;
	}
	if_setsoftc(ifp, sc);
	if_initname(ifp, device_get_name(sc->dev), device_get_unit(sc->dev));
	if_setflags(sc->ifp, IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST);
	if_setstartfn(ifp, eqos_start);
	if_setioctlfn(ifp, eqos_ioctl);
	if_setinitfn(ifp, eqos_init);
	if_setsendqlen(ifp, TX_DESC_COUNT - 1);
	if_setsendqready(ifp);
	if_setcapabilities(ifp, IFCAP_VLAN_MTU);
	if ((sc->hw_feature[0] & GMAC_HW_FEATURE0_RXCOESEL) != 0)
		if_setcapabilitiesbit(ifp, EQOS_RXCSUM, 0);
	if (sc->tso) {
		if_setcapabilitiesbit(ifp, IFCAP_TXCSUM | IFCAP_TXCSUM_IPV6 |
		    IFCAP_TSO, 0);
		if_sethwtsomax(ifp, IP_MAXPACKET - ETHER_HDR_LEN -
		    ETHER_VLAN_ENCAP_LEN);
		if_sethwtsomaxsegcount(ifp, TX_MAX_SEGS);
		if_sethwtsomaxsegsize(ifp, MCLBYTES);
	}
	if_setcapenable(ifp, if_getcapabilities(ifp));
	eqos_rx_sysctls(sc);
	eqos_ptp_attach(sc);
	eqos_hwassist(ifp);

	/* Attach MII driver */
	if ((error = mii_attach(sc->dev, &sc->miibus, ifp, eqos_media_change,
	    eqos_media_status, BMSR_DEFCAPMASK, sc->phy_addr,
	    MII_OFFSET_ANY, sc->mii_flags | MIIF_DOPAUSE))) {
		device_printf(sc->dev, "PHY attach failed\n");
		goto fail;
	}

	/* Attach ethernet interface */
	ether_ifattach(ifp, eaddr);
	return (0);
fail:
	eqos_detach(dev);
	return (error);
fail_res:
	bus_release_resources(dev, eqos_spec, sc->res);
	return (error);
}

static void
eqos_free_dma(struct eqos_queue *q)
{
	int i;

	if (q->tx.desc_tag) {
		if (q->tx.desc_ring != NULL) {
			bus_dmamap_unload(q->tx.desc_tag, q->tx.desc_map);
			bus_dmamem_free(q->tx.desc_tag, q->tx.desc_ring,
			    q->tx.desc_map);
		}
		bus_dma_tag_destroy(q->tx.desc_tag);
	}
	if (q->tx.buf_tag) {
		for (i = 0; i < TX_DESC_COUNT; i++) {
			if (q->tx.buf_map[i].mbuf != NULL) {
				bus_dmamap_sync(q->tx.buf_tag,
				    q->tx.buf_map[i].map, BUS_DMASYNC_POSTWRITE);
				bus_dmamap_unload(q->tx.buf_tag,
				    q->tx.buf_map[i].map);
				m_freem(q->tx.buf_map[i].mbuf);
			}
			if (q->tx.buf_map[i].map != NULL)
				bus_dmamap_destroy(q->tx.buf_tag,
				    q->tx.buf_map[i].map);
		}
		bus_dma_tag_destroy(q->tx.buf_tag);
	}

	if (q->rx.desc_tag) {
		if (q->rx.desc_ring != NULL) {
			bus_dmamap_unload(q->rx.desc_tag, q->rx.desc_map);
			bus_dmamem_free(q->rx.desc_tag, q->rx.desc_ring,
			    q->rx.desc_map);
		}
		bus_dma_tag_destroy(q->rx.desc_tag);
	}
	if (q->rx.buf_tag) {
		for (i = 0; i < RX_DESC_COUNT; i++) {
			if (q->rx.buf_map[i].mbuf != NULL) {
				bus_dmamap_sync(q->rx.buf_tag,
				    q->rx.buf_map[i].map, BUS_DMASYNC_POSTREAD);
				bus_dmamap_unload(q->rx.buf_tag,
				    q->rx.buf_map[i].map);
				m_freem(q->rx.buf_map[i].mbuf);
			}
			if (q->rx.buf_map[i].map != NULL)
				bus_dmamap_destroy(q->rx.buf_tag,
				    q->rx.buf_map[i].map);
		}
		if (q->rx_spare != NULL)
			bus_dmamap_destroy(q->rx.buf_tag, q->rx_spare);
		bus_dma_tag_destroy(q->rx.buf_tag);
	}
}

int
eqos_detach(device_t dev)
{
	struct eqos_softc *sc = device_get_softc(dev);
	int i;

	if (device_is_attached(dev)) {
		if (eqos_stop(sc) != 0)
			return (EBUSY);
		callout_drain(&sc->callout);
		if_setflagbits(sc->ifp, 0, IFF_UP);
	}
	if (sc->irq_handle != NULL)
		bus_teardown_intr(dev, sc->res[EQOS_RES_IRQ0],
		    sc->irq_handle);
	if (device_is_attached(dev))
		ether_ifdetach(sc->ifp);

	bus_generic_detach(dev);

	eqos_ptp_detach(sc);
	if (sc->ifp)
		if_free(sc->ifp);

	bus_release_resources(dev, eqos_spec, sc->res);

	if (sc->queues != NULL) {
		for (i = 0; i < sc->nqueues; i++)
			eqos_free_dma(&sc->queues[i]);
		free(sc->queues, M_DEVBUF);
		sc->queues = NULL;
	}

	mtx_destroy(&sc->lock);

	return (0);
}


static device_method_t eqos_methods[] = {
	/* Device Interface */
	DEVMETHOD(device_attach,	eqos_attach),
	DEVMETHOD(device_detach,	eqos_detach),

	/* MII Interface */
	DEVMETHOD(miibus_readreg,	eqos_miibus_readreg),
	DEVMETHOD(miibus_writereg,	eqos_miibus_writereg),
	DEVMETHOD(miibus_statchg,	eqos_miibus_statchg),
	DEVMETHOD(miibus_linkchg,	eqos_miibus_linkchg),

	DEVMETHOD_END
};

driver_t eqos_driver = {
	"eqos",
	eqos_methods,
	sizeof(struct eqos_softc),
};

DRIVER_MODULE(miibus, eqos, miibus_driver, 0, 0);
