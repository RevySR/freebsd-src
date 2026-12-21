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
 * $Id: eqos_var.h 1009 2022-11-15 20:17:35Z sos $
 */

/*
 * DesignWare Ethernet Quality-of-Service controller
 */

#ifndef _EQOS_VAR_H
#define	_EQOS_VAR_H

#include <sys/endian.h>
#include <machine/atomic.h>
#include <dev/eqos/if_eqos_reg.h>

#define	EQOS_DMA_DESC_COUNT	256

#define	EQOS_RES_MEM		0
#define	EQOS_RES_IRQ0		1
#define	EQOS_RES_COUNT		2

#define	EQOS_INTR_FLAGS		(INTR_TYPE_NET | INTR_MPSAFE)

struct eqos_dma_desc {
	uint32_t	des0;
	uint32_t	des1;
	uint32_t	des2;
	volatile uint32_t des3;
};
CTASSERT(sizeof(struct eqos_dma_desc) == 16);

/* Ownership and completion status must come from the same DMA update. */
static inline uint32_t
eqos_desc_status(const struct eqos_dma_desc *desc)
{

	return (le32toh(atomic_load_acq_32(&desc->des3)));
}

struct eqos_bufmap {
	bus_addr_t		addr;
	bus_dmamap_t		map;
	struct mbuf		*mbuf;
};

struct eqos_ring {
	bus_dma_tag_t		desc_tag;
	bus_dmamap_t		desc_map;
	struct eqos_dma_desc	*desc_ring;
	bus_addr_t		desc_ring_paddr;

	bus_dma_tag_t		buf_tag;
	struct eqos_bufmap	buf_map[EQOS_DMA_DESC_COUNT];

	u_int			head;
	u_int			tail;
};

#define	EQOS_MAX_QUEUES	8

struct eqos_queue {
	struct eqos_softc	*sc;
	u_int			index;
	int			tx_watchdog;
	struct eqos_ring	tx;
	bool			tx_tap[EQOS_DMA_DESC_COUNT];
	struct eqos_ring	rx;
	bus_dmamap_t		rx_spare;
};

struct eqos_rx_errors {
	uint64_t		crc;
	uint64_t		overflow;
	uint64_t		giant;
	uint64_t		watchdog;
	uint64_t		receive;
	uint64_t		dribble;
	uint64_t		too_short;
	uint64_t		too_long;
	uint32_t		last_length;
	uint32_t		last_capacity;
	uint64_t		incomplete;
	uint64_t		other;
};

struct eqos_softc {
	device_t		dev;
	struct resource 	*res[EQOS_RES_COUNT];
	void			*irq_handle;
#ifdef FDT
	struct syscon		*grf;
	int			grf_offset;
#endif
	bus_addr_t		dma_limit;
	uint8_t			platform_version;
	bool			no_hash;
	uint8_t			mac[6];
	int			mii_flags;
	int			phy_addr;
	uint32_t		axi_wr_limit;
	uint32_t		axi_rd_limit;
	uint32_t		csr_clock;
	uint32_t		csr_clock_range;
	uint32_t		ptp_clock;
	struct eqos_ptp		*ptp;
	uint32_t		hw_feature[4];
	bool			link_up;

	bool			thresh_dma_mode;
	bool			pblx8;
	uint32_t		txpbl;
	uint32_t		rxpbl;
	uint32_t		ttc;
	uint32_t		rtc;

	struct ifnet		*ifp;
	device_t		miibus;
	struct mtx		lock;
	struct callout		callout;

	struct eqos_rx_errors	rx_errors;
	uint64_t		rx_ipv4_checksums;
	uint64_t		rx_transport_checksums;
	struct eqos_queue	*queues;
	u_int			nqueues;
	uint32_t		txfifo;
	uint32_t		rxfifo;
	uint32_t		bursts;
	bool			aal;
	bool			tso;
	bool			reset_pending;
	int			rx_filter_flags;
};

#define	EQOS_WATCHDOG_TIMEOUT_SECS	3

#define	EQOS_LOCK(sc)		mtx_lock(&(sc)->lock)
#define	EQOS_UNLOCK(sc)		mtx_unlock(&(sc)->lock)
#define	EQOS_ASSERT_LOCKED(sc)	mtx_assert(&(sc)->lock, MA_OWNED)

void eqos_ptp_attach(struct eqos_softc *);
void eqos_ptp_detach(struct eqos_softc *);
void eqos_ptp_start(struct eqos_softc *);
void eqos_ptp_stop(struct eqos_softc *);
int eqos_ptp_enable_rx(struct eqos_softc *, bool);
bool eqos_ptp_tx_requested(struct eqos_softc *);
void eqos_ptp_tx(struct eqos_queue *, uint32_t, struct mbuf *);
void eqos_ptp_rx(struct eqos_queue *, int, struct mbuf *);

DECLARE_CLASS(eqos_driver);
int eqos_attach(device_t);
int eqos_detach(device_t);

#endif
