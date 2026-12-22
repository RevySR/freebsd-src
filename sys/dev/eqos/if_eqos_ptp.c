/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/* DesignWare GMAC4 timestamp unit. */
#include "opt_platform.h"
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/endian.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <sys/mbuf.h>
#include <sys/mutex.h>
#include <sys/rman.h>
#include <sys/socket.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <machine/bus.h>

#include <net/if.h>
#include <net/if_var.h>
#include <net/if_media.h>
#include <net/bpf.h>

#include <dev/eqos/if_eqos_var.h>

#define	RD4(sc, o)		bus_read_4(sc->res[EQOS_RES_MEM], (o))
#define	WR4(sc, o, v)		bus_write_4(sc->res[EQOS_RES_MEM], (o), (v))

struct eqos_ptp {
	struct sysctl_ctx_list	ctx;
	uint32_t		increment;
	uint32_t		addend;
	int			ppb;
	bool			running;
	int			tx_bpf;
	uint64_t		tx_timestamps;
	uint64_t		tx_stamp_missed;
	uint64_t		rx_timestamps;
	uint64_t		rx_stamp_missed;
};

#define	EQOS_NSEC		1000000000ULL
#define	EQOS_PTP_CMD_POLLS	10000
#define	EQOS_PTP_CMD_POLL_US	10
#define	EQOS_PTP_RX_POLLS	10
#define	EQOS_PTP_READ_TRIES	3
#define	PTP_BASE	(GMAC_TCR_TSENA | GMAC_TCR_TSCFUPDT | GMAC_TCR_TSCTRLSSR)

/* System and MAC times in nanoseconds, in sampling order. */
struct eqos_ptp_sample {
	uint64_t	before;
	uint64_t	mac;
	uint64_t	after;
};

/*
 * In fine update mode the accumulator advances by the addend on each
 * reference clock edge. Each carry adds the programmed increment in ns.
 * Aim for a carry every two cycles, leaving room for adjustment.
 */
static bool
eqos_ptp_params(uint32_t rate, uint32_t *inc, uint32_t *addend)
{
	uint64_t divisor, value;

	if (rate == 0)
		return (false);
	*inc = MIN(2 * EQOS_NSEC / rate, UINT8_MAX);
	divisor = (uint64_t)*inc * rate;
	if (divisor <= EQOS_NSEC)
		return (false);
	value = ((EQOS_NSEC << 32) + divisor / 2) / divisor;
	if (value > UINT32_MAX)
		return (false);
	*addend = value;
	return (true);
}

static int
eqos_ptp_command(struct eqos_softc *sc, uint32_t cmd)
{
	uint32_t tcr;
	int i;

	bus_barrier(sc->res[EQOS_RES_MEM], GMAC_MAC_TIMESTAMP_CONTROL,
	    GMAC_MAC_TIMESTAMP_ADDEND - GMAC_MAC_TIMESTAMP_CONTROL + 4,
	    BUS_SPACE_BARRIER_WRITE);
	tcr = RD4(sc, GMAC_MAC_TIMESTAMP_CONTROL);
	WR4(sc, GMAC_MAC_TIMESTAMP_CONTROL, tcr | cmd);
	for (i = 0; i < EQOS_PTP_CMD_POLLS; i++) {
		if ((RD4(sc, GMAC_MAC_TIMESTAMP_CONTROL) & cmd) == 0)
			return (0);
		DELAY(EQOS_PTP_CMD_POLL_US);
	}
	return (ETIMEDOUT);
}

static int
eqos_ptp_rate(struct eqos_softc *sc, int ppb)
{
	uint64_t value;

	/* Scale the nominal addend, never an already adjusted value. */
	if (ppb <= -1000000000)
		return (ERANGE);
	value = (uint64_t)sc->ptp->addend * (1000000000LL + ppb);
	value = (value + EQOS_NSEC / 2) / EQOS_NSEC;
	if (value == 0 || value > UINT32_MAX)
		return (ERANGE);
	WR4(sc, GMAC_MAC_TIMESTAMP_ADDEND, (uint32_t)value);
	return (eqos_ptp_command(sc, GMAC_TCR_TSADDREG));
}

static int
eqos_ptp_set(struct eqos_softc *sc, uint64_t ns, bool step, bool subtract)
{
	uint32_t seconds, frac;

	if (ns / EQOS_NSEC > UINT32_MAX)
		return (ERANGE);
	seconds = ns / EQOS_NSEC;
	frac = ns % EQOS_NSEC;
	if (subtract) {
		/* GMAC4 subtracts a two's complement seconds field. */
		seconds = -seconds;
		frac = GMAC_STNSUR_ADDSUB | (EQOS_NSEC - frac);
	}
	WR4(sc, GMAC_MAC_SYS_TIME_SECS_UPDATE, seconds);
	WR4(sc, GMAC_MAC_SYS_TIME_NS_UPDATE, frac);
	return (eqos_ptp_command(sc, step ? GMAC_TCR_TSUPDT : GMAC_TCR_TSINIT));
}

static inline void
eqos_ptp_system_time(clockid_t id, struct bintime *bt)
{

	if (id == CLOCK_REALTIME)
		bintime(bt);
	else
		binuptime(bt);
}

static int
eqos_ptp_sample_clocks(struct eqos_softc *sc, clockid_t id,
    struct eqos_ptp_sample *sample)
{
	struct bintime before, after;
	uint32_t s, ns;
	int i;

	/* Bracket only the subsecond read and retry on a seconds rollover. */
	for (i = 0; i < EQOS_PTP_READ_TRIES; i++) {
		s = RD4(sc, GMAC_MAC_SYSTEM_TIME_SECS);
		eqos_ptp_system_time(id, &before);
		bus_barrier(sc->res[EQOS_RES_MEM], GMAC_MAC_SYSTEM_TIME_NS,
		    sizeof(ns), BUS_SPACE_BARRIER_READ);
		ns = RD4(sc, GMAC_MAC_SYSTEM_TIME_NS);
		bus_barrier(sc->res[EQOS_RES_MEM], GMAC_MAC_SYSTEM_TIME_NS,
		    sizeof(ns), BUS_SPACE_BARRIER_READ);
		eqos_ptp_system_time(id, &after);
		if (s != RD4(sc, GMAC_MAC_SYSTEM_TIME_SECS))
			continue;
		if (ns >= EQOS_NSEC)
			return (EIO);
		sample->before = bintime2ns(&before);
		sample->mac = s * EQOS_NSEC + ns;
		sample->after = bintime2ns(&after);
		return (0);
	}
	return (EAGAIN);
}

static int
eqos_ptp_snapshot(struct eqos_softc *sc, uint64_t *clock, uint64_t *uptime)
{
	struct eqos_ptp_sample sample;
	int error;

	error = eqos_ptp_sample_clocks(sc, CLOCK_MONOTONIC, &sample);
	if (error != 0)
		return (error);
	*clock = sample.mac;
	if (uptime != NULL)
		*uptime = sample.before + (sample.after - sample.before) / 2;
	return (0);
}

/*
 * FreeBSD packet timestamps are relative to boot. Measure the packet
 * age using the MAC clock and subtract it from the sampled uptime.
 */
static bool
eqos_ptp_uptime(struct eqos_softc *sc, uint32_t sec, uint32_t nsec,
    uint64_t *stamp)
{
	uint64_t age, clock, uptime;

	if (nsec >= EQOS_NSEC || !sc->ptp->running ||
	    eqos_ptp_snapshot(sc, &clock, &uptime) != 0)
		return (false);
	age = clock - (sec * EQOS_NSEC + nsec);
	if (clock < sec * EQOS_NSEC + nsec)
		age += EQOS_NSEC << 32;
	/* Reject stale descriptors after a clock step. */
	if (age > EQOS_NSEC * EQOS_WATCHDOG_TIMEOUT_SECS)
		return (false);
	if (sc->ptp->ppb != 0)
		age = age * EQOS_NSEC / (1000000000LL + sc->ptp->ppb);
	if (age > uptime)
		return (false);
	*stamp = uptime - age;
	return (true);
}

static int
eqos_ptp_cross_timestamp_sysctl(SYSCTL_HANDLER_ARGS)
{
	struct eqos_softc *sc = arg1;
	struct eqos_ptp_sample sample;
	int error;

	EQOS_LOCK(sc);
	error = sc->ptp->running ? eqos_ptp_sample_clocks(sc, arg2, &sample) :
	    ENETDOWN;
	EQOS_UNLOCK(sc);
	if (error != 0)
		return (error);
	return (SYSCTL_OUT(req, &sample, sizeof(sample)));
}

static int
eqos_ptp_time_sysctl(SYSCTL_HANDLER_ARGS)
{
	struct eqos_softc *sc = arg1;
	uint64_t ns;
	int error;

	EQOS_LOCK(sc);
	error = sc->ptp->running ? eqos_ptp_snapshot(sc, &ns, NULL) : ENETDOWN;
	EQOS_UNLOCK(sc);
	if (error != 0)
		return (error);
	error = sysctl_handle_64(oidp, &ns, 0, req);
	if (error != 0 || req->newptr == NULL)
		return (error);
	EQOS_LOCK(sc);
	error = sc->ptp->running ? eqos_ptp_set(sc, ns, false, false) :
	    ENETDOWN;
	EQOS_UNLOCK(sc);
	return (error);
}

static int
eqos_ptp_adjust_sysctl(SYSCTL_HANDLER_ARGS)
{
	struct eqos_softc *sc = arg1;
	int64_t delta;
	int error;

	delta = 0;
	error = sysctl_handle_64(oidp, &delta, 0, req);
	if (error != 0 || req->newptr == NULL || delta == 0)
		return (error);
	EQOS_LOCK(sc);
	if (!sc->ptp->running)
		error = ENETDOWN;
	else if (delta < 0)
		error = eqos_ptp_set(sc, -(uint64_t)delta, true, true);
	else
		error = eqos_ptp_set(sc, delta, true, false);
	EQOS_UNLOCK(sc);
	return (error);
}

static int
eqos_ptp_ppb_sysctl(SYSCTL_HANDLER_ARGS)
{
	struct eqos_softc *sc = arg1;
	int ppb, error;

	EQOS_LOCK(sc);
	ppb = sc->ptp->ppb;
	EQOS_UNLOCK(sc);
	error = sysctl_handle_int(oidp, &ppb, 0, req);
	if (error != 0 || req->newptr == NULL)
		return (error);
	EQOS_LOCK(sc);
	error = sc->ptp->running ? eqos_ptp_rate(sc, ppb) : ENETDOWN;
	if (error == 0)
		sc->ptp->ppb = ppb;
	EQOS_UNLOCK(sc);
	return (error);
}

int
eqos_ptp_enable_rx(struct eqos_softc *sc, bool enable)
{

	EQOS_ASSERT_LOCKED(sc);
	if (!sc->ptp->running)
		return (ENETDOWN);
	WR4(sc, GMAC_MAC_TIMESTAMP_CONTROL,
	    PTP_BASE | (enable ? GMAC_TCR_TSENALL : 0));
	return (0);
}

void
eqos_ptp_start(struct eqos_softc *sc)
{
	struct eqos_ptp *ptp = sc->ptp;
	struct timespec now;
	int error;

	EQOS_ASSERT_LOCKED(sc);
	if (ptp == NULL)
		return;
	WR4(sc, GMAC_MAC_TIMESTAMP_CONTROL, PTP_BASE);
	WR4(sc, GMAC_MAC_SUB_SECOND_INCREMENT,
	    ptp->increment << GMAC_SSIR_SSINC_SHIFT);
	error = eqos_ptp_rate(sc, ptp->ppb);
	if (error == 0) {
		nanotime(&now);
		error = eqos_ptp_set(sc, (uint32_t)now.tv_sec * EQOS_NSEC +
		    now.tv_nsec, false, false);
	}
	if (error != 0) {
		WR4(sc, GMAC_MAC_TIMESTAMP_CONTROL, 0);
		if_setcapenablebit(sc->ifp, 0, IFCAP_HWRXTSTMP);
		device_printf(sc->dev, "cannot start PTP clock: %d\n", error);
		return;
	}
	ptp->running = true;
	if ((if_getcapenable(sc->ifp) & IFCAP_HWRXTSTMP) != 0)
		eqos_ptp_enable_rx(sc, true);
}

void
eqos_ptp_stop(struct eqos_softc *sc)
{

	EQOS_ASSERT_LOCKED(sc);
	if (sc->ptp != NULL && sc->ptp->running) {
		WR4(sc, GMAC_MAC_TIMESTAMP_CONTROL, 0);
		sc->ptp->running = false;
	}
}

static bool
eqos_rx_timestamp(struct eqos_queue *q, int head, uint32_t rdes3,
    struct mbuf *m)
{
	struct eqos_ring *rx = &q->rx;
	struct eqos_dma_desc *ctx;
	uint32_t rdes1, status;
	int i;

	if ((rdes3 & EQOS_RDES3_RDES1_VALID) == 0)
		return (false);
	rdes1 = le32toh(rx->desc_ring[head].des1);
	if ((rdes1 & (EQOS_RDES1_TIMESTAMP_AVAILABLE |
	    EQOS_RDES1_TIMESTAMP_DROPPED)) != EQOS_RDES1_TIMESTAMP_AVAILABLE)
		return (false);

	/* The timestamp is in the following context descriptor. */
	ctx = &rx->desc_ring[(head + 1) % EQOS_DMA_DESC_COUNT];
	for (i = 0; i < EQOS_PTP_RX_POLLS; i++) {
		status = eqos_desc_status(ctx);
		if ((status & EQOS_RDES3_OWN) == 0)
			break;
		bus_dmamap_sync(rx->desc_tag, rx->desc_map,
		    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);
		bus_dmamap_sync(rx->desc_tag, rx->desc_map,
		    BUS_DMASYNC_POSTREAD | BUS_DMASYNC_POSTWRITE);
	}
	if ((status & (EQOS_RDES3_CONTEXT | EQOS_RDES3_OWN)) !=
	    EQOS_RDES3_CONTEXT)
		return (false);
	if (!eqos_ptp_uptime(q->sc, le32toh(ctx->des1), le32toh(ctx->des0),
	    &m->m_pkthdr.rcv_tstmp))
		return (false);
	m->m_flags |= M_TSTMP;
	return (true);
}

void
eqos_ptp_rx(struct eqos_queue *q, int head, struct mbuf *m)
{
	uint32_t rdes3;

	rdes3 = eqos_desc_status(&q->rx.desc_ring[head]);
	if (eqos_rx_timestamp(q, head, rdes3, m))
		q->sc->ptp->rx_timestamps++;
	else
		q->sc->ptp->rx_stamp_missed++;
}

static int
eqos_ptp_tx_sysctl(SYSCTL_HANDLER_ARGS)
{
	struct eqos_softc *sc = arg1;
	int value, error;

	EQOS_LOCK(sc);
	value = sc->ptp->tx_bpf;
	EQOS_UNLOCK(sc);
	error = sysctl_handle_int(oidp, &value, 0, req);
	if (error != 0 || req->newptr == NULL)
		return (error);
	if (value != 0 && value != 1)
		return (EINVAL);
	EQOS_LOCK(sc);
	sc->ptp->tx_bpf = value;
	EQOS_UNLOCK(sc);
	return (0);
}

bool
eqos_ptp_tx_requested(struct eqos_softc *sc)
{

	EQOS_ASSERT_LOCKED(sc);
	return (sc->ptp->running && sc->ptp->tx_bpf != 0 &&
	    bpf_peers_present_if(sc->ifp));
}

void
eqos_ptp_tx(struct eqos_queue *q, uint32_t status, struct mbuf *m)
{
	struct eqos_softc *sc = q->sc;
	struct eqos_dma_desc *desc;

	/* A forwarded packet may still carry an ingress timestamp. */
	m->m_flags &= ~(M_TSTMP | M_TSTMP_HPREC);
	desc = &q->tx.desc_ring[q->tx.tail];
	if ((status & (EQOS_TDES3_CONTEXT | EQOS_TDES3_ES | EQOS_TDES3_LD |
	    EQOS_TDES3_TIMESTAMP_STATUS)) ==
	    (EQOS_TDES3_LD | EQOS_TDES3_TIMESTAMP_STATUS) &&
	    eqos_ptp_uptime(sc, le32toh(desc->des1), le32toh(desc->des0),
	    &m->m_pkthdr.rcv_tstmp)) {
		m->m_flags |= M_TSTMP;
		sc->ptp->tx_timestamps++;
	} else {
		sc->ptp->tx_stamp_missed++;
	}
	bpf_mtap_if(sc->ifp, m);
}

void
eqos_ptp_attach(struct eqos_softc *sc)
{
	struct sysctl_ctx_list *ctx;
	struct sysctl_oid *node;
	struct sysctl_oid_list *tree;
	uint32_t inc, addend;

	if ((sc->hw_feature[0] & GMAC_HW_FEATURE0_TSSEL) == 0 ||
	    !eqos_ptp_params(sc->ptp_clock, &inc, &addend))
		return;

	/* Leave timestamping off by default. It doubles ring usage. */
	if_setcapabilitiesbit(sc->ifp, IFCAP_HWRXTSTMP, 0);
	sc->ptp = malloc(sizeof(*sc->ptp), M_DEVBUF, M_WAITOK | M_ZERO);
	sc->ptp->increment = inc;
	sc->ptp->addend = addend;
	ctx = &sc->ptp->ctx;
	sysctl_ctx_init(ctx);
	tree = SYSCTL_CHILDREN(device_get_sysctl_tree(sc->dev));
	SYSCTL_ADD_UINT(ctx, tree, OID_AUTO, "ptp_clock", CTLFLAG_RD,
	    &sc->ptp_clock, 0, "PTP reference clock frequency in Hz");
	SYSCTL_ADD_U64(ctx, tree, OID_AUTO, "rx_timestamps", CTLFLAG_RD,
	    &sc->ptp->rx_timestamps, 0, "Packets with receive timestamps");
	SYSCTL_ADD_U64(ctx, tree, OID_AUTO, "rx_stamp_missed", CTLFLAG_RD,
	    &sc->ptp->rx_stamp_missed, 0, "Packets missing a receive timestamp");
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "tx_timestamp_bpf",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, sc, 0,
	    eqos_ptp_tx_sysctl, "I", "Timestamp outgoing packets for BPF");
	SYSCTL_ADD_U64(ctx, tree, OID_AUTO, "tx_timestamps", CTLFLAG_RD,
	    &sc->ptp->tx_timestamps, 0, "Packets with transmit timestamps");
	SYSCTL_ADD_U64(ctx, tree, OID_AUTO, "tx_stamp_missed", CTLFLAG_RD,
	    &sc->ptp->tx_stamp_missed, 0, "Missing transmit timestamps");
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "ptp_time",
	    CTLTYPE_U64 | CTLFLAG_RW | CTLFLAG_MPSAFE, sc, 0,
	    eqos_ptp_time_sysctl, "QU", "PTP clock time in nanoseconds");
	node = SYSCTL_ADD_NODE(ctx, tree, OID_AUTO, "ptp_cross_timestamp",
	    CTLFLAG_RD | CTLFLAG_MPSAFE, NULL, "System and MAC clock samples");
	SYSCTL_ADD_PROC(ctx, SYSCTL_CHILDREN(node), OID_AUTO, "monotonic",
	    CTLTYPE_U64 | CTLFLAG_RD | CTLFLAG_MPSAFE, sc, CLOCK_MONOTONIC,
	    eqos_ptp_cross_timestamp_sysctl, "QU",
	    "Monotonic time before, MAC time, monotonic time after (ns)");
	SYSCTL_ADD_PROC(ctx, SYSCTL_CHILDREN(node), OID_AUTO, "realtime",
	    CTLTYPE_U64 | CTLFLAG_RD | CTLFLAG_MPSAFE, sc, CLOCK_REALTIME,
	    eqos_ptp_cross_timestamp_sysctl, "QU",
	    "Real time before, MAC time, real time after (ns)");
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "ptp_adjust",
	    CTLTYPE_S64 | CTLFLAG_RW | CTLFLAG_MPSAFE, sc, 0,
	    eqos_ptp_adjust_sysctl, "Q", "Step PTP clock by nanoseconds");
	SYSCTL_ADD_PROC(ctx, tree, OID_AUTO, "ptp_ppb",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, sc, 0,
	    eqos_ptp_ppb_sysctl, "I", "PTP frequency adjustment in ppb");
}

void
eqos_ptp_detach(struct eqos_softc *sc)
{

	if (sc->ptp != NULL) {
		sysctl_ctx_free(&sc->ptp->ctx);
		free(sc->ptp, M_DEVBUF);
		sc->ptp = NULL;
	}
}
