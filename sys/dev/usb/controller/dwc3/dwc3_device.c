/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/* Synopsys DWC_usb3 device controller on a USB 2.0 port. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/condvar.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/rman.h>
#include <sys/time.h>

#include <machine/bus.h>

#include <dev/usb/usb.h>
#include <dev/usb/usbdi.h>
#include <dev/usb/usb_core.h>
#include <dev/usb/usb_busdma.h>
#include <dev/usb/usb_process.h>
#include <dev/usb/usb_transfer.h>
#include <dev/usb/usb_device.h>
#include <dev/usb/usb_hub.h>
#include <dev/usb/usb_controller.h>
#include <dev/usb/usb_bus.h>

#include "dwc3.h"
#include "dwc3_device.h"

#define	DWC3_GUCTL2		0xc19c
#define	 GUCTL2_ENDXFER_POLL	(1U << 14)
#define	GEVNTSIZ_MASK		(1U << 31)
#define	GEVNTCOUNT_BYTES	0xfffc
#define	DCFG_SPEED		7
#define	DCFG_ADDRESS		(0x7f << 3)
#define	DCFG_LPM_CAP		(1U << 22)
#define	DCTL_RUN		(1U << 31)
#define	DCTL_RESET		(1U << 30)
#define	DSTS_HALTED		(1U << 22)
#define	DSTS_NOT_READY		(1U << 29)
#define	DSTS_SOF_PERIOD		(1U << 14)
#define	DSTS_SOF_MASK		(DSTS_SOF_PERIOD - 1)
#define	DSTS_SOF(v)		(((v) >> 3) & DSTS_SOF_MASK)
#define	DSTS_SPEED		7
#define	 SPEED_HIGH		0
#define	 SPEED_FULL		1

#define	DEPCMDPAR(n, i)		(0xc808 + (n) * 16 - (i) * 4)
#define	DEPCMD(n)		(0xc80c + (n) * 16)
#define	 CMD_ACTIVE		(1U << 10)
#define	 CMD_FORCE		(1U << 11)
#define	 CMD_STATUS(v)		(((v) >> 12) & 15)
#define	 CMD_RESOURCE(v)	(((v) >> 16) & 0x7f)
#define	 CMD_INDEX(i)		((uint32_t)(i) << 16)
#define	 CMD_CONFIGURE		1
#define	 CMD_RESOURCE_ALLOC	2
#define	 CMD_STALL		4
#define	 CMD_CLEAR_STALL	5
#define	 CMD_START		6
#define	 CMD_UPDATE		7
#define	 CMD_END		8
#define	 CMD_START_CONFIG	9
#define	CFG_TYPE(t)		((t) << 1)
#define	CFG_MPS(m)		((m) << 3)
#define	CFG_FIFO(i)		((i) << 17)
#define	CFG_MODIFY		(2U << 30)
#define	CFG_COMPLETE		(1U << 8)
#define	CFG_PROGRESS		(1U << 9)
#define	CFG_NOT_READY		(1U << 10)
#define	CFG_INTERVAL(i)		((i) << 16)
#define	CFG_EP(n)		((n) << 25)

#define	EV_DEVICE(v)		(((v) & 0xff) == 1)
#define	EV_DEV_TYPE(v)		(((v) >> 8) & 15)
#define	 DEVT_DISCONNECT		0
#define	 DEVT_RESET		1
#define	 DEVT_CONNECTED		2
#define	 DEVT_WAKEUP		4
#define	 DEVT_SUSPEND		6
#define	 DEVT_SOF		7
#define	 DEVT_ERRATIC		9
#define	 DEVT_OVERFLOW		11
#define	EV_EP_NUM(v)		(((v) >> 1) & 31)
#define	EV_EP_TYPE(v)		(((v) >> 6) & 15)
#define	 EP_COMPLETE		1
#define	 EP_PROGRESS		2
#define	 EP_NOT_READY		3
#define	EV_EP_STATUS(v)		(((v) >> 12) & 15)
#define	 EP_BUS_ERROR		1
#define	 EP_CONTROL_STATUS	2

#define	TRB_OWN			(1U << 0)
#define	TRB_LAST		(1U << 1)
#define	TRB_CHAIN		(1U << 2)
#define	TRB_CONTINUE		(1U << 3)
#define	TRB_TYPE(t)		((t) << 4)
#define	 TRB_NORMAL		1
#define	 TRB_SETUP		2
#define	 TRB_STATUS2		3
#define	 TRB_STATUS3		4
#define	 TRB_DATA		5
#define	 TRB_ISOC_FIRST		6
#define	 TRB_LINK		8
#define	TRB_ISP			(1U << 10)
#define	TRB_IOC			(1U << 11)
#define	TRB_REMAIN(v)		((v) & 0xffffff)
#define	TRB_MISSED_ISOC		1
#define	TRB_STATUS(v)		((v) >> 28)

#define	DWC3_ISOC_SLOTS		16
#define	DWC3_ISOC_SIZE		1024
#define	DWC3_ISOC_HS_LEAD	4	/* Microframes for TRB fetch. */
#define	DWC3_ISOC_START_TRIES	4
#define	DWC3_EVENTS		4096
#define	DWC3_STATE_TIMEOUT	(50 * SBT_1MS)
#define	DWC3_HALT_TIMEOUT	(100 * SBT_1MS)
#define	DWC3_HALT_POLL_US	10
#define	DWC3_BUF_SIZE		4096
#define	DWC3_DATA_OFFSET	64
#define	DWC3_DATA_SIZE		(DWC3_BUF_SIZE - DWC3_DATA_OFFSET)
#define	DWC3_CTRL_SIZE		65536
#define	DWC3_EP0_MPS		64
#define	DWC3_READ(sc, r)	bus_read_4((sc)->regs, (r))
#define	DWC3_WRITE(sc, r, v)	bus_write_4((sc)->regs, (r), (v))
#define	DWC3_BUS2SC(b)		__containerof(b, struct dwc3_device, bus)

struct dwc3_trb {
	uint32_t	addr_lo;
	uint32_t	addr_hi;
	uint32_t	size;
	uint32_t	ctrl;
};
CTASSERT(sizeof(struct dwc3_trb) == 16);

/*
 * Keep the TRBs and payload owned by the controller. An OUT request must
 * have space for a whole last packet even when the caller supplied less.
 */
struct dwc3_iso {
	struct usb_page_cache	pc;
	struct usb_page		page;
	uint32_t		offset;
	uint16_t		frame;
	uint16_t		interval;
	uint8_t			head;
	uint8_t			pending;
	uint8_t			iface;
	uint8_t			alt;
	bool			prime;
	bool			ready;
};

struct dwc3_dev_ep {
	struct dwc3_iso		iso;
	struct usb_page_cache	pc;
	struct usb_page		page;
	struct usb_xfer		*xfer;
	uint32_t		offset;
	uint32_t		programmed;
	uint16_t		length;
	uint16_t		mps;
	uint8_t			resource;
	bool			isoc;
	bool			active;
	bool			allocated;
	bool			enabled;
	bool			halted;
};

enum dwc3_ctrl_phase {
	CTRL_SETUP,		/* Hardware is waiting for SETUP. */
	CTRL_PENDING,		/* SETUP arrived before the bus driver. */
	CTRL_REQUEST,		/* The bus driver has the request. */
	CTRL_DATA,
	CTRL_WAIT_STATUS,
	CTRL_STATUS
};

struct dwc3_device {
	struct usb_bus		bus;
	struct usb_device	*devices[USB_MIN_DEVICES + 1];
	struct resource		*regs;
	struct resource		*irq;
	void			*cookie;
	struct usb_page_cache	events;
	struct usb_page		event_page;
	struct usb_page_cache	control_data;
	struct usb_page		control_page;
	struct dwc3_dev_ep	ep[USB_EP_MAX];
	struct usb_hw_ep_profile profile[USB_EP_MAX / 2];
	struct usb_port_status	port;
	struct usb_device_request request;
	struct usb_xfer		*ctrl;
	enum dwc3_ctrl_phase	phase;
	enum usb_dev_speed	max_speed;
	uint32_t		iso_waiting;	/* OUT endpoints awaiting first data */
	uint16_t		event_pos;
	uint16_t		changes;
	uint8_t			neps;
	uint8_t			config;
	uint8_t			intr;
	bool			powered;
	bool			running;
	bool			connected;
	bool			high_speed;
	bool			suspended;
	bool			status_ready;
	bool			start_config;
	bool			faulted;
	bool			dying;
};

static const struct usb_bus_methods dwc3_dev_methods;
static void dwc3_dev_poll(struct usb_bus *);
static int dwc3_stop(struct dwc3_device *);
static int dwc3_iso_fill(struct dwc3_device *, u_int);

static void
dwc3_mem(struct usb_bus *bus, usb_bus_mem_sub_cb_t *cb)
{
	struct dwc3_device *sc = DWC3_BUS2SC(bus);
	u_int i;

	cb(bus, &sc->events, &sc->event_page, DWC3_EVENTS, 64);
	cb(bus, &sc->control_data, &sc->control_page, DWC3_CTRL_SIZE, 64);
	for (i = 0; i < sc->neps; i++)
		cb(bus, &sc->ep[i].pc, &sc->ep[i].page, DWC3_BUF_SIZE, 64);
}

static int
dwc3_wait(struct dwc3_device *sc, u_int reg, uint32_t mask, uint32_t bits,
    sbintime_t timeout)
{
	sbintime_t end;

	end = sbinuptime() + timeout;
	do {
		if ((DWC3_READ(sc, reg) & mask) == bits)
			return (0);
		DELAY(1);
	} while (sbinuptime() < end);
	return (ETIMEDOUT);
}

static int
dwc3_ep_cmd(struct dwc3_device *sc, u_int n, uint32_t cmd, uint32_t p0,
    uint32_t p1)
{
	uint32_t v;
	int error;

	USB_BUS_LOCK_ASSERT(&sc->bus, MA_OWNED);
	if (sc->faulted)
		return (EIO);
	if ((cmd & 0xf) != CMD_UPDATE) {
		DWC3_WRITE(sc, DEPCMDPAR(n, 2), 0);
		DWC3_WRITE(sc, DEPCMDPAR(n, 1), p1);
		DWC3_WRITE(sc, DEPCMDPAR(n, 0), p0);
	}
	bus_barrier(sc->regs, DEPCMDPAR(n, 2), 12, BUS_SPACE_BARRIER_WRITE);
	DWC3_WRITE(sc, DEPCMD(n), cmd | CMD_ACTIVE);
	bus_barrier(sc->regs, DEPCMD(n), 4,
	    BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
	error = dwc3_wait(sc, DEPCMD(n), CMD_ACTIVE, 0, SBT_1MS);
	v = DWC3_READ(sc, DEPCMD(n));
	if (error == 0 && CMD_STATUS(v) == 2 && (cmd & 0xf) == CMD_START)
		return (EAGAIN);
	if (error != 0 || CMD_STATUS(v) != 0) {
		/* A timed out command may still own the endpoint buffer. */
		if (error != 0 || (cmd & 0xf) == CMD_END)
			sc->faulted = true;
		device_printf(sc->bus.parent, "EP%u command %#x failed: %#x\n",
		    n, cmd, v);
		return (error != 0 ? error : EIO);
	}
	if ((cmd & 0xf) == CMD_START) {
		/* EP0 can use resource zero. Track ownership separately. */
		sc->ep[n].resource = CMD_RESOURCE(v);
		sc->ep[n].active = true;
	}
	return (0);
}

static int
dwc3_ep_config(struct dwc3_device *sc, u_int n, u_int type, u_int mps,
    u_int interval)
{
	struct dwc3_dev_ep *ep = &sc->ep[n];
	uint32_t p0, p1, enabled;
	int error;

	p0 = CFG_TYPE(type) | CFG_MPS(mps);
	if ((n & 1) != 0)
		p0 |= CFG_FIFO(n / 2);
	if (ep->enabled)
		p0 |= CFG_MODIFY;
	p1 = CFG_EP(n) | CFG_COMPLETE;
	if (n < 2 || type == UE_ISOCHRONOUS)
		p1 |= CFG_NOT_READY;
	if (type == UE_ISOCHRONOUS)
		p1 |= CFG_PROGRESS;
	if (interval != 0)
		p1 |= CFG_INTERVAL(MIN(interval - 1, 13));
	error = dwc3_ep_cmd(sc, n, CMD_CONFIGURE, p0, p1);
	if (error != 0)
		return (error);
	if (!ep->allocated) {
		error = dwc3_ep_cmd(sc, n, CMD_RESOURCE_ALLOC, 1, 0);
		if (error != 0)
			return (error);
		ep->allocated = true;
	}
	enabled = DWC3_READ(sc, DWC3_DALEPENA);
	DWC3_WRITE(sc, DWC3_DALEPENA, enabled | (1U << n));
	ep->mps = mps;
	ep->isoc = type == UE_ISOCHRONOUS;
	if (ep->isoc) {
		ep->iso.interval = 1U << MIN(MAX(interval, 1) - 1, 13);
		ep->iso.ready = false;
		ep->iso.pending = 0;
	}
	ep->enabled = true;
	ep->halted = false;
	return (0);
}

static void
dwc3_iso_watch(struct dwc3_device *sc, u_int n, bool enable)
{
	uint32_t old, v;

	old = sc->iso_waiting;
	if (enable)
		sc->iso_waiting |= 1U << n;
	else
		sc->iso_waiting &= ~(1U << n);
	/* Only the first waiter and the last departure change SOF delivery. */
	if (old == sc->iso_waiting || (old != 0 && sc->iso_waiting != 0))
		return;
	v = DWC3_READ(sc, DWC3_DEVTEN);
	if (enable)
		v |= 1U << DEVT_SOF;
	else
		v &= ~(1U << DEVT_SOF);
	DWC3_WRITE(sc, DWC3_DEVTEN, v);
}

static int
dwc3_ep_end(struct dwc3_device *sc, u_int n)
{
	struct dwc3_dev_ep *ep = &sc->ep[n];
	int error;

	dwc3_iso_watch(sc, n, false);
	ep->iso.prime = false;
	if (!ep->active) {
		ep->iso.ready = false;
		return (0);
	}
	error = dwc3_ep_cmd(sc, n, CMD_END | CMD_FORCE |
	    CMD_INDEX(ep->resource), 0, 0);
	if (error == 0) {
		ep->active = false;
		ep->iso.ready = false;
		ep->iso.pending = 0;
	}
	return (error);
}

static int
dwc3_submit(struct dwc3_device *sc, u_int n, u_int type, uint16_t length,
    struct usb_page_cache *src, bool zlp)
{
	struct dwc3_dev_ep *ep = &sc->ep[n];
	struct usb_page_search page, data;
	struct dwc3_trb *trb;
	uint64_t addr;
	uint32_t flags;
	int error;

	if (sc->faulted || !ep->enabled || ep->active || ep->halted)
		return (EBUSY);
	usbd_get_page(&ep->pc, 0, &page);
	trb = page.buffer;
	if (type == TRB_DATA) {
		/* The full control payload belongs to one data stage. */
		usbd_get_page(&sc->control_data, 0, &data);
	} else
		usbd_get_page(&ep->pc, DWC3_DATA_OFFSET, &data);
	addr = data.physaddr;
	ep->length = length;
	ep->programmed = length;
	if ((n & 1) != 0 && length != 0)
		usbd_copy_out(src, ep->offset, data.buffer, length);
	else if ((n & 1) == 0 && (type == TRB_DATA || type == TRB_NORMAL))
		ep->programmed = roundup(MAX(length, 1), ep->mps);
	if (type == TRB_DATA) {
		if ((n & 1) != 0)
			usb_pc_cpu_flush(&sc->control_data);
		else
			usb_pc_cpu_invalidate(&sc->control_data);
	} else
		KASSERT(ep->programmed <= DWC3_DATA_SIZE,
		    ("DWC3 transfer too large"));
	flags = TRB_TYPE(type) | TRB_OWN | TRB_IOC | TRB_LAST;
	trb[0].addr_lo = htole32(addr);
	trb[0].addr_hi = htole32(addr >> 32);
	trb[0].size = htole32(ep->programmed);
	if (zlp) {
		trb[1].addr_lo = trb[0].addr_lo;
		trb[1].addr_hi = trb[0].addr_hi;
		trb[1].size = 0;
		trb[1].ctrl = htole32(flags);
		flags = TRB_TYPE(type) | TRB_OWN | TRB_CHAIN;
	}
	trb[0].ctrl = htole32(flags);
	usb_pc_cpu_flush(&ep->pc);
	usb_pc_cpu_invalidate(&ep->pc);
	addr = page.physaddr;
	error = dwc3_ep_cmd(sc, n, CMD_START, addr >> 32, addr);
	return (error);
}

static u_int
dwc3_number(uint8_t addr)
{

	return (2 * UE_GET_ADDR(addr) + (UE_GET_DIR(addr) == UE_DIR_IN));
}

static void
dwc3_done(struct usb_xfer **slot, usb_error_t error)
{
	struct usb_xfer *xfer = *slot;

	if (xfer != NULL) {
		*slot = NULL;
		usbd_transfer_done(xfer, error);
	}
}

static int
dwc3_setup(struct dwc3_device *sc)
{

	sc->phase = CTRL_SETUP;
	sc->status_ready = false;
	return (dwc3_submit(sc, 0, TRB_SETUP, sizeof(sc->request), NULL, false));
}

static int
dwc3_ctrl_stall(struct dwc3_device *sc)
{
	int error;

	error = dwc3_ep_end(sc, 0);
	if (error == 0)
		error = dwc3_ep_end(sc, 1);
	if (error == 0)
		error = dwc3_ep_cmd(sc, 0, CMD_STALL, 0, 0);
	if (error == 0)
		error = dwc3_setup(sc);
	return (error);
}

/* A host may issue SETUP before the root hub has finished exploring. */
static void
dwc3_deliver_setup(struct dwc3_device *sc)
{
	struct usb_xfer *xfer = sc->ctrl;

	if (xfer == NULL || sc->phase != CTRL_PENDING)
		return;
	usbd_copy_in(xfer->frbuffers, 0, &sc->request, sizeof(sc->request));
	xfer->frlengths[0] = sizeof(sc->request);
	xfer->aframes = 1;
	sc->phase = CTRL_REQUEST;
	dwc3_done(&sc->ctrl, USB_ERR_NORMAL_COMPLETION);
}

static u_int
dwc3_status_ep(struct dwc3_device *sc)
{

	if (UGETW(sc->request.wLength) == 0)
		return (1);
	return ((sc->request.bmRequestType & UT_READ) == 0);
}

static int
dwc3_status(struct dwc3_device *sc)
{
	uint32_t cfg;
	u_int type;

	/* Do not prime the status TRB before XferNotReady(STATUS). */
	sc->phase = CTRL_WAIT_STATUS;
	if (!sc->status_ready)
		return (0);
	if (sc->request.bmRequestType == UT_WRITE_DEVICE &&
	    sc->request.bRequest == UR_SET_ADDRESS) {
		cfg = DWC3_READ(sc, DWC3_DCFG) & ~DCFG_ADDRESS;
		cfg |= (UGETW(sc->request.wValue) << 3) & DCFG_ADDRESS;
		DWC3_WRITE(sc, DWC3_DCFG, cfg);
	}
	sc->phase = CTRL_STATUS;
	type = UGETW(sc->request.wLength) == 0 ? TRB_STATUS2 : TRB_STATUS3;
	return (dwc3_submit(sc, dwc3_status_ep(sc), type, 0, NULL, false));
}

static int
dwc3_control(struct dwc3_device *sc, struct usb_xfer *xfer)
{
	u_int n, len;
	bool zlp;
	int error;

	sc->ctrl = xfer;
	if (xfer->flags_int.control_hdr) {
		if (sc->phase != CTRL_SETUP && sc->phase != CTRL_PENDING) {
			error = dwc3_ctrl_stall(sc);
			if (error != 0)
				return (error);
		}
		dwc3_deliver_setup(sc);
		return (0);
	}
	if (sc->phase != CTRL_REQUEST)
		return (EINVAL);
	xfer->aframes = 1;
	if (xfer->nframes == 1)
		return (dwc3_status(sc));

	n = (sc->request.bmRequestType & UT_READ) != 0;
	len = xfer->frlengths[1];
	if (len > UINT16_MAX)
		return (EINVAL);
	zlp = n != 0 && len != 0 && len % DWC3_EP0_MPS == 0 &&
	    xfer->flags.force_short_xfer;
	sc->phase = CTRL_DATA;
	return (dwc3_submit(sc, n, TRB_DATA, len, &xfer->frbuffers[1], zlp));
}

/*
 * XferNotReady arrives too late to receive the OUT packet that caused it.
 * DSTS supplies only 14 of the 16 bits required by StartTransfer. Probe
 * with an unowned TRB so the controller cannot transfer any data.
 *
 * The command accepts the next half of the 16-bit frame space. Testing
 * the same future microframe in quarters 0 and 1 distinguishes all four
 * current quarters (pass/pass, fail/pass, fail/fail, pass/fail).
 */
static int
dwc3_iso_out_prepare(struct dwc3_device *sc, u_int n)
{
	struct dwc3_dev_ep *ep = &sc->ep[n];
	struct usb_page_search ring;
	uint32_t frame, now, quarter;
	bool accepted[2];
	u_int i;
	int error;

	usbd_get_page(&ep->pc, 0, &ring);
	memset(ring.buffer, 0, sizeof(struct dwc3_trb));
	usb_pc_cpu_flush(&ep->pc);
	now = DSTS_SOF(DWC3_READ(sc, DWC3_DSTS));
	for (i = 0; i < nitems(accepted); i++) {
		frame = now + USB_HS_MICRO_FRAMES_MAX + i * DSTS_SOF_PERIOD;
		error = dwc3_ep_cmd(sc, n, CMD_START | CMD_INDEX(frame),
		    ring.physaddr >> 32, ring.physaddr);
		accepted[i] = error == 0;
		if (error == EAGAIN)
			continue;
		if (error != 0)
			return (error);
		error = dwc3_ep_end(sc, n);
		if (error != 0)
			return (error);
	}
	frame = DSTS_SOF(DWC3_READ(sc, DWC3_DSTS));
	if (((frame - now) & DSTS_SOF_MASK) >= USB_HS_MICRO_FRAMES_MAX)
		return (0);	/* Late probe, wait for XferNotReady. */
	if (accepted[0])
		quarter = accepted[1] ? 0 : 3;
	else
		quarter = accepted[1] ? 1 : 2;
	ep->iso.frame = now + quarter * DSTS_SOF_PERIOD;
	ep->iso.ready = true;
	dwc3_iso_watch(sc, n, true);
	return (0);
}

/*
 * SET_INTERFACE can stop a stream without disabling its endpoints in
 * the device stack. End the old schedule and return any partial transfer.
 */
static void
dwc3_iso_reset_iface(struct dwc3_device *sc, u_int iface)
{
	struct dwc3_dev_ep *ep;
	u_int n;

	for (n = 2; n < sc->neps; n++) {
		ep = &sc->ep[n];
		if (!ep->isoc || !ep->enabled || ep->iso.iface != iface)
			continue;
		if (dwc3_ep_end(sc, n) != 0) {
			dwc3_done(&ep->xfer, USB_ERR_IOERROR);
			continue;
		}
		ep->offset = ep->iso.offset = 0;
		if (ep->xfer != NULL && ep->xfer->aframes != 0)
			dwc3_done(&ep->xfer, USB_ERR_NORMAL_COMPLETION);
		/* Re-arming requires a microframe between service intervals. */
		if ((n & 1) != 0 || !sc->high_speed || ep->iso.interval == 1 ||
		    ep->iso.alt != UGETW(sc->request.wValue))
			continue;
		ep->iso.prime = true;
		if (ep->xfer != NULL && dwc3_iso_fill(sc, n) != 0) {
			dwc3_ep_end(sc, n);
			dwc3_done(&ep->xfer, USB_ERR_IOERROR);
		}
	}
}

static void
dwc3_ctrl_complete(struct dwc3_device *sc, u_int n, u_int actual)
{
	struct usb_xfer *xfer = sc->ctrl;
	struct dwc3_dev_ep *ep = &sc->ep[n];
	void *data;

	data = USB_ADD_BYTES(ep->pc.buffer, DWC3_DATA_OFFSET);
	switch (sc->phase) {
	case CTRL_SETUP:
		if (n != 0 || actual != sizeof(sc->request))
			break;
		memcpy(&sc->request, data, sizeof(sc->request));
		if (sc->request.bmRequestType == UT_WRITE_DEVICE &&
		    sc->request.bRequest == UR_SET_CONFIG)
			sc->start_config = true;
		sc->phase = CTRL_PENDING;
		dwc3_deliver_setup(sc);
		return;
	case CTRL_DATA:
		if (xfer == NULL || n == dwc3_status_ep(sc))
			break;
		if (n == 0 && actual != 0) {
			usb_pc_cpu_invalidate(&sc->control_data);
			usbd_copy_in(&xfer->frbuffers[1], 0,
			    sc->control_data.buffer, actual);
		}
		xfer->frlengths[1] = actual;
		xfer->aframes = 2;
		if (xfer->flags_int.control_act) {
			sc->phase = CTRL_REQUEST;
			dwc3_done(&sc->ctrl, USB_ERR_NORMAL_COMPLETION);
			return;
		}
		if (dwc3_status(sc) == 0)
			return;
		break;
	case CTRL_STATUS:
		if (n != dwc3_status_ep(sc))
			break;
		if (sc->request.bmRequestType == UT_WRITE_INTERFACE &&
		    sc->request.bRequest == UR_SET_INTERFACE)
			dwc3_iso_reset_iface(sc, UGETW(sc->request.wIndex));
		if (dwc3_setup(sc) == 0) {
			dwc3_done(&sc->ctrl, USB_ERR_NORMAL_COMPLETION);
			return;
		}
		break;
	default:
		break;
	}
	dwc3_ctrl_stall(sc);
	dwc3_done(&sc->ctrl, USB_ERR_IOERROR);
}

static int
dwc3_data_start(struct dwc3_device *sc, u_int n)
{
	struct dwc3_dev_ep *ep = &sc->ep[n];
	struct usb_xfer *xfer = ep->xfer;
	u_int count, left;
	bool zlp;

	left = xfer->frlengths[xfer->aframes] - ep->offset;
	/* Split only on packet boundaries, even for odd interrupt sizes. */
	count = MIN(left, rounddown(DWC3_DATA_SIZE, ep->mps));
	zlp = (n & 1) != 0 && count != 0 && count == left &&
	    xfer->flags.force_short_xfer && count % ep->mps == 0;
	return (dwc3_submit(sc, n, TRB_NORMAL, count,
	    &xfer->frbuffers[xfer->aframes], zlp));
}

static void
dwc3_data_complete(struct dwc3_device *sc, u_int n, u_int actual)
{
	struct dwc3_dev_ep *ep = &sc->ep[n];
	struct usb_xfer *xfer = ep->xfer;
	u_int frame;
	bool shortpkt;

	if (xfer == NULL)
		return;
	frame = xfer->aframes;
	if ((n & 1) == 0 && actual != 0)
		usbd_copy_in(&xfer->frbuffers[frame], ep->offset,
		    USB_ADD_BYTES(ep->pc.buffer, DWC3_DATA_OFFSET), actual);
	ep->offset += actual;
	shortpkt = actual < ep->length;
	if (shortpkt || ep->offset == xfer->frlengths[frame]) {
		xfer->frlengths[frame] = ep->offset;
		xfer->aframes++;
		ep->offset = 0;
		if (xfer->aframes == xfer->nframes ||
		    (shortpkt && !xfer->flags_int.short_frames_ok)) {
			dwc3_done(&ep->xfer, USB_ERR_NORMAL_COMPLETION);
			return;
		}
	}
	if (dwc3_data_start(sc, n) != 0)
		dwc3_done(&ep->xfer, USB_ERR_IOERROR);
}

/*
 * Extend the DSTS frame number relative to the last known full frame.
 * Resample the clock on a bus expiry.
 */
static int
dwc3_iso_start(struct dwc3_device *sc, u_int n, uint64_t address)
{
	struct dwc3_iso *iso = &sc->ep[n].iso;
	uint32_t now, frame, lead;
	int error, i;

	lead = sc->high_speed ? DWC3_ISOC_HS_LEAD : 1;
	if ((sc->iso_waiting & (1U << n)) != 0)
		lead = 1;
	for (i = 0; i < DWC3_ISOC_START_TRIES; i++) {
		now = DSTS_SOF(DWC3_READ(sc, DWC3_DSTS));
		frame = iso->frame + ((now - iso->frame) & DSTS_SOF_MASK);
		frame = roundup2(frame + lead, iso->interval);
		error = dwc3_ep_cmd(sc, n, CMD_START | CMD_INDEX(frame),
		    address >> 32, address);
		if (error == 0)
			iso->frame = frame;
		if (error != EAGAIN)
			return (error);
		lead += iso->interval;
	}
	return (ETIMEDOUT);
}

/*
 * One TRB describes one service interval. The link TRB wraps the ring
 * without stopping the stream between consecutive USB transfers.
 */
static int
dwc3_iso_fill(struct dwc3_device *sc, u_int n)
{
	struct dwc3_dev_ep *ep = &sc->ep[n];
	struct dwc3_iso *iso = &ep->iso;
	struct usb_xfer *xfer = ep->xfer;
	struct usb_page_search ring, data;
	struct dwc3_trb *trb;
	uint64_t addr;
	uint32_t flags;
	u_int first, i, index, len;
	int error;

	if (iso->prime) {
		iso->prime = false;
		error = dwc3_iso_out_prepare(sc, n);
		if (error != 0)
			return (error);
	}
	if (!ep->active && !iso->ready)
		return (0);
	usbd_get_page(&ep->pc, 0, &ring);
	usbd_get_page(&iso->pc, 0, &data);
	trb = ring.buffer;
	if (!ep->active) {
		iso->head = iso->pending = 0;
		memset(trb, 0, DWC3_ISOC_SLOTS * sizeof(*trb));
		addr = ring.physaddr;
		trb[DWC3_ISOC_SLOTS].addr_lo = htole32(addr);
		trb[DWC3_ISOC_SLOTS].addr_hi = htole32(addr >> 32);
		trb[DWC3_ISOC_SLOTS].size = 0;
		trb[DWC3_ISOC_SLOTS].ctrl =
		    htole32(TRB_TYPE(TRB_LINK) | TRB_OWN);
	}
	first = xfer->aframes + iso->pending;
	if (first == xfer->nframes)
		return (0);
	flags = TRB_TYPE(TRB_ISOC_FIRST) | TRB_ISP | TRB_IOC;
	if ((n & 1) == 0)
		flags |= TRB_CONTINUE;
	for (i = first; i < xfer->nframes &&
	    iso->pending < DWC3_ISOC_SLOTS; i++) {
		index = (iso->head + iso->pending) % DWC3_ISOC_SLOTS;
		len = xfer->frlengths[i];
		if (len > ep->mps)
			return (EINVAL);
		if ((n & 1) != 0 && len != 0)
			usbd_copy_out(xfer->frbuffers, iso->offset,
			    USB_ADD_BYTES(data.buffer, index * DWC3_ISOC_SIZE),
			    len);
		iso->offset += len;
		addr = data.physaddr + index * DWC3_ISOC_SIZE;
		trb[index].addr_lo = htole32(addr);
		trb[index].addr_hi = htole32(addr >> 32);
		trb[index].size = htole32((n & 1) != 0 ? len : ep->mps);
		atomic_store_rel_32(&trb[index].ctrl, htole32(flags | TRB_OWN));
		iso->pending++;
	}
	if ((n & 1) != 0)
		usb_pc_cpu_flush(&iso->pc);
	else
		usb_pc_cpu_invalidate(&iso->pc);
	usb_pc_cpu_flush(&ep->pc);
	if (!ep->active)
		return (dwc3_iso_start(sc, n, ring.physaddr));
	return (dwc3_ep_cmd(sc, n, CMD_UPDATE | CMD_INDEX(ep->resource), 0, 0));
}

/*
 * The host chooses when to send its first OUT packet. If the scheduled
 * microframe passed with the first TRB still owned by the controller,
 * move the same request to the next interval without consuming a frame.
 */
static void
dwc3_iso_sof(struct dwc3_device *sc)
{
	struct dwc3_dev_ep *ep;
	struct dwc3_trb *trb;
	uint32_t elapsed, mask, now;
	u_int n;

	now = DSTS_SOF(DWC3_READ(sc, DWC3_DSTS));
	for (mask = sc->iso_waiting; mask != 0; mask &= mask - 1) {
		n = ffs(mask) - 1;
		if ((sc->iso_waiting & (1U << n)) == 0)
			continue;
		ep = &sc->ep[n];
		elapsed = (now - ep->iso.frame) & DSTS_SOF_MASK;
		if (elapsed == 0 || elapsed >= DSTS_SOF_PERIOD / 2)
			continue;
		usb_pc_cpu_invalidate(&ep->pc);
		trb = ep->pc.buffer;
		if ((le32toh(atomic_load_acq_32(&trb->ctrl)) & TRB_OWN) == 0)
			continue;
		if (dwc3_ep_end(sc, n) != 0) {
			dwc3_done(&ep->xfer, USB_ERR_IOERROR);
			continue;
		}
		ep->iso.offset = 0;
		ep->iso.ready = true;
		dwc3_iso_watch(sc, n, true);
		if (dwc3_iso_fill(sc, n) != 0) {
			dwc3_ep_end(sc, n);
			dwc3_done(&ep->xfer, USB_ERR_IOERROR);
		}
	}
}

static void
dwc3_iso_event(struct dwc3_device *sc, u_int n, uint32_t event)
{
	struct dwc3_dev_ep *ep = &sc->ep[n];
	struct dwc3_iso *iso = &ep->iso;
	struct usb_xfer *xfer = ep->xfer;
	struct dwc3_trb *trb;
	u_int actual, frame, len, pending;
	uint32_t size;

	if (EV_EP_TYPE(event) == EP_NOT_READY) {
		if (ep->active)
			return;
		iso->prime = false;
		iso->frame = event >> 16;
		iso->ready = true;
		if (xfer == NULL || dwc3_iso_fill(sc, n) == 0)
			return;
		goto fail;
	}
	if (EV_EP_TYPE(event) != EP_PROGRESS || xfer == NULL ||
	    !ep->active || iso->pending == 0)
		return;
	if ((EV_EP_STATUS(event) & EP_BUS_ERROR) != 0)
		goto fail;
	usb_pc_cpu_invalidate(&ep->pc);
	if ((n & 1) == 0)
		usb_pc_cpu_invalidate(&iso->pc);
	trb = ep->pc.buffer;
	pending = iso->pending;
	while (iso->pending != 0) {
		if ((le32toh(atomic_load_acq_32(&trb[iso->head].ctrl)) &
		    TRB_OWN) != 0)
			break;
		frame = xfer->aframes;
		len = xfer->frlengths[frame];
		size = le32toh(trb[iso->head].size);
		actual = (n & 1) != 0 ? len : ep->mps;
		actual -= TRB_REMAIN(size);
		/* Stop consuming scheduled frames when the host stops polling. */
		if (TRB_STATUS(size) == TRB_MISSED_ISOC) {
			if (dwc3_ep_end(sc, n) != 0)
				goto fail;
			xfer->frlengths[frame] = 0;
			xfer->aframes++;
			dwc3_done(&ep->xfer, USB_ERR_NORMAL_COMPLETION);
			return;
		}
		if (TRB_STATUS(size) != 0 || actual > len)
			goto fail;
		if ((n & 1) == 0 && actual != 0)
			usbd_copy_in(xfer->frbuffers, ep->offset,
			    USB_ADD_BYTES(iso->pc.buffer,
			    iso->head * DWC3_ISOC_SIZE), actual);
		ep->offset += len;
		xfer->frlengths[frame] = actual;
		xfer->aframes++;
		iso->pending--;
		iso->head = (iso->head + 1) % DWC3_ISOC_SLOTS;
	}
	if (iso->pending != pending && (sc->iso_waiting & (1U << n)) != 0)
		dwc3_iso_watch(sc, n, false);
	if (xfer->aframes == xfer->nframes) {
		dwc3_done(&ep->xfer, USB_ERR_NORMAL_COMPLETION);
		return;
	}
	if (iso->pending == pending || dwc3_iso_fill(sc, n) == 0)
		return;
fail:
	dwc3_ep_end(sc, n);
	dwc3_done(&ep->xfer, USB_ERR_IOERROR);
}

static void
dwc3_ep_event(struct dwc3_device *sc, uint32_t event)
{
	struct dwc3_dev_ep *ep;
	struct dwc3_trb *trb;
	uint32_t size;
	u_int n, status, actual;

	n = EV_EP_NUM(event);
	if (n >= sc->neps)
		return;
	ep = &sc->ep[n];
	if (ep->isoc && ep->enabled) {
		dwc3_iso_event(sc, n, event);
		return;
	}
	status = EV_EP_STATUS(event);
	if (EV_EP_TYPE(event) == EP_NOT_READY && n < 2 &&
	    (status & 3) == EP_CONTROL_STATUS && n == dwc3_status_ep(sc) &&
	    sc->phase != CTRL_SETUP && sc->phase != CTRL_STATUS) {
		sc->status_ready = true;
		if (sc->phase == CTRL_WAIT_STATUS && dwc3_status(sc) != 0) {
			dwc3_ctrl_stall(sc);
			dwc3_done(&sc->ctrl, USB_ERR_IOERROR);
		}
		return;
	}
	if (EV_EP_TYPE(event) != EP_COMPLETE || !ep->active)
		return;
	usb_pc_cpu_invalidate(&ep->pc);
	trb = ep->pc.buffer;
	/* Ignore a completion queued before an EndTransfer command. */
	if ((le32toh(trb->ctrl) & TRB_OWN) != 0)
		return;
	ep->active = false;
	size = le32toh(trb->size);
	actual = ep->programmed - TRB_REMAIN(size);
	if ((status & EP_BUS_ERROR) != 0 || TRB_STATUS(size) != 0 ||
	    actual > ep->length) {
		if (n < 2) {
			dwc3_ctrl_stall(sc);
			dwc3_done(&sc->ctrl, USB_ERR_IOERROR);
		} else
			dwc3_done(&ep->xfer, USB_ERR_IOERROR);
		return;
	}
	if (n < 2)
		dwc3_ctrl_complete(sc, n, actual);
	else
		dwc3_data_complete(sc, n, actual);
}

static void
dwc3_cancel(struct usb_xfer *xfer, usb_error_t error)
{
	struct dwc3_device *sc = DWC3_BUS2SC(xfer->xroot->bus);
	u_int n;

	n = dwc3_number(xfer->endpointno);
	if (n < 2 && sc->ctrl == xfer) {
		sc->ctrl = NULL;
		if (sc->running && sc->phase != CTRL_SETUP)
			dwc3_ctrl_stall(sc);
	} else if (n >= 2 && (sc->ep[n].xfer == xfer ||
	    (sc->ep[n].isoc && sc->ep[n].xfer == NULL))) {
		dwc3_ep_end(sc, n);
		sc->ep[n].xfer = NULL;
	}
	usbd_transfer_done(xfer, error);
}

static void
dwc3_timeout(void *arg)
{

	dwc3_cancel(arg, USB_ERR_TIMEOUT);
}

static void
dwc3_xfer_stall(struct usb_xfer *xfer)
{

	dwc3_cancel(xfer, USB_ERR_STALLED);
}

static void
dwc3_close(struct usb_xfer *xfer)
{

	dwc3_cancel(xfer, USB_ERR_CANCELLED);
}

static void
dwc3_noop(struct usb_xfer *xfer)
{
}

static void
dwc3_start(struct usb_xfer *xfer)
{
	struct dwc3_device *sc = DWC3_BUS2SC(xfer->xroot->bus);
	struct dwc3_dev_ep *ep;
	u_int n;

	if (!sc->running || !sc->connected || sc->dying || sc->faulted) {
		usbd_transfer_done(xfer, USB_ERR_CANCELLED);
		return;
	}
	usbd_transfer_enqueue(&sc->bus.intr_q, xfer);
	if (xfer->timeout != 0)
		usbd_transfer_timeout_ms(xfer, dwc3_timeout, xfer->timeout);
	n = dwc3_number(xfer->endpointno);
	if (n < 2) {
		if (dwc3_control(sc, xfer) != 0) {
			dwc3_ctrl_stall(sc);
			dwc3_done(&sc->ctrl, USB_ERR_IOERROR);
		}
		return;
	}
	ep = &sc->ep[n];
	if (!ep->enabled || ep->halted || (!ep->isoc && ep->active)) {
		usbd_transfer_done(xfer, USB_ERR_IOERROR);
		return;
	}
	ep->offset = 0;
	ep->xfer = xfer;
	if (ep->isoc) {
		ep->iso.offset = 0;
		if (dwc3_iso_fill(sc, n) != 0) {
			dwc3_ep_end(sc, n);
			dwc3_done(&ep->xfer, USB_ERR_IOERROR);
		}
	} else if (dwc3_data_start(sc, n) != 0)
		dwc3_done(&ep->xfer, USB_ERR_IOERROR);
}

static void
dwc3_enter(struct usb_xfer *xfer)
{
	struct dwc3_device *sc = DWC3_BUS2SC(xfer->xroot->bus);
	uint32_t frame;

	if (xfer->flags_int.isochronous_xfr) {
		frame = DSTS_SOF(DWC3_READ(sc, DWC3_DSTS));
		usbd_xfer_get_isochronous_start_frame(xfer, frame, 0,
		    sc->high_speed ? USB_HS_MICRO_FRAMES_MAX : 1,
		    DSTS_SOF_MASK, NULL);
	}
}

static const struct usb_pipe_methods dwc3_pipe_methods = {
	.open = dwc3_noop,
	.close = dwc3_close,
	.enter = dwc3_enter,
	.start = dwc3_start,
};

static void
dwc3_xfer_setup(struct usb_setup_params *parm)
{

	parm->hc_max_packet_size = 1024;
	parm->hc_max_packet_count = 1;
	parm->hc_max_frame_size = DWC3_DATA_SIZE;
	usbd_transfer_setup_sub(parm);
}

static void
dwc3_get_profile(struct usb_device *udev, const struct usb_hw_ep_profile **pf,
    uint8_t addr)
{
	struct dwc3_device *sc = DWC3_BUS2SC(udev->bus);
	u_int n = UE_GET_ADDR(addr);

	*pf = n < sc->neps / 2 ? &sc->profile[n] : NULL;
}

static void
dwc3_ep_init(struct usb_device *udev, struct usb_endpoint_descriptor *ed,
    struct usb_endpoint *ep)
{
	struct dwc3_device *sc = DWC3_BUS2SC(udev->bus);
	u_int n = dwc3_number(ed->bEndpointAddress);
	u_int type = UE_GET_XFERTYPE(ed->bmAttributes);

	if (udev->flags.usb_mode != USB_MODE_DEVICE || n >= sc->neps)
		return;
	if (n >= 2 && type == UE_ISOCHRONOUS) {
		struct dwc3_iso *iso = &sc->ep[n].iso;

		/* Retain the ring across alternate settings and cancellation. */
		if (iso->pc.buffer == NULL) {
			iso->pc.tag_parent = sc->bus.dma_parent_tag;
			if (usb_pc_alloc_mem(&iso->pc, &iso->page,
			    DWC3_ISOC_SLOTS * DWC3_ISOC_SIZE, 64))
				return;
		}
	}
	if ((n < 2) == (type == UE_CONTROL))
		ep->methods = &dwc3_pipe_methods;
}

static void
dwc3_ep_uninit(struct usb_device *udev, struct usb_endpoint *ep)
{
	struct dwc3_device *sc = DWC3_BUS2SC(udev->bus);
	u_int n = dwc3_number(ep->edesc->bEndpointAddress);
	uint32_t v;

	if (udev->flags.usb_mode != USB_MODE_DEVICE || n < 2 || n >= sc->neps)
		return;
	USB_BUS_LOCK(&sc->bus);
	if (sc->ep[n].enabled && dwc3_ep_end(sc, n) == 0) {
		v = DWC3_READ(sc, DWC3_DALEPENA);
		DWC3_WRITE(sc, DWC3_DALEPENA, v & ~(1U << n));
		sc->ep[n].enabled = false;
	}
	USB_BUS_UNLOCK(&sc->bus);
}

static void
dwc3_set_stall(struct usb_device *udev, struct usb_endpoint *ep,
    uint8_t *did_stall)
{
	struct dwc3_device *sc = DWC3_BUS2SC(udev->bus);
	u_int n = dwc3_number(ep->edesc->bEndpointAddress);

	if (sc->running && sc->ep[n].enabled && dwc3_ep_end(sc, n) == 0 &&
	    dwc3_ep_cmd(sc, n, CMD_STALL, 0, 0) == 0)
		sc->ep[n].halted = true;
}

/* The USB stack clears each endpoint's halt when installing a config. */
static void
dwc3_clear_stall(struct usb_device *udev, struct usb_endpoint *ep)
{
	struct dwc3_device *sc = DWC3_BUS2SC(udev->bus);
	struct usb_endpoint_descriptor *ed = ep->edesc;
	u_int n, type, mps, i;

	n = dwc3_number(ed->bEndpointAddress);
	if (n < 2 || !sc->running || !sc->connected)
		return;
	if (sc->ep[n].enabled) {
		if (sc->ep[n].isoc)
			return;
		if (dwc3_ep_cmd(sc, n, CMD_CLEAR_STALL, 0, 0) == 0)
			sc->ep[n].halted = false;
		return;
	}
	if (sc->start_config) {
		if (dwc3_ep_cmd(sc, 0, CMD_START_CONFIG | CMD_INDEX(2),
		    0, 0) != 0)
			return;
		for (i = 2; i < sc->neps; i++)
			sc->ep[i].allocated = false;
		sc->start_config = false;
	}
	type = UE_GET_XFERTYPE(ed->bmAttributes);
	if (type == UE_ISOCHRONOUS) {
		const struct usb_interface *iface;

		iface = usbd_get_iface(udev, ep->iface_index);
		if (iface == NULL || iface->idesc == NULL)
			return;
		sc->ep[n].iso.iface = iface->idesc->bInterfaceNumber;
		sc->ep[n].iso.alt = iface->idesc->bAlternateSetting;
	}
	mps = UGETW(ed->wMaxPacketSize);
	if (mps != 0 && mps <= 1024)
		dwc3_ep_config(sc, n, type, mps, ed->bInterval);
}

static void
dwc3_notify(struct dwc3_device *sc, uint16_t changes)
{

	sc->changes |= changes;
	sc->intr = 1U << 1;
	uhub_root_intr(&sc->bus, &sc->intr, sizeof(sc->intr));
}

static void
dwc3_disconnect(struct dwc3_device *sc)
{
	bool connected = sc->connected;
	u_int i;

	sc->connected = false;
	sc->suspended = false;
	dwc3_done(&sc->ctrl, USB_ERR_CANCELLED);
	for (i = 2; i < sc->neps; i++) {
		dwc3_ep_end(sc, i);
		dwc3_done(&sc->ep[i].xfer, USB_ERR_CANCELLED);
		if (sc->ep[i].halted)
			dwc3_ep_cmd(sc, i, CMD_CLEAR_STALL, 0, 0);
		sc->ep[i].enabled = false;
		sc->ep[i].halted = false;
	}
	DWC3_WRITE(sc, DWC3_DALEPENA, 3);
	DWC3_WRITE(sc, DWC3_DCFG, DWC3_READ(sc, DWC3_DCFG) & ~DCFG_ADDRESS);
	if (connected && !sc->dying)
		dwc3_notify(sc, UPS_C_CONNECT_STATUS);
}

static void
dwc3_dev_event(struct dwc3_device *sc, u_int type)
{
	uint32_t speed;

	switch (type) {
	case DEVT_SOF:
		dwc3_iso_sof(sc);
		break;
	case DEVT_DISCONNECT:
	case DEVT_RESET:
		dwc3_disconnect(sc);
		if (sc->phase != CTRL_SETUP)
			dwc3_ctrl_stall(sc);
		break;
	case DEVT_CONNECTED:
		speed = DWC3_READ(sc, DWC3_DSTS) & DSTS_SPEED;
		if (speed != SPEED_HIGH && speed != SPEED_FULL)
			break;
		if (dwc3_ep_config(sc, 0, UE_CONTROL, DWC3_EP0_MPS, 0) != 0 ||
		    dwc3_ep_config(sc, 1, UE_CONTROL, DWC3_EP0_MPS, 0) != 0)
			break;
		sc->high_speed = speed == SPEED_HIGH;
		sc->connected = true;
		dwc3_notify(sc, UPS_C_CONNECT_STATUS);
		break;
	case DEVT_SUSPEND:
	case DEVT_WAKEUP:
		if (sc->connected && sc->suspended != (type == DEVT_SUSPEND)) {
			sc->suspended = type == DEVT_SUSPEND;
			dwc3_notify(sc, UPS_C_SUSPEND);
		}
		break;
	case DEVT_ERRATIC:
	case DEVT_OVERFLOW:
		sc->faulted = true;
		device_printf(sc->bus.parent, "device event error %u\n", type);
		break;
	}
}

static void
dwc3_events(struct dwc3_device *sc)
{
	uint32_t bytes, event, *ring;
	u_int i;

	bytes = DWC3_READ(sc, DWC3_GEVNTCOUNT0) & GEVNTCOUNT_BYTES;
	if (bytes == 0)
		return;
	if (bytes > DWC3_EVENTS) {
		sc->faulted = true;
		device_printf(sc->bus.parent, "invalid event count %u\n", bytes);
		DWC3_WRITE(sc, DWC3_GEVNTSIZ0, GEVNTSIZ_MASK | DWC3_EVENTS);
		return;
	}
	usb_pc_cpu_invalidate(&sc->events);
	ring = sc->events.buffer;
	for (i = 0; i < bytes; i += sizeof(event)) {
		if (sc->faulted)
			break;
		event = le32toh(ring[sc->event_pos / sizeof(event)]);
		sc->event_pos = (sc->event_pos + sizeof(event)) % DWC3_EVENTS;
		if (EV_DEVICE(event))
			dwc3_dev_event(sc, EV_DEV_TYPE(event));
		else if ((event & 1) == 0)
			dwc3_ep_event(sc, event);
	}
	DWC3_WRITE(sc, DWC3_GEVNTCOUNT0, bytes);
}

static void
dwc3_dev_poll(struct usb_bus *bus)
{
	struct dwc3_device *sc = DWC3_BUS2SC(bus);

	USB_BUS_LOCK(bus);
	if (sc->running && !sc->dying) {
		dwc3_events(sc);
		if (sc->faulted)
			dwc3_stop(sc);
	}
	USB_BUS_UNLOCK(bus);
}

static void
dwc3_intr(void *arg)
{

	dwc3_dev_poll(arg);
}

static int
dwc3_dev_reset(struct dwc3_device *sc)
{
	uint32_t v;
	int error;

	v = DWC3_READ(sc, DWC3_DCTL) & ~DCTL_RUN;
	DWC3_WRITE(sc, DWC3_DCTL, v | DCTL_RESET);
	error = dwc3_wait(sc, DWC3_DCTL, DCTL_RESET, 0,
	    DWC3_STATE_TIMEOUT);
	if (error != 0)
		return (error);
	return (dwc3_wait(sc, DWC3_DSTS, DSTS_NOT_READY, 0,
	    DWC3_STATE_TIMEOUT));
}

static int
dwc3_run(struct dwc3_device *sc)
{
	struct usb_page_search page;
	uint64_t addr;
	uint32_t v;
	u_int i;
	int error;

	if (sc->dying)
		return (ENXIO);
	if (sc->running)
		return (sc->faulted ? EIO : 0);
	if (usb_template < 0)
		return (0);
	error = dwc3_dev_reset(sc);
	if (error != 0)
		return (error);

	sc->faulted = false;
	/* Wait for DMA to release its TRBs before reusing an endpoint. */
	v = DWC3_READ(sc, DWC3_GUCTL2);
	DWC3_WRITE(sc, DWC3_GUCTL2, v | GUCTL2_ENDXFER_POLL);
	v = DWC3_READ(sc, DWC3_DCFG);
	v &= ~(DCFG_SPEED | DCFG_ADDRESS | DCFG_LPM_CAP);
	v |= sc->max_speed == USB_SPEED_FULL ? SPEED_FULL : SPEED_HIGH;
	DWC3_WRITE(sc, DWC3_DCFG, v);
	DWC3_WRITE(sc, DWC3_DALEPENA, 0);
	for (i = 0; i < sc->neps; i++) {
		sc->ep[i].allocated = false;
		sc->ep[i].enabled = false;
		sc->ep[i].active = false;
	}
	sc->event_pos = 0;
	usbd_get_page(&sc->events, 0, &page);
	addr = page.physaddr;
	usb_pc_cpu_invalidate(&sc->events);
	DWC3_WRITE(sc, DWC3_GEVNTADRLO0, addr);
	DWC3_WRITE(sc, DWC3_GEVNTADRHI0, addr >> 32);
	DWC3_WRITE(sc, DWC3_GEVNTSIZ0, DWC3_EVENTS);
	DWC3_WRITE(sc, DWC3_GEVNTCOUNT0, 0);

	error = dwc3_ep_cmd(sc, 0, CMD_START_CONFIG, 0, 0);
	for (i = 0; error == 0 && i < 2; i++)
		error = dwc3_ep_config(sc, i, UE_CONTROL, DWC3_EP0_MPS, 0);
	if (error == 0)
		error = dwc3_setup(sc);
	if (error != 0)
		return (error);

	DWC3_WRITE(sc, DWC3_DEVTEN, (1U << DEVT_DISCONNECT) |
	    (1U << DEVT_RESET) | (1U << DEVT_CONNECTED) | (1U << DEVT_WAKEUP) |
	    (1U << DEVT_SUSPEND) | (1U << DEVT_ERRATIC) | (1U << DEVT_OVERFLOW));
	sc->running = true;
	DWC3_WRITE(sc, DWC3_DCTL, DWC3_READ(sc, DWC3_DCTL) | DCTL_RUN);
	error = dwc3_wait(sc, DWC3_DSTS, DSTS_HALTED, 0,
	    DWC3_STATE_TIMEOUT);
	if (error != 0)
		dwc3_stop(sc);
	return (error);
}

static int
dwc3_stop(struct dwc3_device *sc)
{
	sbintime_t end;
	uint32_t count;

	if (!sc->running)
		return (0);
	DWC3_WRITE(sc, DWC3_DEVTEN, 0);
	DWC3_WRITE(sc, DWC3_GEVNTSIZ0, GEVNTSIZ_MASK | DWC3_EVENTS);
	dwc3_disconnect(sc);
	/*
	 * A SETUP packet can arrive before the device stack has a control
	 * transfer to service it.  Return EP0 to the SETUP phase before
	 * clearing Run/Stop so the controller can halt.
	 */
	if (sc->phase != CTRL_SETUP && !sc->faulted)
		dwc3_ctrl_stall(sc);
	DWC3_WRITE(sc, DWC3_DCTL, DWC3_READ(sc, DWC3_DCTL) & ~DCTL_RUN);
	/* A pending event can prevent the device controller from halting. */
	end = sbinuptime() + DWC3_HALT_TIMEOUT;
	while ((DWC3_READ(sc, DWC3_DSTS) & DSTS_HALTED) == 0) {
		count = DWC3_READ(sc, DWC3_GEVNTCOUNT0) & GEVNTCOUNT_BYTES;
		if (count != 0)
			DWC3_WRITE(sc, DWC3_GEVNTCOUNT0, count);
		if (sbinuptime() >= end) {
			sc->faulted = true;
			return (ETIMEDOUT);
		}
		DELAY(DWC3_HALT_POLL_US);
	}
	sc->running = false;
	DWC3_WRITE(sc, DWC3_GEVNTSIZ0, GEVNTSIZ_MASK);
	DWC3_WRITE(sc, DWC3_GEVNTADRLO0, 0);
	DWC3_WRITE(sc, DWC3_GEVNTADRHI0, 0);
	return (0);
}

static void
dwc3_power_sleep(struct usb_bus *bus, uint32_t state)
{
	struct dwc3_device *sc = DWC3_BUS2SC(bus);
	int error;

	USB_BUS_LOCK(bus);
	if (state == USB_HW_POWER_RESUME)
		error = sc->powered ? dwc3_run(sc) : 0;
	else
		error = dwc3_stop(sc);
	USB_BUS_UNLOCK(bus);
	if (error != 0)
		device_printf(bus->parent, "device power change failed: %d\n",
		    error);
}

static const struct usb_device_descriptor dwc3_root_device = {
	.bLength = sizeof(struct usb_device_descriptor),
	.bDescriptorType = UDESC_DEVICE,
	.bcdUSB = { 0, 2 },
	.bDeviceClass = UDCLASS_HUB,
	.bDeviceProtocol = UDPROTO_HSHUBSTT,
	.bMaxPacketSize = 64,
	.bcdDevice = { 0, 1 },
	.iProduct = 1,
	.bNumConfigurations = 1,
};

static const struct {
	struct usb_config_descriptor config;
	struct usb_interface_descriptor iface;
	struct usb_endpoint_descriptor ep;
} __packed dwc3_root_config = {
	.config = {
		.bLength = sizeof(struct usb_config_descriptor),
		.bDescriptorType = UDESC_CONFIG,
		.wTotalLength = { sizeof(dwc3_root_config), 0 },
		.bNumInterface = 1,
		.bConfigurationValue = 1,
		.bmAttributes = UC_BUS_POWERED | UC_SELF_POWERED,
	},
	.iface = {
		.bLength = sizeof(struct usb_interface_descriptor),
		.bDescriptorType = UDESC_INTERFACE,
		.bNumEndpoints = 1,
		.bInterfaceClass = UICLASS_HUB,
	},
	.ep = {
		.bLength = sizeof(struct usb_endpoint_descriptor),
		.bDescriptorType = UDESC_ENDPOINT,
		.bEndpointAddress = UE_DIR_IN | 1,
		.bmAttributes = UE_INTERRUPT,
		.wMaxPacketSize = { 8, 0 },
		.bInterval = 12,
	},
};

static const struct usb_hub_descriptor_min dwc3_root_hub = {
	.bDescLength = sizeof(struct usb_hub_descriptor_min),
	.bDescriptorType = UDESC_HUB,
	.bNbrPorts = 1,
	.wHubCharacteristics = { UHD_PWR_INDIVIDUAL | UHD_OC_NONE, 0 },
};

USB_MAKE_STRING_DESC("D\0W\0C\0" "3\0 \0D\0e\0v\0i\0c\0e\0 \0H\0u\0b",
    dwc3_root_name);

static usb_error_t
dwc3_root_feature(struct dwc3_device *sc, uint16_t feature, bool set)
{
	int error;

	switch (feature) {
	case UHF_PORT_POWER:
		error = set ? dwc3_run(sc) : dwc3_stop(sc);
		if (error != 0)
			return (USB_ERR_IOERROR);
		sc->powered = set;
		break;
	case UHF_C_PORT_CONNECTION:
	case UHF_C_PORT_SUSPEND:
	case UHF_C_PORT_ENABLE:
	case UHF_C_PORT_OVER_CURRENT:
	case UHF_C_PORT_RESET:
		if (set)
			return (USB_ERR_STALLED);
		sc->changes &= ~(1U << (feature - UHF_C_PORT_CONNECTION));
		break;
	case UHF_PORT_SUSPEND:
	case UHF_PORT_RESET:
	case UHF_PORT_ENABLE:
		break;
	default:
		return (USB_ERR_STALLED);
	}
	return (USB_ERR_NORMAL_COMPLETION);
}

static usb_error_t
dwc3_root_exec(struct usb_device *udev, struct usb_device_request *req,
    const void **ptr, uint16_t *len)
{
	struct dwc3_device *sc = DWC3_BUS2SC(udev->bus);
	uint16_t value = UGETW(req->wValue);
	uint16_t index = UGETW(req->wIndex);
	uint16_t status;

	USB_BUS_LOCK_ASSERT(&sc->bus, MA_OWNED);
	*ptr = &sc->port;
	*len = 0;
	memset(&sc->port, 0, sizeof(sc->port));
#define	ROOT_REPLY(d) do {		\
	*ptr = &(d);			\
	*len = sizeof(d);		\
	return (USB_ERR_NORMAL_COMPLETION); \
} while (0)
	switch (req->bmRequestType) {
	case UT_READ_DEVICE:
		switch (req->bRequest) {
		case UR_GET_DESCRIPTOR:
			switch (value) {
			case UDESC_DEVICE << 8:
				ROOT_REPLY(dwc3_root_device);
			case UDESC_CONFIG << 8:
				ROOT_REPLY(dwc3_root_config);
			case UDESC_STRING << 8:
				ROOT_REPLY(usb_string_lang_en);
			case (UDESC_STRING << 8) | 1:
				ROOT_REPLY(dwc3_root_name);
			}
			break;
		case UR_GET_CONFIG:
			ROOT_REPLY(sc->config);
		case UR_GET_STATUS:
			USETW(sc->port.wPortStatus, UDS_SELF_POWERED);
			*len = 2;
			return (USB_ERR_NORMAL_COMPLETION);
		}
		break;
	case UT_WRITE_DEVICE:
		if (req->bRequest == UR_SET_ADDRESS && value < 128)
			return (USB_ERR_NORMAL_COMPLETION);
		if (req->bRequest == UR_SET_CONFIG && value <= 1) {
			sc->config = value;
			return (USB_ERR_NORMAL_COMPLETION);
		}
		break;
	case UT_READ_CLASS_DEVICE:
		if (req->bRequest == UR_GET_DESCRIPTOR && (value & 0xff) == 0)
			ROOT_REPLY(dwc3_root_hub);
		if (req->bRequest == UR_GET_STATUS)
			ROOT_REPLY(sc->port);
		break;
	case UT_READ_CLASS_OTHER:
		if (req->bRequest != UR_GET_STATUS || index != 1)
			break;
		status = UPS_PORT_MODE_DEVICE;
		if (sc->powered)
			status |= UPS_PORT_POWER;
		if (sc->connected) {
			status |= UPS_CURRENT_CONNECT_STATUS | UPS_PORT_ENABLED;
			if (sc->high_speed)
				status |= UPS_HIGH_SPEED;
			if (sc->suspended)
				status |= UPS_SUSPEND;
		}
		USETW(sc->port.wPortStatus, status);
		USETW(sc->port.wPortChange, sc->changes);
		ROOT_REPLY(sc->port);
	case UT_WRITE_CLASS_OTHER:
		if (index == 1 && (req->bRequest == UR_CLEAR_FEATURE ||
		    req->bRequest == UR_SET_FEATURE))
			return (dwc3_root_feature(sc, value,
			    req->bRequest == UR_SET_FEATURE));
		break;
	case UT_READ_INTERFACE:
	case UT_READ_ENDPOINT:
		if (req->bRequest == UR_GET_STATUS ||
		    req->bRequest == UR_GET_INTERFACE) {
			*len = req->bRequest == UR_GET_STATUS ? 2 : 1;
			return (USB_ERR_NORMAL_COMPLETION);
		}
		break;
	case UT_WRITE_INTERFACE:
		if (req->bRequest == UR_SET_INTERFACE && value == 0)
			return (USB_ERR_NORMAL_COMPLETION);
		break;
	case UT_WRITE_ENDPOINT:
		if (req->bRequest == UR_CLEAR_FEATURE && value == UF_ENDPOINT_HALT)
			return (USB_ERR_NORMAL_COMPLETION);
		break;
	}
#undef ROOT_REPLY
	return (USB_ERR_STALLED);
}

static const struct usb_bus_methods dwc3_dev_methods = {
	.roothub_exec = dwc3_root_exec,
	.xfer_setup = dwc3_xfer_setup,
	.xfer_unsetup = dwc3_noop,
	.endpoint_init = dwc3_ep_init,
	.endpoint_uninit = dwc3_ep_uninit,
	.get_hw_ep_profile = dwc3_get_profile,
	.xfer_stall = dwc3_xfer_stall,
	.set_stall = dwc3_set_stall,
	.clear_stall = dwc3_clear_stall,
	.xfer_poll = dwc3_dev_poll,
	.set_hw_power_sleep = dwc3_power_sleep,
};

int
dwc3_device_attach(device_t dev, struct resource *regs,
    enum usb_dev_speed max_speed, struct dwc3_device **out)
{
	struct dwc3_device *sc;
	struct usb_hw_ep_profile *pf;
	struct usb_bus *bus;
	uint32_t id, v;
	u_int i, in, out_eps, total, width;
	int error;

	if (max_speed != USB_SPEED_FULL && max_speed != USB_SPEED_HIGH)
		return (EINVAL);
	if (rman_get_size(regs) < DEPCMD(USB_EP_MAX - 1) + 4)
		return (ENXIO);
	id = bus_read_4(regs, DWC3_GSNPSID);
	/* Synchronous EndTransfer requires DWC_usb3 3.10a or later. */
	if (DWC3_VERSION(id) != DWC3_IP_ID || DWC3_REVISION(id) < 0x310a) {
		device_printf(dev, "unsupported device controller %#x\n", id);
		return (ENXIO);
	}
	v = bus_read_4(regs, DWC3_GHWPARAMS0);
	width = DWC3_GHWPARAMS0_AWIDTH(v);
	v = bus_read_4(regs, DWC3_GHWPARAMS3);
	total = (v >> 12) & 0x3f;
	in = (v >> 18) & 0x1f;
	out_eps = total - in;
	if (width < 32 || width > 64 || in == 0 || out_eps == 0 ||
	    in > USB_EP_MAX / 2 || out_eps > USB_EP_MAX / 2)
		return (ENXIO);

	sc = malloc(sizeof(*sc), M_USB, M_WAITOK | M_ZERO);
	sc->regs = regs;
	sc->max_speed = max_speed;
	sc->neps = 2 * MAX(in, out_eps);
	bus = &sc->bus;
	bus->parent = dev;
	bus->devices = sc->devices;
	bus->devices_max = nitems(sc->devices);
	bus->usbrev = USB_REV_2_0;
	bus->methods = &dwc3_dev_methods;
	bus->dma_bits = width;
	bus->control_ep_quirk = 1;
	for (i = 0; i < sc->neps / 2; i++) {
		pf = &sc->profile[i];
		pf->support_in = i < in;
		pf->support_out = i < out_eps;
		pf->support_control = i == 0;
		pf->support_interrupt = pf->support_bulk = i != 0;
		pf->support_isochronous = i != 0;
		pf->max_in_frame_size = pf->max_out_frame_size =
		    i == 0 ? DWC3_EP0_MPS : 1024;
	}
	error = dwc3_dev_reset(sc);
	if (error != 0)
		goto fail;
	DWC3_WRITE(sc, DWC3_DEVTEN, 0);
	DWC3_WRITE(sc, DWC3_GEVNTSIZ0, GEVNTSIZ_MASK);
	if (usb_bus_mem_alloc_all(bus, bus_get_dma_tag(dev), dwc3_mem)) {
		error = ENOMEM;
		goto fail;
	}
	sc->irq = bus_alloc_resource_any(dev, SYS_RES_IRQ, 0, RF_ACTIVE);
	if (sc->irq == NULL) {
		error = ENXIO;
		goto free_mem;
	}
	error = bus_setup_intr(dev, sc->irq, INTR_TYPE_BIO | INTR_MPSAFE, NULL,
	    dwc3_intr, bus, &sc->cookie);
	if (error != 0)
		goto release_irq;
	bus->bdev = device_add_child(dev, "usbus", DEVICE_UNIT_ANY);
	if (bus->bdev == NULL) {
		error = ENXIO;
		goto teardown;
	}
	device_set_ivars(bus->bdev, bus);
	device_set_desc(bus->bdev, "DWC3 USB 2.0 device controller");
	error = device_probe_and_attach(bus->bdev);
	if (error != 0) {
		device_delete_child(dev, bus->bdev);
		goto teardown;
	}
	device_printf(dev, "DWC3 %#x, %u IN and %u OUT endpoints, "
	    "%u-bit DMA\n", DWC3_REVISION(id), in, out_eps, width);
	*out = sc;
	return (0);

teardown:
	bus_teardown_intr(dev, sc->irq, sc->cookie);
release_irq:
	bus_release_resource(dev, sc->irq);
free_mem:
	usb_bus_mem_free_all(bus, dwc3_mem);
fail:
	free(sc, M_USB);
	return (error);
}

int
dwc3_device_detach(struct dwc3_device *sc)
{
	device_t dev = sc->bus.parent;
	u_int i;
	int error;

	USB_BUS_LOCK(&sc->bus);
	sc->dying = true;
	error = dwc3_stop(sc);
	USB_BUS_UNLOCK(&sc->bus);
	if (error != 0)
		return (error);
	if (sc->bus.bdev != NULL) {
		error = device_delete_child(dev, sc->bus.bdev);
		if (error != 0)
			return (error);
	}
	error = bus_teardown_intr(dev, sc->irq, sc->cookie);
	if (error != 0)
		return (error);
	bus_release_resource(dev, sc->irq);
	for (i = 2; i < sc->neps; i++)
		if (sc->ep[i].iso.pc.buffer != NULL)
			usb_pc_free_mem(&sc->ep[i].iso.pc);
	usb_bus_mem_free_all(&sc->bus, dwc3_mem);
	free(sc, M_USB);
	return (0);
}
