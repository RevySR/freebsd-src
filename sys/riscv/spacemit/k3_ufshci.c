/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/conf.h>
#include <sys/kernel.h>
#include <sys/module.h>
#include <sys/rman.h>
#include <sys/time.h>

#include <machine/bus.h>

#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/clk/clk.h>
#include <dev/hwreset/hwreset.h>
#include <dev/ufshci/ufshci_private.h>
#include <dev/ufshci/ufshci_reg.h>

#define	SYSCLK_1US	0x00c0
#define	TX_SYMBOL_CLK	0x00c4
#define	 TX_SYMBOL_CLK_K3	0x800
#define	LINK_TIMER	0x00d8
#define	 LINK_TIMER_B0_MAX	0xfffffff0
#define	PHY_RESET	0x1b00
#define	 PHY_RESET_N		(1U << 0)
#define	 PHY_CORE_RESET_N	(1U << 1)
#define	PHY_POWER	0x1b04
#define	 POWER_UP	0x87f
#define	 RESET_HIBERN8	0xb7f
#define	 PLL_LOCK	(1U << 31)
#define	PHY_ACCESS	0x1b08
#define	PHY_IO		0x1b0c
#define	 REFCLK_ENABLE	(1U << 8)
#define	 DEVICE_RESET_N	(1U << 0)
#define	PHY_ANALOG(n)	(0x1c00 + (n) * 4)

/* M-PHY and UniPro attributes used during link and power changes. */
#define	TX_LCC_ENABLE		0x2c
#define	TX_MIN_ACTIVATETIME	0x33
#define	RX_HIBERN8_CTRL		0xf1
#define	TX_EQ_CTRL		0xe8
#define	DL_FC0_PROT_TIMEOUT	0x2041
#define	TX_FSM_STATE	0x41
#define	 TX_HIBERN8	1
#define	ANA_HSGEAR	0xc1
#define	POWER_FASTAUTO	0x44
#define	K3UFS_LOCK_POLLS	1000
#define	K3UFS_LOCK_POLL_US	10
#define	K3UFS_PHY_RESET_DELAY_US	20
#define	K3UFS_PHY_POWER_DELAY_US	1000
#define	K3UFS_PHY_CONFIG_DELAY_US	5000
#define	K3UFS_MAX_HS_GEAR	3
#define	K3UFS_LANE_COUNT	2
#define	K3UFS_HS_SETTLE_US	10000
#define	K3UFS_RESUME_DELAY_US	500
#define	K3UFS_POWER_MODE_MASK	0x0f
#define	K3UFS_POWER_MODE_SHIFT	4
#define	K3UFS_POWER_MODE_PWM	2
#define	K3UFS_POWER_MODE_FAST	5
#define	K3UFS_RX_LANE(n)	(4 + (n))
#define	K3UFS_HIBERNATE_TIMEOUT_MS	100
#define	K3UFS_HIBERNATE_POLL_US	100
#define	K3UFS_REFCLK_HZ	19200000
#define	K3UFS_AXI_MIN_HZ	1000000
#define	K3UFS_RESOURCE_SIZE	0x2000

struct k3ufs_softc {
	struct ufshci_controller ctrlr;
	clk_t axi;
	clk_t ref;
	hwreset_t reset;
	uint32_t sysclk;
	bool axi_on, ref_on, reset_deasserted;
};

struct k3ufs_attr {
	uint16_t attr;
	uint16_t selector;
	uint32_t value;
};

static int
k3ufs_set(struct ufshci_controller *c, uint16_t attr, uint16_t sel, uint32_t v)
{
	struct ufshci_uic_cmd cmd;
	uint32_t unused;

	cmd.opcode = UFSHCI_DME_SET;
	cmd.argument1 = ((uint32_t)attr << 16) | sel;
	cmd.argument2 = UFSHCI_ATTR_SET_TYPE_NORMAL << 16;
	cmd.argument3 = v;
	/* Require acknowledgement of the PHY attribute. */
	return (ufshci_uic_send_cmd(c, &cmd, &unused));
}

static int
k3ufs_lock(struct ufshci_controller *c)
{
	int i;

	for (i = 0; i < K3UFS_LOCK_POLLS; i++) {
		if (bus_read_4(c->resource, PHY_POWER) & PLL_LOCK)
			return (0);
		DELAY(K3UFS_LOCK_POLL_US);
	}
	ufshci_printf(c, "M-PHY PLL did not lock\n");
	return (ETIMEDOUT);
}

static int
k3ufs_pre_link(struct ufshci_controller *c)
{
	/*
	 * UniPro 1.6 attribute, selector and value, in programming order.
	 * Each high-speed gear needs a sync length and a prepare length.
	 */
	static const struct k3ufs_attr params[] = {
		{ 0x1552, 0, 79 }, { 0x1553, 0, 15 },
		{ 0x1554, 0, 79 }, { 0x1555, 0, 15 },
		{ 0x1556, 0, 79 }, { 0x1557, 0, 15 },
		/* MK2 extension, scrambling and TX skip period. */
		{ 0x155a, 0, 0 }, { 0x155b, 0, 1 }, { 0x155c, 0, 1 },
		{ 0x155d, 0, 250 }, { 0x155e, 0, 0 }, { 0x155f, 0, 0 },
		{ 0x1585, 0, 1 }, { PA_Granularity, 0, 1 }, { 0x15ab, 0, 0 },
		/* Stall, activation and trailing clock timings. */
		{ 0x15a3, 0, 15 }, { PA_TActivate, 0, 100 }, { 0x1564, 0, 100 },
		/* RX prepare, Hibern8, burst closure and stall on both lanes. */
		{ 0x8d, K3UFS_RX_LANE(0), 11 },
		{ 0x8d, K3UFS_RX_LANE(1), 11 },
		{ 0xf4, K3UFS_RX_LANE(0), 0x9f },
		{ 0xf4, K3UFS_RX_LANE(1), 0x9f },
		{ 0x8e, K3UFS_RX_LANE(0), 15 },
		{ 0x8e, K3UFS_RX_LANE(1), 15 },
		{ 0x88, K3UFS_RX_LANE(0), 255 },
		{ 0x88, K3UFS_RX_LANE(1), 255 },
		/* TX and RX Hibern8 time capabilities. */
		{ 0x0f, 0, 100 }, { 0x0f, 1, 100 },
		{ 0x92, K3UFS_RX_LANE(0), 100 },
		{ 0x92, K3UFS_RX_LANE(1), 100 },
		/* TX equalization and RX garbage count. */
		{ 0xcd, 0, 5 },
		{ 0xf2, K3UFS_RX_LANE(0), 0x9f },
		{ 0xf2, K3UFS_RX_LANE(1), 0x9f },
		{ 0xfc, 0, 0xfc },
	};
	struct k3ufs_softc *sc = device_get_softc(c->dev);
	struct resource *r = c->resource;
	int error;
	u_int i;

	/* Release the PHY and core resets, then pulse the Hibern8 reset. */
	bus_write_4(r, PHY_IO, 0);
	DELAY(K3UFS_PHY_RESET_DELAY_US);
	bus_write_4(r, PHY_RESET, 0);
	DELAY(K3UFS_PHY_RESET_DELAY_US);
	bus_write_4(r, PHY_POWER, 0);
	DELAY(K3UFS_PHY_RESET_DELAY_US);
	bus_write_4(r, PHY_RESET, PHY_CORE_RESET_N | PHY_RESET_N);
	DELAY(K3UFS_PHY_POWER_DELAY_US);
	bus_write_4(r, PHY_POWER, POWER_UP);
	DELAY(K3UFS_PHY_POWER_DELAY_US);
	bus_write_4(r, PHY_POWER, RESET_HIBERN8);
	DELAY(K3UFS_PHY_POWER_DELAY_US);
	bus_write_4(r, PHY_POWER, POWER_UP);
	DELAY(K3UFS_PHY_POWER_DELAY_US);
	bus_write_4(r, PHY_IO, REFCLK_ENABLE | DEVICE_RESET_N);
	DELAY(K3UFS_PHY_POWER_DELAY_US);
	error = k3ufs_lock(c);
	if (error != 0)
		return (error);

	bus_write_4(r, PHY_ACCESS, 1);
	DELAY(K3UFS_PHY_RESET_DELAY_US);
	bus_write_4(r, PHY_ANALOG(ANA_HSGEAR), 0);
	bus_write_4(r, PHY_ANALOG(0xc2), 0);
	DELAY(K3UFS_PHY_RESET_DELAY_US);
	bus_write_4(r, PHY_ACCESS, 0);
	DELAY(K3UFS_PHY_CONFIG_DELAY_US);
	for (i = 0; i < nitems(params); i++) {
		error = k3ufs_set(c, params[i].attr, params[i].selector,
		    params[i].value);
		if (error != 0)
			return (error);
	}
	ufshci_mmio_write_4(c, ahit, 0);
	bus_write_4(r, SYSCLK_1US, (sc->sysclk + 500000ULL) / 1000000);
	bus_write_4(r, TX_SYMBOL_CLK, TX_SYMBOL_CLK_K3);
	bus_write_4(r, LINK_TIMER, LINK_TIMER_B0_MAX);
	return (0);
}

static int
k3ufs_post_link(struct ufshci_controller *c)
{
	static const uint8_t tx_eq[] = { 0x97, 0xd7, 0x17 };
	u_int i;
	int error;

	(void)ufshci_mmio_read_4(c, uecpa);
	for (i = 0; i < nitems(tx_eq); i++) {
		error = k3ufs_set(c, TX_EQ_CTRL, 0, tx_eq[i]);
		if (error != 0)
			return (error);
	}
	return (k3ufs_set(c, DL_FC0_PROT_TIMEOUT, 0, UINT16_MAX));
}

static int
k3ufs_prepare_hs(struct ufshci_controller *c)
{
	uint32_t tx, rx, peer;
	u_int lane;

	if (ufshci_uic_send_dme_peer_get(c, PA_MaxRxHSGear, &peer) != 0 ||
	    ufshci_uic_send_dme_get(c, PA_ConnectedTxDataLanes, &tx) != 0 ||
	    ufshci_uic_send_dme_get(c, PA_ConnectedRxDataLanes, &rx) != 0)
		return (ENXIO);
	c->hs_gear = MIN(K3UFS_MAX_HS_GEAR, MIN(peer, c->max_rx_hs_gear));
	c->tx_lanes = MIN(K3UFS_LANE_COUNT, MIN(tx, c->max_tx_lanes));
	c->rx_lanes = MIN(K3UFS_LANE_COUNT, MIN(rx, c->max_rx_lanes));
	if (c->hs_gear == 0 || c->tx_lanes == 0 || c->rx_lanes == 0)
		return (ENXIO);
	for (lane = 0; lane < K3UFS_LANE_COUNT; lane++) {
		/* Disable TX link credit control and minimum activation time. */
		if (k3ufs_set(c, TX_LCC_ENABLE, lane, 0) != 0 ||
		    k3ufs_set(c, TX_MIN_ACTIVATETIME, lane, 0) != 0)
			return (EIO);
	}
	if (k3ufs_set(c, ANA_HSGEAR, 0, 0x25) != 0)
		return (EIO);
	DELAY(K3UFS_HS_SETTLE_US);
	return (k3ufs_lock(c));
}

static int
k3ufs_post_power(struct ufshci_controller *c)
{

	DELAY(K3UFS_HS_SETTLE_US);
	if (k3ufs_lock(c) != 0)
		return (ETIMEDOUT);
	return (k3ufs_set(c, ANA_HSGEAR, 0, 0));
}

static int
k3ufs_pre_power(struct ufshci_controller *c)
{
	uint32_t mode;

	if (ufshci_uic_send_dme_get(c, PA_PWRMode, &mode) != 0)
		return (EIO);
	/* The K3 PHY needs FASTAUTO between PWM and FAST. */
	if (((mode & K3UFS_POWER_MODE_MASK) != K3UFS_POWER_MODE_PWM &&
	    (mode & K3UFS_POWER_MODE_MASK) != K3UFS_POWER_MODE_FAST) ||
	    ((mode >> K3UFS_POWER_MODE_SHIFT) != K3UFS_POWER_MODE_PWM &&
	    (mode >> K3UFS_POWER_MODE_SHIFT) != K3UFS_POWER_MODE_FAST))
		return (0);
	if (k3ufs_set(c, PA_PWRMode, 0, POWER_FASTAUTO) != 0 ||
	    ufshci_uic_power_mode_ready(c) != 0)
		return (EIO);
	return (k3ufs_post_power(c));
}

static int
k3ufs_rx_hibern8(struct ufshci_controller *c, uint32_t value)
{
	int error;

	for (int lane = 0; lane < K3UFS_LANE_COUNT; lane++) {
		error = k3ufs_set(c, RX_HIBERN8_CTRL,
		    K3UFS_RX_LANE(lane), value);
		if (error != 0)
			return (error);
	}
	return (0);
}

static int
k3ufs_pre_hibernate(struct ufshci_controller *c)
{
	int error;

	error = k3ufs_rx_hibern8(c, 0x84);
	if (error == 0)
		error = k3ufs_rx_hibern8(c, 0x85);
	return (error);
}

/* Both transmitters must reach Hibern8 before switching off the M-PHY. */
static int
k3ufs_wait_hibern8(struct ufshci_controller *c)
{
	struct ufshci_uic_cmd cmd = { .opcode = UFSHCI_DME_GET };
	sbintime_t deadline;
	uint32_t state[K3UFS_LANE_COUNT];
	int error, lane;

	deadline = sbinuptime() + K3UFS_HIBERNATE_TIMEOUT_MS * SBT_1MS;
	do {
		for (lane = 0; lane < K3UFS_LANE_COUNT; lane++) {
			cmd.argument1 = (TX_FSM_STATE << 16) | lane;
			error = ufshci_uic_send_cmd(c, &cmd, &state[lane]);
			if (error != 0)
				return (error);
		}
		if (state[0] == TX_HIBERN8 && state[1] == TX_HIBERN8)
			return (0);
		DELAY(K3UFS_HIBERNATE_POLL_US);
	} while (sbinuptime() < deadline);
	return (ETIMEDOUT);
}

static int
k3ufs_power_down(struct ufshci_controller *c, u_int wait_us)
{
	int error;

	if ((error = k3ufs_wait_hibern8(c)) != 0 ||
	    (error = k3ufs_rx_hibern8(c, 0x84)) != 0 ||
	    (error = k3ufs_rx_hibern8(c, 0x80)) != 0 ||
	    (error = k3ufs_set(c, 0xdd, 0, 0x57)) != 0 ||
	    (error = k3ufs_set(c, 0xdd, 0, 0xd7)) != 0 ||
	    (error = k3ufs_set(c, TX_EQ_CTRL, 0, 0x57)) != 0 ||
	    (error = k3ufs_set(c, TX_EQ_CTRL, 0, 0xd7)) != 0)
		return (error);
	bus_write_4(c->resource, PHY_POWER, 0);
	fence();
	DELAY(wait_us);
	bus_write_4(c->resource, PHY_IO, DEVICE_RESET_N);
	fence();
	return (0);
}

static int
k3ufs_power_up(struct ufshci_controller *c)
{
	struct resource *r = c->resource;
	int error;

	bus_write_4(r, PHY_IO, REFCLK_ENABLE | DEVICE_RESET_N);
	bus_write_4(r, PHY_POWER, POWER_UP);
	fence();
	bus_write_4(r, PHY_POWER, RESET_HIBERN8);
	fence();
	DELAY(K3UFS_RESUME_DELAY_US);
	bus_write_4(r, PHY_POWER, POWER_UP);
	fence();
	if ((error = k3ufs_lock(c)) != 0 ||
	    (error = k3ufs_set(c, 0xdd, 0, 0x57)) != 0 ||
	    (error = k3ufs_set(c, TX_EQ_CTRL, 0, 0x57)) != 0)
		return (error);
	return (0);
}

static int
k3ufs_suspend(device_t dev)
{
	struct k3ufs_softc *sc = device_get_softc(dev);
	struct ufshci_controller *c = &sc->ctrlr;
	u_int wait_us;
	int error;

	if (!c->ufs_dev.power_mode_supported)
		return (0);
	wait_us = ufshci_dev_ref_clk_wait(c);
	error = ufshci_req_queue_power_pause(&c->transfer_req_queue);
	if (error != 0)
		return (error);
	error = ufshci_ctrlr_suspend(c, POWER_STYPE_STANDBY);
	if (error == 0 && c->ufs_dev.power_mode_supported) {
		error = k3ufs_power_down(c, wait_us);
		if (error == 0)
			return (0);
	}
	/* Recovery must take ownership before deferred I/O is released. */
	if (error != 0)
		ufshci_ctrlr_reset(c);
	ufshci_req_queue_power_resume(&c->transfer_req_queue);
	return (error);
}

static int
k3ufs_resume(device_t dev)
{
	struct k3ufs_softc *sc = device_get_softc(dev);
	struct ufshci_controller *c = &sc->ctrlr;
	int error;

	if (!c->ufs_dev.power_mode_supported)
		return (0);
	error = k3ufs_power_up(c);
	if (error == 0)
		error = ufshci_ctrlr_resume(c, POWER_STYPE_AWAKE);
	if (error != 0)
		ufshci_ctrlr_reset(c);
	ufshci_req_queue_power_resume(&c->transfer_req_queue);
	return (error);
}

static const struct ufshci_platform_ops k3ufs_ops = {
	.pre_link = k3ufs_pre_link,
	.post_link = k3ufs_post_link,
	.prepare_hs = k3ufs_prepare_hs,
	.pre_power = k3ufs_pre_power,
	.post_power = k3ufs_post_power,
	.pre_hibernate = k3ufs_pre_hibernate,
};

static int
k3ufs_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "spacemit,k3-ufshc"))
		return (ENXIO);
	device_set_desc(dev, "SpacemiT K3 UFS host controller");
	return (BUS_PROBE_DEFAULT);
}

static void
k3ufs_release(struct k3ufs_softc *sc)
{

	if (sc->reset_deasserted) {
		(void)hwreset_assert(sc->reset);
		sc->reset_deasserted = false;
	}
	if (sc->ref_on) {
		(void)clk_disable(sc->ref);
		sc->ref_on = false;
	}
	if (sc->axi_on) {
		(void)clk_disable(sc->axi);
		sc->axi_on = false;
	}
	if (sc->reset != NULL)
		hwreset_release(sc->reset);
	if (sc->ref != NULL)
		clk_release(sc->ref);
	if (sc->axi != NULL)
		clk_release(sc->axi);
}

static int
k3ufs_opp(phandle_t node, uint64_t ref, uint64_t *rate)
{
	phandle_t table, opp;
	pcell_t xref, hz[4];
	uint64_t axi, best, refclk;

	if (!OF_hasprop(node, "operating-points-v2"))
		return (0);
	if (OF_getencprop(node, "operating-points-v2", &xref, sizeof(xref)) !=
	    sizeof(xref))
		return (EINVAL);
	table = OF_node_from_xref(xref);
	if (table == xref || !ofw_bus_node_status_okay(table) ||
	    !ofw_bus_node_is_compatible(table, "operating-points-v2"))
		return (ENXIO);

	/* K3 lists the AXI rate first and the fixed reference rate second. */
	best = 0;
	for (opp = OF_child(table); opp != 0; opp = OF_peer(opp)) {
		if (!ofw_bus_node_status_okay(opp) ||
		    OF_hasprop(opp, "opp-suspend") ||
		    OF_hasprop(opp, "turbo-mode") ||
		    OF_hasprop(opp, "opp-microvolt") ||
		    OF_hasprop(opp, "required-opps") ||
		    OF_hasprop(opp, "opp-supported-hw"))
			continue;
		if (OF_getencprop(opp, "opp-hz", hz, sizeof(hz)) != sizeof(hz))
			return (EINVAL);
		axi = ((uint64_t)hz[0] << 32) | hz[1];
		refclk = ((uint64_t)hz[2] << 32) | hz[3];
		if (refclk == ref && axi > best)
			best = axi;
	}
	if (best == 0)
		return (ERANGE);
	*rate = best;
	return (0);
}

static int
k3ufs_set_clock(struct k3ufs_softc *sc, phandle_t node)
{
	uint64_t current, rate, ref;
	int error;

	if ((error = clk_get_freq(sc->axi, &current)) != 0 ||
	    (error = clk_get_freq(sc->ref, &ref)) != 0)
		return (error);
	rate = current;
	error = k3ufs_opp(node, ref, &rate);
	if (error != 0)
		return (error);
	if (ref != K3UFS_REFCLK_HZ || rate < K3UFS_AXI_MIN_HZ || rate > UINT32_MAX)
		return (ERANGE);
	if (rate != current) {
		if ((error = clk_test_freq(sc->axi, rate, 0)) != 0 ||
		    (error = hwreset_assert(sc->reset)) != 0 ||
		    (error = clk_set_freq(sc->axi, rate, 0)) != 0 ||
		    (error = clk_get_freq(sc->axi, &current)) != 0)
			return (error);
		if (current != rate)
			return (EIO);
	}
	sc->sysclk = rate;
	return (0);
}

static int
k3ufs_attach(device_t dev)
{
	struct k3ufs_softc *sc = device_get_softc(dev);
	struct ufshci_controller *c = &sc->ctrlr;
	phandle_t node = ofw_bus_get_node(dev);
	pcell_t lanes;
	int error;

	if (OF_getencprop(node, "lanes-per-direction", &lanes,
	    sizeof(lanes)) != sizeof(lanes) || lanes != K3UFS_LANE_COUNT)
		return (EINVAL);
	if ((error = clk_get_by_ofw_name(dev, node, "axi", &sc->axi)) != 0 ||
	    (error = clk_get_by_ofw_name(dev, node, "ref_clk", &sc->ref)) != 0 ||
	    (error = hwreset_get_by_ofw_idx(dev, node, 0, &sc->reset)) != 0)
		goto release;
	error = k3ufs_set_clock(sc, node);
	if (error != 0) {
		device_printf(dev, "Cannot configure UFS clocks: %d\n", error);
		goto release;
	}
	error = clk_enable(sc->axi);
	if (error != 0)
		goto release;
	sc->axi_on = true;
	error = clk_enable(sc->ref);
	if (error != 0)
		goto release;
	sc->ref_on = true;
	error = hwreset_deassert(sc->reset);
	if (error != 0)
		goto release;
	sc->reset_deasserted = true;

	c->dev = dev;
	c->num_io_queues = 1;
	c->platform = &k3ufs_ops;
	c->ref_clk = UFSHCI_REF_CLK_19_2MHz;
	c->hs_series = UFSHCI_HS_SERIES_B;
	c->quirks = UFSHCI_QUIRK_PRESERVE_REF_CLK |
	    UFSHCI_QUIRK_BROKEN_AUTO_HIBERNATE;
	c->resource = bus_alloc_resource_any(dev, SYS_RES_MEMORY,
	    &c->resource_id, RF_ACTIVE);
	error = ENXIO;
	if (c->resource == NULL)
		goto release;
	if (rman_get_size(c->resource) < K3UFS_RESOURCE_SIZE ||
	    !UFSHCIV(UFSHCI_CAP_REG_64AS, bus_read_4(c->resource, 0)))
		goto fail;
	c->bus_tag = rman_get_bustag(c->resource);
	c->bus_handle = rman_get_bushandle(c->resource);
	c->regs = (struct ufshci_registers *)c->bus_handle;
	c->res = bus_alloc_resource_any(dev, SYS_RES_IRQ, &c->rid, RF_ACTIVE);
	if (c->res == NULL)
		goto fail;
	ufshci_mmio_write_4(c, ie, 0);
	error = bus_setup_intr(dev, c->res, INTR_TYPE_MISC | INTR_MPSAFE,
	    NULL, ufshci_ctrlr_shared_handler, c, &c->tag);
	if (error != 0) {
		bus_release_resource(dev, SYS_RES_IRQ, c->rid, c->res);
		goto fail;
	}
	error = ufshci_attach(dev);
	if (error == 0)
		return (0);
	goto release;
fail:
	bus_release_resource(dev, SYS_RES_MEMORY, c->resource_id, c->resource);
release:
	k3ufs_release(sc);
	return (error);
}

static int
k3ufs_detach(device_t dev)
{
	int error;

	error = ufshci_detach(dev);
	if (error == 0)
		k3ufs_release(device_get_softc(dev));
	return (error);
}

static device_method_t k3ufs_methods[] = {
	DEVMETHOD(device_probe,		k3ufs_probe),
	DEVMETHOD(device_attach,	k3ufs_attach),
	DEVMETHOD(device_detach,	k3ufs_detach),
	DEVMETHOD(device_suspend,	k3ufs_suspend),
	DEVMETHOD(device_resume,	k3ufs_resume),
	DEVMETHOD_END
};

static driver_t k3ufs_driver = {
	"ufshci", k3ufs_methods, sizeof(struct k3ufs_softc)
};
DRIVER_MODULE(k3_ufshci, simplebus, k3ufs_driver, 0, 0);
