/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/* SpacemiT K3 PCIe and USB3 lane initialization. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/sx.h>
#include <sys/rman.h>
#include <machine/bus.h>

#include <dev/syscon/syscon.h>

#include "syscon_if.h"
#include "k3_phy.h"

#define	LANE_STRIDE		0x400
#define	PHY_RESET		0x04
#define	 WAIT_CDR		(1U << 6)
#define	PHY_CLK			0x08
#define	 PLL_READY		(1U << 0)
#define	 PIPE_CLOCKS		(0xfU << 3)
#define	 REFCLK_24M		(2U << 7)
#define	 INIT_DONE		(1U << 11)
#define	 SSC_OUT		(1U << 23)
#define	PHY_MODE		0x0c
#define	 DYNAMIC_LOCK		(1U << 2)
#define	 LFPS_PERIOD		(3U << 8)
#define	POWER_TX_DUMMY		(1U << 13)
#define	PHY_REFCLK		0x50
#define	 REFCLK_MODE		3U
#define	 REFCLK_DRIVER		1U
#define	 REFCLK_TRI_CODE	(1U << 2)
#define	 REFCLK_LEGACY_DEFAULT	(0x65U << 8)
#define	PHY_CLOCK_BUFFER	0x54
#define	 REFCLK_100M		(1U << 25)
#define	PHY_PLL1		0x58
#define	 PLL_REF_MASK		(0xfU << 12)
#define	 PLL_REF_24M		(1U << 13)
#define	 SSC_DEPTH_MASK		(0xfU << 24)
#define	 SSC_5000PPM		(10U << 24)
#define	 SSC_DOWN		(3U << 28)
#define	PHY_PLL2		0x5c
#define	 REFCLK_RENEGOTIATE	(1U << 20)
#define	 SELECT_REF_100M	(1U << 21)
#define	PHY_RXA			0x60
#define	 RX_RLOAD		(1U << 4)
#define	 RX_RTERM		(8U << 8)
#define	 RX_RC_CAL		(7U << 12)
#define	 RX_CSEL		(8U << 16)
#define	 RX_FORCE_CSEL		(1U << 20)
#define	 RX_PSEL		(4U << 21)
#define	 RX_LOAD		(7U << 24)
#define	 RX_CBOOST		(1U << 27)
#define	 RX_BIAS		(1U << 28)
#define	 RX_DEG1		(3U << 30)
#define	PHY_RXB			0x64
#define	 RXB_MASK		0x00ffffff
#define	 RX_DEG2		(2U << 1)
#define	 RX_ENVOS		(1U << 4)
#define	 RX_RTERM_SEL		(1U << 5)
#define	 RX_MANUAL_CFG		(1U << 7)
#define	 RX_RCELL_VCM		(8U << 8)
#define	 RX_RCELL_BIAS		(8U << 12)
#define	 RX_H1			(8U << 16)
#define	 RX_ADAPT_GAIN		(2U << 20)
#define	PHY_EQ_TIME		0xb4
#define	 AMPLITUDE_OVERRIDE	(1U << 24)
#define	 AMPLITUDE_900MV	(3U << 22)
#define	ADAPT_AFE_RESET_OVERRIDE	((1U << 4) | (1U << 1))
#define	K3_PHY_PLL_POLLS	1000
#define	K3_PHY_PLL_POLL_US	500

#define	SPARE_CAL		0x178
#define	 CAL_START		(1U << 17)
#define	SPARE_HSIO		0x17c
#define	 CAL_DONE		(1U << 8)
#define	 CAL_PTRIM_EN		(1U << 28)
#define	 CAL_NTRIM_EN		(1U << 29)
#define	 CAL_STABLE_VALUE	(1U << 30)
#define	 CAL_STABLE_EN		(1U << 31)
#define	 CAL_OVERRIDE		(CAL_PTRIM_EN | CAL_NTRIM_EN | \
				 CAL_STABLE_VALUE | CAL_STABLE_EN)
#define	 CAL_TRIM		(0xffU << 20)
#define	 CAL_NTRIM		(6U << 24)
#define	 CAL_PTRIM		(10U << 20)

#define	K3_PHY_CAL_POLL_US	500
#define	K3_PHY_CAL_TIMEOUT_US	2000000

static struct sx k3_phy_cal_lock;
SX_SYSINIT(k3_phy_cal, &k3_phy_cal_lock, "K3 PHY calibration");

int
k3_phy_calibrate(device_t dev, struct syscon *spare)
{
	uint32_t val;
	u_int elapsed;
	int error;

	/* The dedicated USB3 PHY and all combo lanes use the same trims. */
	sx_xlock(&k3_phy_cal_lock);
	error = 0;
	val = SYSCON_READ_4(spare, SPARE_HSIO);
	if ((val & CAL_DONE) != 0 || (val & CAL_OVERRIDE) == CAL_OVERRIDE)
		goto out;
	error = SYSCON_MODIFY_4(spare, SPARE_CAL, 0, CAL_START);
	if (error != 0)
		goto out;
	for (elapsed = 0; elapsed < K3_PHY_CAL_TIMEOUT_US;
	    elapsed += K3_PHY_CAL_POLL_US) {
		DELAY(K3_PHY_CAL_POLL_US);
		if ((SYSCON_READ_4(spare, SPARE_HSIO) & CAL_DONE) != 0)
			goto out;
	}

	device_printf(dev, "calibration timed out, using fixed trim values\n");
	error = SYSCON_MODIFY_4(spare, SPARE_HSIO, CAL_TRIM,
	    CAL_OVERRIDE | CAL_NTRIM | CAL_PTRIM);
out:
	sx_xunlock(&k3_phy_cal_lock);
	return (error);
}

static void
k3_phy_update(struct resource *r, bus_size_t reg, uint32_t clear,
    uint32_t set)
{

	bus_write_4(r, reg, (bus_read_4(r, reg) & ~clear) | set);
}

static void
k3_phy_rx(struct resource *r, bus_size_t lane)
{

	bus_write_4(r, lane + PHY_RXA, RX_RLOAD | RX_RTERM | RX_RC_CAL |
	    RX_CSEL | RX_FORCE_CSEL | RX_PSEL | RX_LOAD | RX_CBOOST |
	    RX_BIAS | RX_DEG1);
	k3_phy_update(r, lane + PHY_RXB, RXB_MASK, RX_DEG2 | RX_ENVOS |
	    RX_RTERM_SEL | RX_MANUAL_CFG | RX_RCELL_VCM | RX_RCELL_BIAS |
	    RX_H1 | RX_ADAPT_GAIN);
}

void
k3_phy_init_pcie(struct resource *r, bus_size_t base, u_int width)
{
	bus_size_t lane;
	u_int i;

	k3_phy_update(r, base + PHY_PLL1, PLL_REF_MASK, PLL_REF_24M);
	k3_phy_update(r, base + PHY_PLL2, SELECT_REF_100M, 0);
	for (i = 0; i < width; i++)
		k3_phy_update(r, base + i * LANE_STRIDE + PHY_REFCLK,
		    REFCLK_MODE, 0);
	k3_phy_update(r, base + PHY_PLL2, 0, REFCLK_RENEGOTIATE);
	/* A full write to lane 0 restarts reference clock negotiation. */
	bus_write_4(r, base + PHY_REFCLK, REFCLK_DRIVER | REFCLK_TRI_CODE |
	    REFCLK_LEGACY_DEFAULT);
	k3_phy_update(r, base + PHY_PLL1, SSC_DEPTH_MASK, 0);
	for (i = 0; i < width; i++) {
		lane = base + i * LANE_STRIDE;
		k3_phy_update(r, lane + K3_PHY_POWER, 0, POWER_TX_DUMMY);
		k3_phy_update(r, lane + PHY_RESET, WAIT_CDR, 0);
		k3_phy_update(r, lane + PHY_MODE, 0, DYNAMIC_LOCK);
		k3_phy_rx(r, lane);
		k3_phy_update(r, lane + PHY_CLK, 0, INIT_DONE);
	}
}

void
k3_phy_init_usb3(struct resource *r, bus_size_t base)
{

	k3_phy_update(r, base + PHY_RESET, WAIT_CDR, 0);
	k3_phy_update(r, base + PHY_CLOCK_BUFFER, REFCLK_100M, 0);
	bus_write_4(r, base + PHY_PLL1, PLL_REF_24M | SSC_5000PPM | SSC_DOWN);
	k3_phy_update(r, base + PHY_PLL2, SELECT_REF_100M, 0);
	k3_phy_update(r, base + PHY_MODE, 0, LFPS_PERIOD);
	k3_phy_update(r, base + K3_PHY_ADAPT, 0, ADAPT_AFE_RESET_OVERRIDE);
	k3_phy_update(r, base + PHY_EQ_TIME, 0,
	    AMPLITUDE_OVERRIDE | AMPLITUDE_900MV);
	k3_phy_rx(r, base);
	bus_write_4(r, base + PHY_CLK,
	    INIT_DONE | SSC_OUT | REFCLK_24M | PIPE_CLOCKS);
}

int
k3_phy_wait_pll(struct resource *r, bus_size_t base)
{
	u_int i;

	fence();
	for (i = 0; i < K3_PHY_PLL_POLLS; i++) {
		if ((bus_read_4(r, base + PHY_CLK) & PLL_READY) != 0)
			return (0);
		DELAY(K3_PHY_PLL_POLL_US);
	}
	return (ETIMEDOUT);
}
