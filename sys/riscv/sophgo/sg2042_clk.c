/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>
#include <sys/time.h>
#include <machine/bus.h>

#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#include <dev/clk/clk.h>
#include <dev/syscon/syscon.h>
#include <dev/syscon/syscon_generic.h>
#include <dt-bindings/clock/sophgo,sg2042-clkgen.h>
#include <dt-bindings/clock/sophgo,sg2044-clk.h>
#include <dt-bindings/clock/sophgo,sg2044-pll.h>
#include "syscon_if.h"

/* Address bit 39 selects the second SG2042 socket. */
#define	SG2042_SOCKET1	(1ULL << 39)

#define	PLL_STATUS	0x00
#define	PLL_ENABLE	0x04
#define	MPLL_CONTROL	0x28
#define	PLL_UPDATE(n)	(1U << (n))
#define	PLL_LOCK(n)	(1U << (8 + (n)))
#define	PLL_DIV_MASK	0x0fff773fU
#define	MPLL		0
#define	FPLL		3
#define	DIV_GATE	(1U << 4)
#define	CLKSEL		0x20
#define	CLKDIV(n)	(0x40 + 4 * (n))
#define	DIV_RUN		(1U << 0)
#define	DIV_SELECT	(1U << 3)
#define	DIV_SHIFT	16

static driver_t sgpll_driver;

struct sgclk_softc {
	struct syscon	*syscon;
	struct sgclk_softc *pll;
	struct sgclk_softc *generator;
	struct clknode	*mux[2];
	struct clknode	*mux44[7];
	struct resource	*regs;
	struct mtx	lock;
	struct clkdom	*dom;
};

enum sgclk_type { PLL, DIV, GATE, MUX, PLL44, BRANCH44, MUX44 };
struct sgclk_def {
	const char	*name;
	const char	*parent;
	const char	*alt;
	enum sgclk_type	type;
	uint16_t	reg;
	uint16_t	reset_div;
	uint8_t		bit;
	bool		readonly;
	uint8_t		mux_id;		/* Downstream system mux, if any. */
};

#define	SG_BRANCH(n, p, r, d, m) \
	{ n, p, NULL, DIV, CLKDIV(r), d, 5, false, m }
#define	SG_DIV(n, p, r, w, d)	{ n, p, NULL, DIV, CLKDIV(r), d, w, false }
#define	SG_RO(n, p, r, w, d)	{ n, p, NULL, DIV, CLKDIV(r), d, w, true }
#define	SG_GATE(n, p, b)	{ n, p, NULL, GATE, 4 * ((b) / 32), 0, (b) % 32 }
#define	SG_KEEP(n, p, b)	{ n, p, NULL, GATE, 4 * ((b) / 32), 0, (b) % 32, true }
#define	SG_SRC(n, p, r)		{ n, p, NULL, GATE, CLKDIV(r), 0, 4, true }
#define	SG_MUX(n, a, b, s)	{ n, a, b, MUX, CLKSEL, 0, s, true }

/* Index by the clock specifier in the SG2042 clock-generator binding. */
static const struct sgclk_def gen[] = {
	[DIV_CLK_MPLL_RP_CPU_NORMAL_0] =
	    SG_BRANCH("cpu_div0", "cpu_src0", 0, 1, MUX_CLK_RP_CPU_NORMAL),
	[DIV_CLK_MPLL_AXI_DDR_0] =
	    SG_BRANCH("axi_div0", "axi_src0", 25, 2, MUX_CLK_AXI_DDR),
	[DIV_CLK_FPLL_DDR01_1] = SG_RO("ddr01_div1", "ddr01_src1", 28, 5, 1),
	[DIV_CLK_FPLL_DDR23_1] = SG_RO("ddr23_div1", "ddr23_src1", 30, 5, 1),
	[DIV_CLK_FPLL_RP_CPU_NORMAL_1] =
	    SG_BRANCH("cpu_div1", "cpu_src1", 1, 1, MUX_CLK_RP_CPU_NORMAL),
	[DIV_CLK_FPLL_50M_A53] = SG_DIV("div_50m", "fpll", 2, 8, 20),
	[DIV_CLK_FPLL_TOP_RP_CMN_DIV2] = SG_RO("div_bus", "cpu_mux", 3, 16, 2),
	[DIV_CLK_FPLL_UART_500M] = SG_RO("div_uart", "fpll", 4, 7, 2),
	[DIV_CLK_FPLL_AHB_LPC] = SG_DIV("div_lpc", "fpll", 5, 16, 5),
	[DIV_CLK_FPLL_EFUSE] = SG_DIV("div_efuse", "fpll", 14, 7, 40),
	[DIV_CLK_FPLL_TX_ETH0] = SG_DIV("div_eth_tx", "fpll", 16, 11, 8),
	[DIV_CLK_FPLL_PTP_REF_I_ETH0] =
	    SG_DIV("div_eth_ptp", "fpll", 17, 8, 20),
	[DIV_CLK_FPLL_REF_ETH0] = SG_DIV("div_eth_ref", "fpll", 18, 8, 40),
	[DIV_CLK_FPLL_EMMC] = SG_DIV("div_emmc", "fpll", 19, 5, 10),
	[DIV_CLK_FPLL_SD] = SG_DIV("div_sd", "fpll", 21, 5, 10),
	[DIV_CLK_FPLL_TOP_AXI0] = SG_RO("div_axi0", "fpll", 23, 5, 10),
	[DIV_CLK_FPLL_TOP_AXI_HSPERI] = SG_RO("div_hs", "fpll", 24, 5, 4),
	[DIV_CLK_FPLL_AXI_DDR_1] =
	    SG_BRANCH("axi_div1", "axi_src1", 26, 1, MUX_CLK_AXI_DDR),
	[DIV_CLK_FPLL_DIV_TIMER1] = SG_DIV("div_timer1", "div_50m", 6, 16, 1),
	[DIV_CLK_FPLL_DIV_TIMER2] = SG_DIV("div_timer2", "div_50m", 7, 16, 1),
	[DIV_CLK_FPLL_DIV_TIMER3] = SG_DIV("div_timer3", "div_50m", 8, 16, 1),
	[DIV_CLK_FPLL_DIV_TIMER4] = SG_DIV("div_timer4", "div_50m", 9, 16, 1),
	[DIV_CLK_FPLL_DIV_TIMER5] = SG_DIV("div_timer5", "div_50m", 10, 16, 1),
	[DIV_CLK_FPLL_DIV_TIMER6] = SG_DIV("div_timer6", "div_50m", 11, 16, 1),
	[DIV_CLK_FPLL_DIV_TIMER7] = SG_DIV("div_timer7", "div_50m", 12, 16, 1),
	[DIV_CLK_FPLL_DIV_TIMER8] = SG_DIV("div_timer8", "div_50m", 13, 16, 1),
	[DIV_CLK_FPLL_100K_EMMC] =
	    SG_DIV("div_emmc_timer", "div_axi0", 20, 16, 1000),
	[DIV_CLK_FPLL_100K_SD] =
	    SG_DIV("div_sd_timer", "div_axi0", 22, 16, 1000),
	[DIV_CLK_FPLL_GPIO_DB] =
	    SG_DIV("div_gpio_db", "div_axi0", 15, 16, 1000),
	[DIV_CLK_DPLL0_DDR01_0] = SG_RO("ddr01_div0", "ddr01_src0", 27, 5, 1),
	[DIV_CLK_DPLL1_DDR23_0] = SG_RO("ddr23_div0", "ddr23_src0", 29, 5, 1),
	[GATE_CLK_RP_CPU_NORMAL_DIV0] = SG_SRC("cpu_src0", "mpll", 0),
	[GATE_CLK_AXI_DDR_DIV0] = SG_SRC("axi_src0", "mpll", 25),
	[GATE_CLK_RP_CPU_NORMAL_DIV1] = SG_SRC("cpu_src1", "fpll", 1),
	[GATE_CLK_A53_50M] = SG_GATE("a53_50m", "div_50m", 1),
	[GATE_CLK_TOP_RP_CMN_DIV2] = SG_KEEP("bus_div2", "div_bus", 2),
	[GATE_CLK_HSDMA] = SG_GATE("hsdma", "bus_div2", 42),
	[GATE_CLK_EMMC_100M] = SG_GATE("emmc", "div_emmc", 35),
	[GATE_CLK_SD_100M] = SG_GATE("sd", "div_sd", 38),
	[GATE_CLK_TX_ETH0] = SG_GATE("eth_tx", "div_eth_tx", 30),
	[GATE_CLK_PTP_REF_I_ETH0] = SG_GATE("eth_ptp", "div_eth_ptp", 32),
	[GATE_CLK_REF_ETH0] = SG_GATE("eth_ref", "div_eth_ref", 33),
	[GATE_CLK_UART_500M] = SG_GATE("uart_500m", "div_uart", 4),
	[GATE_CLK_EFUSE] = SG_GATE("efuse", "div_efuse", 20),
	[GATE_CLK_AHB_LPC] = SG_GATE("ahb_lpc", "div_lpc", 7),
	[GATE_CLK_AHB_ROM] = SG_GATE("ahb_rom", "div_axi0", 8),
	[GATE_CLK_AHB_SF] = SG_KEEP("ahb_sf", "div_axi0", 9),
	[GATE_CLK_APB_UART] = SG_GATE("apb_uart", "div_hs", 5),
	[GATE_CLK_APB_TIMER] = SG_KEEP("apb_timer", "div_axi0", 11),
	[GATE_CLK_APB_EFUSE] = SG_GATE("apb_efuse", "div_axi0", 21),
	[GATE_CLK_APB_GPIO] = SG_GATE("apb_gpio", "div_axi0", 22),
	[GATE_CLK_APB_GPIO_INTR] = SG_KEEP("apb_gpio_intr", "div_axi0", 23),
	[GATE_CLK_APB_SPI] = SG_GATE("apb_spi", "div_hs", 25),
	[GATE_CLK_APB_I2C] = SG_GATE("apb_i2c", "div_axi0", 26),
	[GATE_CLK_APB_WDT] = SG_GATE("apb_wdt", "div_axi0", 27),
	[GATE_CLK_APB_PWM] = SG_GATE("apb_pwm", "div_axi0", 28),
	[GATE_CLK_APB_RTC] = SG_GATE("apb_rtc", "div_axi0", 29),
	[GATE_CLK_AXI_PCIE0] = SG_GATE("axi_pcie0", "rp_cpu", 40),
	[GATE_CLK_AXI_PCIE1] = SG_GATE("axi_pcie1", "rp_cpu", 41),
	[GATE_CLK_SYSDMA_AXI] = SG_GATE("sysdma", "div_hs", 3),
	[GATE_CLK_AXI_DBG_I2C] = SG_GATE("dbg_i2c", "div_hs", 6),
	[GATE_CLK_AXI_SRAM] = SG_GATE("sram", "div_axi0", 10),
	[GATE_CLK_AXI_ETH0] = SG_GATE("axi_eth", "div_hs", 31),
	[GATE_CLK_AXI_EMMC] = SG_GATE("axi_emmc", "div_hs", 34),
	[GATE_CLK_AXI_SD] = SG_GATE("axi_sd", "div_hs", 37),
	[GATE_CLK_TOP_AXI0] = SG_KEEP("axi0", "div_axi0", 43),
	[GATE_CLK_TOP_AXI_HSPERI] = SG_KEEP("hsperi", "div_hs", 44),
	[GATE_CLK_TIMER1] = SG_GATE("timer1", "div_timer1", 12),
	[GATE_CLK_TIMER2] = SG_GATE("timer2", "div_timer2", 13),
	[GATE_CLK_TIMER3] = SG_KEEP("timer3", "div_timer3", 14),
	[GATE_CLK_TIMER4] = SG_GATE("timer4", "div_timer4", 15),
	[GATE_CLK_TIMER5] = SG_GATE("timer5", "div_timer5", 16),
	[GATE_CLK_TIMER6] = SG_GATE("timer6", "div_timer6", 17),
	[GATE_CLK_TIMER7] = SG_GATE("timer7", "div_timer7", 18),
	[GATE_CLK_TIMER8] = SG_GATE("timer8", "div_timer8", 19),
	[GATE_CLK_100K_EMMC] = SG_GATE("emmc_timer", "div_emmc_timer", 36),
	[GATE_CLK_100K_SD] = SG_GATE("sd_timer", "div_sd_timer", 39),
	[GATE_CLK_GPIO_DB] = SG_GATE("gpio_db", "div_gpio_db", 24),
	[GATE_CLK_AXI_DDR_DIV1] = SG_SRC("axi_src1", "fpll", 26),
	[GATE_CLK_DDR01_DIV1] = SG_SRC("ddr01_src1", "fpll", 28),
	[GATE_CLK_DDR23_DIV1] = SG_SRC("ddr23_src1", "fpll", 30),
	[GATE_CLK_DDR01_DIV0] = SG_SRC("ddr01_src0", "dpll0", 27),
	[GATE_CLK_DDR23_DIV0] = SG_SRC("ddr23_src0", "dpll1", 29),
	[GATE_CLK_DDR01] = SG_KEEP("ddr01", "ddr01_mux", 46),
	[GATE_CLK_DDR23] = SG_KEEP("ddr23", "ddr23_mux", 47),
	[GATE_CLK_RP_CPU_NORMAL] = SG_KEEP("rp_cpu", "cpu_mux", 0),
	[GATE_CLK_AXI_DDR] = SG_KEEP("axi_ddr", "axi_mux", 45),
	[MUX_CLK_DDR01] = SG_MUX("ddr01_mux", "ddr01_div1", "ddr01_div0", 2),
	[MUX_CLK_DDR23] = SG_MUX("ddr23_mux", "ddr23_div1", "ddr23_div0", 3),
	[MUX_CLK_RP_CPU_NORMAL] = SG_MUX("cpu_mux", "cpu_div1", "cpu_div0", 0),
	[MUX_CLK_AXI_DDR] = SG_MUX("axi_mux", "axi_div1", "axi_div0", 1),
};

struct sgclk_node {
	struct sgclk_softc	*sc;
	struct sgclk_def	def;
	u_int			id;
};

static int sg44clk_set_mux(struct sgclk_node *, int);
static int sg44pll_set_freq(struct sgclk_node *, uint64_t, uint64_t *, int);

static int
sgclk_init(struct clknode *clk, device_t dev)
{
	struct sgclk_node *cn = clknode_get_softc(clk);
	int idx = 0;

	if (cn->def.type == MUX || cn->def.type == MUX44)
		idx = (bus_read_4(cn->sc->regs, CLKSEL) >> cn->def.bit) & 1;
	clknode_init_parent_idx(clk, idx);
	return (0);
}

static uint64_t
sgclk_div_rate(const struct sgclk_def *d, uint32_t v, uint64_t fin)
{
	uint32_t div;

	div = (v & DIV_SELECT) != 0 ?
	    (v >> DIV_SHIFT) & ((1U << d->bit) - 1) : d->reset_div;
	return (div != 0 ? howmany(fin, div) : fin);
}

static int
sgclk_recalc(struct clknode *clk, uint64_t *freq)
{
	struct sgclk_node *cn = clknode_get_softc(clk);
	const struct sgclk_def *d = &cn->def;
	uint32_t v, div;

	switch (d->type) {
	case PLL44:
		v = SYSCON_READ_4(cn->sc->syscon, d->reg);
		div = ((v >> 12) & 63) * (((v >> 18) & 7) + 1) *
		    (((v >> 21) & 7) + 1);
		if (div == 0)
			return (EINVAL);
		*freq = *freq * (v & 0xfff) / div;
		break;
	case PLL:
		v = bus_read_4(cn->sc->regs, d->reg);
		div = (v & 63) * ((v >> 8) & 7) * ((v >> 12) & 7);
		if (div == 0)
			return (EINVAL);
		*freq = *freq * ((v >> 16) & 0xfff) / div;
		break;
	case DIV:
	case BRANCH44:
		v = bus_read_4(cn->sc->regs, d->reg);
		*freq = sgclk_div_rate(d, v, *freq);
		break;
	default:
		break;
	}
	return (0);
}

/*
 * FREF is 25 MHz. The divided reference must exceed 10 MHz and the
 * VCO must stay between 800 and 3200 MHz. Prefer the smallest REFDIV
 * for equal output frequencies.
 */
static int
sgpll_choose(uint64_t fin, uint64_t *freq, int flags, uint32_t *setting)
{
	uint64_t best, delta, error, rate, vco;
	u_int ref, fb, a, b;

	if (fin != 25000000 || *freq < 16000000 || *freq > 3200000000ULL)
		return (ERANGE);
	best = 0;
	delta = UINT64_MAX;
	for (ref = 1; fin / ref > 10000000; ref++) {
		for (fb = 16; fb <= 320; fb++) {
			vco = fin * fb / ref;
			if (vco < 800000000 || vco > 3200000000ULL)
				continue;
			for (a = 1; a <= 7; a++) {
				for (b = 1; b <= a; b++) {
					rate = vco / (a * b);
					if (rate < *freq &&
					    !(flags & CLK_SET_ROUND_DOWN))
						continue;
					if (rate > *freq &&
					    !(flags & CLK_SET_ROUND_UP))
						continue;
					error = rate > *freq ? rate - *freq :
					    *freq - rate;
					if (error >= delta)
						continue;
					*setting = (fb << 16) | (b << 12) |
					    (a << 8) | ref;
					if (error == 0)
						return (0);
					delta = error;
					best = rate;
				}
			}
		}
	}
	if (best == 0)
		return (ERANGE);
	*freq = best;
	return (0);
}

static bool
sgpll_ready(struct sgclk_softc *sc, u_int pll)
{
	uint32_t mask;

	mask = PLL_LOCK(pll) | PLL_UPDATE(pll);
	return ((bus_read_4(sc->regs, PLL_STATUS) & mask) == PLL_LOCK(pll));
}

static int
sgclk_set_mux(struct clknode *clk, int idx)
{
	struct sgclk_node *cn = clknode_get_softc(clk);
	struct sgclk_softc *sc = cn->sc;
	uint32_t gate, mask, v;
	u_int pll;

	if (cn->def.type == MUX44)
		return (sg44clk_set_mux(cn, idx));
	/* CPU and AXI select FPLL at zero and MPLL at one. */
	if (cn->def.type != MUX || cn->def.bit > 1 || (idx != 0 && idx != 1))
		return (ENXIO);
	pll = idx == 0 ? FPLL : MPLL;
	gate = cn->def.bit == 0 ? CLKDIV(1 - idx) : CLKDIV(26 - idx);
	if (sc->pll == NULL || !sgpll_ready(sc->pll, pll) ||
	    (bus_read_4(sc->pll->regs, PLL_ENABLE) & (1U << pll)) == 0 ||
	    (bus_read_4(sc->regs, gate) & DIV_GATE) == 0)
		return (EBUSY);
	mask = 1U << cn->def.bit;
	mtx_lock(&sc->lock);
	v = bus_read_4(sc->regs, CLKSEL) & ~mask;
	bus_write_4(sc->regs, CLKSEL, idx == 0 ? v : v | mask);
	fence();
	v = bus_read_4(sc->regs, CLKSEL);
	mtx_unlock(&sc->lock);
	return (((v & mask) != 0) == idx ? 0 : EIO);
}

static int
sgpll_program(struct sgclk_softc *sc, uint32_t value)
{
	sbintime_t deadline;

	bus_write_4(sc->regs, MPLL_CONTROL, value);
	fence();
	deadline = sbinuptime() + 100 * SBT_1MS;
	do {
		if (sgpll_ready(sc, MPLL) &&
		    bus_read_4(sc->regs, MPLL_CONTROL) == value)
			return (0);
		DELAY(1);
	} while (sbinuptime() < deadline);
	return (ETIMEDOUT);
}

/* The clock framework holds its exclusive topology lock across this change. */
static int
sgpll_set_freq(struct sgclk_softc *sc, uint64_t fin, uint64_t *freq, int flags)
{
	struct sgclk_softc *gen = sc->generator;
	uint32_t value, orig, enable;
	int error, i, rv, restore[2];

	error = sgpll_choose(fin, freq, flags, &value);
	if (error != 0 || (flags & CLK_SET_DRYRUN) != 0)
		return (error);
	if (gen == NULL || !sgpll_ready(sc, MPLL))
		return (EBUSY);
	orig = bus_read_4(sc->regs, MPLL_CONTROL);
	value |= orig & ~PLL_DIV_MASK;
	if (orig == value)
		return (0);
	enable = bus_read_4(sc->regs, PLL_ENABLE);
	if ((enable & (1U << MPLL)) == 0)
		return (EBUSY);

	for (i = 0; i < nitems(gen->mux); i++) {
		restore[i] = clknode_get_parent_idx(gen->mux[i]);
		error = clknode_set_parent_by_idx(gen->mux[i], 0);
		if (error != 0) {
			i++;
			goto out;
		}
	}
	if ((bus_read_4(gen->regs, CLKSEL) & 3) != 0) {
		error = EIO;
		goto out;
	}
	bus_write_4(sc->regs, PLL_ENABLE, enable & ~(1U << MPLL));
	fence();
	error = sgpll_program(sc, value);
	/* Leave both consumers on FPLL if even the old setting fails. */
	if (error != 0 && sgpll_program(sc, orig) != 0)
		return (EIO);
	bus_write_4(sc->regs, PLL_ENABLE, enable);
	fence();
out:
	while (i-- > 0) {
		rv = clknode_set_parent_by_idx(gen->mux[i], restore[i]);
		if (error == 0)
			error = rv;
	}
	return (error);
}

static int
sgclk_set_freq(struct clknode *clk, uint64_t fin, uint64_t *fout, int flags,
    int *done)
{
	struct sgclk_node *cn = clknode_get_softc(clk);
	const struct sgclk_def *d = &cn->def;
	struct sgclk_softc *sc = cn->sc;
	struct clknode *mux, *restore;
	uint64_t div, rate;
	uint32_t v, mask;
	int error;

	if (d->type == GATE || d->type == MUX || d->type == MUX44) {
		*done = 0;
		return (0);
	}
	*done = 1;
	if (d->type == PLL && d->reg == MPLL_CONTROL)
		return (sgpll_set_freq(sc, fin, fout, flags));
	if (d->type == PLL44 && cn->id >= CLK_MPLL0)
		return (sg44pll_set_freq(cn, fin, fout, flags));
	if ((d->type != DIV && d->type != BRANCH44) || d->readonly ||
	    *fout == 0)
		return (ENXIO);
	mask = (1U << d->bit) - 1;
	/* The largest divisor gives the lowest available rate. */
	div = *fout >= fin ? 1 : MIN(howmany(fin, *fout), mask);
	rate = howmany(fin, div);
	if (div > 1 && rate < *fout && (flags & CLK_SET_ROUND_UP) &&
	    (!(flags & CLK_SET_ROUND_DOWN) ||
	    howmany(fin, div - 1) - *fout < *fout - rate)) {
		div--;
		rate = howmany(fin, div);
	}
	if ((rate > *fout && !(flags & CLK_SET_ROUND_UP)) ||
	    (rate < *fout && !(flags & CLK_SET_ROUND_DOWN)))
		return (ERANGE);
	*fout = rate;
	if ((flags & CLK_SET_DRYRUN) != 0)
		return (0);
	v = bus_read_4(sc->regs, d->reg);
	if ((v & DIV_RUN) != 0 && sgclk_div_rate(d, v, fin) == rate)
		return (0);
	restore = NULL;
	if (d->mux_id != 0) {
		mux = clknode_find_by_id(sc->dom, d->mux_id);
		if (mux == NULL)
			return (ENXIO);
		if (clknode_get_parent(mux) == clk) {
			/* Only the fixed input can serve as a safe fallback. */
			if (clknode_get_parent_idx(mux) == 0)
				return (EBUSY);
			error = clknode_set_parent_by_idx(mux, 0);
			if (error != 0)
				return (error);
			restore = mux;
		}
	}
	mtx_lock(&sc->lock);
	v = bus_read_4(sc->regs, d->reg) & ~DIV_RUN;
	bus_write_4(sc->regs, d->reg, v);
	fence();
	v = (v & ~(mask << DIV_SHIFT)) | DIV_SELECT | (div << DIV_SHIFT);
	bus_write_4(sc->regs, d->reg, v);
	fence();
	bus_write_4(sc->regs, d->reg, v | DIV_RUN);
	fence();
	v = bus_read_4(sc->regs, d->reg);
	mtx_unlock(&sc->lock);
	if ((v & (DIV_RUN | DIV_SELECT)) != (DIV_RUN | DIV_SELECT) ||
	    ((v >> DIV_SHIFT) & mask) != div)
		return (EIO);
	if (restore != NULL)
		return (clknode_set_parent_by_idx(restore, 1));
	return (0);
}

static int
sgclk_set_gate(struct clknode *clk, bool enable)
{
	struct sgclk_node *cn = clknode_get_softc(clk);
	const struct sgclk_def *d = &cn->def;
	struct sgclk_softc *sc = cn->sc;
	uint32_t v, mask;

	if ((d->type != GATE && d->type != BRANCH44) ||
	    (!enable && (d->readonly || d->type == BRANCH44)))
		return (0);
	mask = d->type == BRANCH44 ? DIV_GATE : 1U << d->bit;
	mtx_lock(&sc->lock);
	v = bus_read_4(sc->regs, d->reg);
	bus_write_4(sc->regs, d->reg, enable ? v | mask : v & ~mask);
	fence();
	mtx_unlock(&sc->lock);
	return (0);
}

static int
sgclk_get_gate(struct clknode *clk, bool *enabled)
{
	struct sgclk_node *cn = clknode_get_softc(clk);
	const struct sgclk_def *d = &cn->def;
	uint32_t mask;

	if (d->type != GATE && d->type != BRANCH44)
		return (ENOENT);
	mask = d->type == BRANCH44 ? DIV_GATE : 1U << d->bit;
	*enabled = (bus_read_4(cn->sc->regs, d->reg) & mask) != 0;
	return (0);
}

static clknode_method_t sgclk_node_methods[] = {
	CLKNODEMETHOD(clknode_init,		sgclk_init),
	CLKNODEMETHOD(clknode_recalc_freq,	sgclk_recalc),
	CLKNODEMETHOD(clknode_set_mux,		sgclk_set_mux),
	CLKNODEMETHOD(clknode_set_freq,		sgclk_set_freq),
	CLKNODEMETHOD(clknode_set_gate,		sgclk_set_gate),
	CLKNODEMETHOD(clknode_get_gate,		sgclk_get_gate),
	CLKNODEMETHOD_END
};

DEFINE_CLASS_1(sgclk_node, sgclk_node_class, sgclk_node_methods,
    sizeof(struct sgclk_node), clknode_class);

static void
sgclk_register(struct sgclk_softc *sc, u_int id, const struct sgclk_def *d)
{
	struct clknode_init_def def = {};
	struct clknode *clk;
	struct sgclk_node *cn;
	const char *parents[] = { d->parent, d->alt };

	def.name = d->name;
	def.id = id;
	def.parent_cnt = d->alt == NULL ? 1 : 2;
	def.parent_names = parents;
	if ((d->type == GATE && d->readonly) || d->type == BRANCH44)
		def.flags = CLK_NODE_CANNOT_STOP;
	clk = clknode_create(sc->dom, &sgclk_node_class, &def);
	if (clk == NULL)
		panic("Cannot create SOPHGO clock %s", d->name);
	cn = clknode_get_softc(clk);
	cn->sc = sc;
	cn->def = *d;
	cn->id = id;
	if (d->type == MUX44 && !d->readonly)
		sc->mux44[d->bit] = clk;
	if (d->type == MUX && d->bit < nitems(sc->mux))
		sc->mux[d->bit] = clk;
	cn->def.name = clknode_get_name(clk);
	cn->def.parent = clknode_get_parent_names(clk)[0];
	if (d->alt != NULL)
		cn->def.alt = clknode_get_parent_names(clk)[1];
	if (clknode_register(sc->dom, clk) == NULL)
		panic("Cannot register SOPHGO clock %s", d->name);
}

/*
 * The external DS1307 uses the APB I2C gate, not the on-chip RTC gate.
 * Firmware may keep the entire adapter for runtime services, in which
 * case it has no newbus consumer to hold the shared gate open.
 */
static bool
sgclk_needs_i2c(phandle_t provider)
{
	phandle_t bus, child, xref;
	pcell_t clocks[2];
	char status[sizeof("reserved")];

	xref = OF_xref_from_node(provider);
	for (bus = OF_child(OF_parent(provider)); bus > 0; bus = OF_peer(bus)) {
		if (!ofw_bus_node_is_compatible(bus, "snps,designware-i2c") ||
		    OF_getencprop(bus, "clocks", clocks, sizeof(clocks)) !=
		    sizeof(clocks) || clocks[0] != xref ||
		    clocks[1] != GATE_CLK_APB_I2C)
			continue;
		if (OF_getprop(bus, "status", status, sizeof(status)) ==
		    sizeof(status) && memcmp(status, "reserved", sizeof(status)) == 0)
			return (true);
		if (!ofw_bus_node_status_okay(bus))
			continue;
		for (child = OF_child(bus); child > 0; child = OF_peer(child)) {
			if (ofw_bus_node_status_okay(child) &&
			    ofw_bus_node_is_compatible(child, "dallas,ds1307"))
				return (true);
		}
	}
	return (false);
}

static void
sgclk_protected_gates(phandle_t node, bool *keep)
{
	pcell_t *ids;
	int count, i;

	/* Older firmware describes the RTC without protected-clocks. */
	keep[GATE_CLK_APB_I2C] = sgclk_needs_i2c(node);
	count = OF_getencprop_alloc_multi(node, "protected-clocks",
	    sizeof(*ids), (void **)&ids);
	if (count <= 0)
		return;
	for (i = 0; i < count; i++) {
		if (ids[i] < nitems(gen) && gen[ids[i]].type == GATE)
			keep[ids[i]] = true;
	}
	OF_prop_free(ids);
}

static int
sgclk_attach(device_t dev)
{
	static const char *const pll[] = { "mpll", "fpll", "dpll0", "dpll1" };
	static const uint16_t regs[] = { MPLL_CONTROL, 0x34, 0x38, 0x3c };
	struct sgclk_softc *sc = device_get_softc(dev);
	struct sgclk_def def;
	struct clknode *clk;
	clk_t inputs[4];
	const char *prefix;
	char name[24], parent[sizeof(name)], alt[sizeof(name)];
	device_t provider;
	phandle_t node = ofw_bus_get_node(dev);
	pcell_t clocks[8];
	bool ispll, isgen, keep[nitems(gen)] = {};
	int n, i, error, rid = 0;

	ispll = ofw_bus_is_compatible(dev, "sophgo,sg2042-pll");
	isgen = ofw_bus_is_compatible(dev, "sophgo,sg2042-clkgen");
	if (isgen && OF_getencprop(node, "clocks", clocks,
	    sizeof(clocks)) == sizeof(clocks)) {
		provider = OF_device_from_xref(clocks[0]);
		if (provider != NULL && device_get_driver(provider) ==
		    &sgpll_driver)
			sc->pll = device_get_softc(provider);
	}
	n = ispll ? 3 : isgen ? 4 : 1;
	for (i = 0; i < n; i++) {
		error = clk_get_by_ofw_index(dev, 0, i, &inputs[i]);
		if (error != 0)
			goto out;
	}
	sc->regs = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (sc->regs == NULL) {
		error = ENXIO;
		goto out;
	}
	if (rman_get_size(sc->regs) < (ispll ? 0x40 : isgen ? 0xbc : 0x98)) {
		bus_release_resource(dev, SYS_RES_MEMORY, rid, sc->regs);
		error = EINVAL;
		goto out;
	}
	mtx_init(&sc->lock, "SG2042 clocks", NULL, MTX_DEF);
	sc->dom = clkdom_create(dev);
	prefix = (rman_get_start(sc->regs) & SG2042_SOCKET1) ? "s1-" : "";
	if (ispll) {
		for (i = 0; i < nitems(pll); i++) {
			snprintf(name, sizeof(name), "%s%s", prefix, pll[i]);
			def = (struct sgclk_def){ .name = name, .type = PLL,
			    .reg = regs[i],
			    .parent = clk_get_name(inputs[i == 0 ? 0 : i - 1]) };
			sgclk_register(sc, i, &def);
		}
	} else if (isgen) {
		sgclk_protected_gates(node, keep);
		for (i = 0; i < nitems(gen); i++) {
			def = gen[i];
			/* The generator and its PLLs are local to one socket. */
			snprintf(name, sizeof(name), "%s%s", prefix, def.name);
			def.name = name;
			snprintf(parent, sizeof(parent), "%s%s", prefix,
			    def.parent);
			def.parent = parent;
			if (def.alt != NULL) {
				snprintf(alt, sizeof(alt), "%s%s", prefix,
				    def.alt);
				def.alt = alt;
			}
			if (keep[i])
				def.readonly = true;
			sgclk_register(sc, i, &def);
		}
	} else {
		for (i = 0; i < 48; i++) {
			snprintf(name, sizeof(name), "%srp_gate%d", prefix, i);
			def = (struct sgclk_def){ .name = name, .type = GATE,
			    .parent = clk_get_name(inputs[0]),
			    .reg = i < 32 ? 0 : 0x1c + (i - 32) * 8,
			    .bit = i < 32 ? i : 0, .readonly = i >= 32 };
			sgclk_register(sc, i, &def);
		}
	}
	if (clkdom_finit(sc->dom) != 0)
		panic("Cannot finalize SG2042 clocks");
	if (isgen && sc->pll != NULL)
		sc->pll->generator = sc;
	if (isgen) {
		/* CANNOT_STOP does not start a gate left off by firmware. */
		clkdom_xlock(sc->dom);
		for (i = 0; i < nitems(gen); i++) {
			if (!keep[i])
				continue;
			clk = clknode_find_by_id(sc->dom, i);
			error = clknode_enable(clk);
			if (error != 0)
				device_printf(dev, "cannot retain %s: %d\n",
				    clknode_get_name(clk), error);
		}
		clkdom_unlock(sc->dom);
	}
	i = n;
	error = 0;
out:
	while (i > 0)
		clk_release(inputs[--i]);
	return (error);
}

#define	SGCLK_DRIVER(n, compat, desc, pass)				\
static int								\
n##_probe(device_t dev)							\
{									\
	if (!ofw_bus_status_okay(dev) || !ofw_bus_is_compatible(dev, compat)) \
		return (ENXIO);						\
	device_set_desc(dev, desc);					\
	return (BUS_PROBE_DEFAULT);					\
}									\
static device_method_t n##_methods[] = {					\
	DEVMETHOD(device_probe, n##_probe),				\
	DEVMETHOD(device_attach, sgclk_attach),				\
	DEVMETHOD_END							\
};									\
static driver_t n##_driver = { #n, n##_methods, sizeof(struct sgclk_softc) }; \
EARLY_DRIVER_MODULE(n, simplebus, n##_driver, 0, 0, pass)

SGCLK_DRIVER(sgpll, "sophgo,sg2042-pll", "SOPHGO SG2042 PLLs",
    BUS_PASS_BUS + BUS_PASS_ORDER_LATE);
SGCLK_DRIVER(sgclk, "sophgo,sg2042-clkgen", "SOPHGO SG2042 clock generator",
    BUS_PASS_BUS + BUS_PASS_ORDER_LAST);
SGCLK_DRIVER(sgrpgate, "sophgo,sg2042-rpgate", "SOPHGO SG2042 CPU gates",
    BUS_PASS_RESOURCE + BUS_PASS_ORDER_EARLY);

/*
 * The SG2044 top-level system controller also supplies the clock
 * generator's PLL inputs. Only the six main PLLs are programmable.
 */
struct sg44pll_softc {
	struct syscon_generic_softc syscon;
	struct sgclk_softc clocks;
};

static int
sg44pll_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "sophgo,sg2044-top-syscon"))
		return (ENXIO);
	device_set_desc(dev, "SOPHGO SG2044 system controller and PLLs");
	return (BUS_PROBE_DEFAULT);
}

static const char *const sg44_inputs[] = {
	"fpll0", "fpll1", "fpll2",
	"dpll0", "dpll1", "dpll2", "dpll3",
	"dpll4", "dpll5", "dpll6", "dpll7",
	"mpll0", "mpll1", "mpll2", "mpll3", "mpll4", "mpll5",
};

static int
sg44pll_attach(device_t dev)
{
	static const uint16_t offsets[] = {
		0x58, 0x60, 0x20, 0x68, 0x70, 0x78, 0x80, 0x88, 0x90,
		0x98, 0xa0, 0x28, 0x30, 0x38, 0x40, 0x48, 0x50,
	};
	struct sg44pll_softc *sc = device_get_softc(dev);
	struct sgclk_def def;
	clk_t osc;
	u_int i;
	int error;

	CTASSERT(nitems(sg44_inputs) == nitems(offsets));
	if (bus_get_resource_count(dev, SYS_RES_MEMORY, 0) < 0x140)
		return (EINVAL);
	error = clk_get_by_ofw_index(dev, 0, 0, &osc);
	if (error != 0)
		return (error);
	error = syscon_generic_attach(dev);
	if (error != 0) {
		clk_release(osc);
		return (error);
	}
	sc->clocks.syscon = sc->syscon.syscon;
	sc->clocks.dom = clkdom_create(dev);
	for (i = 0; i < nitems(sg44_inputs); i++) {
		def = (struct sgclk_def){ .name = sg44_inputs[i], .type = PLL44,
		    .reg = 0x98 + offsets[i] + 4, .parent = clk_get_name(osc) };
		sgclk_register(&sc->clocks, i, &def);
	}
	clk_release(osc);
	return (clkdom_finit(sc->clocks.dom));
}

static int
sg44pll_detach(device_t dev)
{

	return (EBUSY);
}

static device_method_t sg44pll_methods[] = {
	DEVMETHOD(device_probe,		sg44pll_probe),
	DEVMETHOD(device_attach,	sg44pll_attach),
	DEVMETHOD(device_detach,	sg44pll_detach),
	DEVMETHOD_END
};

DEFINE_CLASS_1(sg44pll, sg44pll_driver, sg44pll_methods,
    sizeof(struct sg44pll_softc), syscon_generic_driver);
EARLY_DRIVER_MODULE(sg44pll, simplebus, sg44pll_driver, 0, 0,
    BUS_PASS_BUS + BUS_PASS_ORDER_LATE);

/* Clock IDs are the one-cell indices used by the SG2044 clock binding. */
#define	SG44_DIV(n, p, r, w, d)	{ n, p, NULL, DIV, r, d, w, false }
#define	SG44_RO(n, p, r, w, d)	{ n, p, NULL, DIV, r, d, w, true }

/*
 * Each system clock has two independently gated dividers.  Input zero
 * comes from FPLL0.  The other input is a dedicated MPLL or FPLL1.
 */
#define	SG44_PAIR(id, name, reg, div, src, bit)				\
	[CLK_DIV_ ## id ## _FIXED] = { "div_" name "_fixed", "fpll0",	\
	    NULL, BRANCH44, (reg) + 4, div, 8, false, CLK_MUX_ ## id },	\
	[CLK_DIV_ ## id ## _MAIN] = { "div_" name "_main", src,	\
	    NULL, BRANCH44, reg, 1, 8, false, CLK_MUX_ ## id },		\
	[CLK_MUX_ ## id] = { "mux_" name, "div_" name "_fixed",	\
	    "div_" name "_main", MUX44, CLKSEL, 0, bit }

#define	SG44_DDR(i)							\
	[CLK_DIV_DDR0_FIXED + 2 * (i)] = SG44_RO("div_ddr" #i "_fixed",	\
	    "fpll0", 0x124 + 8 * (i), 8, 2),				\
	[CLK_DIV_DDR0_MAIN + 2 * (i)] = SG44_RO("div_ddr" #i "_main",	\
	    "dpll" #i, 0x120 + 8 * (i), 8, 1),				\
	[CLK_MUX_DDR0 + (i)] = { "mux_ddr" #i, "div_ddr" #i "_fixed",	\
	    "div_ddr" #i "_main", MUX44, CLKSEL, 0, 7 + (i), true },	\
	[CLK_GATE_DDR0 + (i)] = SG_KEEP("ddr" #i, "mux_ddr" #i, 71 + (i))

#define	SG44_TIMER(i)							\
	[CLK_DIV_TIMER0 + (i)] = SG44_DIV("div_timer" #i, "div_50m",	\
	    0xd0 + 4 * (i), 16, 1),					\
	[CLK_GATE_TIMER0 + (i)] = SG_GATE("timer" #i, "div_timer" #i,	\
	    40 + (i))

#define	SG44_INTC(i)							\
	[CLK_GATE_INTC0 + (i)] = SG_KEEP("intc" #i, "top_axi0",		\
	    32 * (CLKSEL / 4) + 20 + (i)),				\
	[CLK_GATE_MAILBOX0 + (i)] = SG_KEEP("mailbox" #i, "top_axi0",	\
	    32 * (CLKSEL / 4) + 16 + (i))

static const struct sgclk_def gen44[] = {
	SG44_PAIR(AP_SYS, "ap_sys", 0x040, 1, "mpll0", 0),
	SG44_PAIR(RP_SYS, "rp_sys", 0x04c, 1, "mpll1", 1),
	SG44_PAIR(TPU_SYS, "tpu_sys", 0x054, 2, "mpll2", 2),
	SG44_PAIR(NOC_SYS, "noc_sys", 0x06c, 1, "mpll3", 3),
	SG44_PAIR(VC_SRC0, "vc_src0", 0x074, 2, "mpll4", 4),
	SG44_PAIR(VC_SRC1, "vc_src1", 0x07c, 3, "mpll5", 5),
	SG44_PAIR(CXP_MAC, "cxp_mac", 0x084, 2, "fpll1", 6),
	SG44_DDR(0), SG44_DDR(1), SG44_DDR(2), SG44_DDR(3),
	SG44_DDR(4), SG44_DDR(5), SG44_DDR(6), SG44_DDR(7),
	SG44_TIMER(0), SG44_TIMER(1), SG44_TIMER(2), SG44_TIMER(3),
	SG44_TIMER(4), SG44_TIMER(5), SG44_TIMER(6), SG44_TIMER(7),
	SG44_INTC(0), SG44_INTC(1), SG44_INTC(2), SG44_INTC(3),
	[CLK_DIV_TOP_50M] = SG44_DIV("div_50m", "fpll0", 0x048, 8, 40),
	[CLK_DIV_TOP_AXI0] = SG44_RO("div_axi", "fpll0", 0x118, 8, 20),
	[CLK_DIV_TOP_AXI_HSPERI] = SG44_DIV("div_hsperi", "fpll0", 0x11c, 8, 8),
	[CLK_DIV_CXP_TEST_PHY] =
	    SG44_DIV("div_cxp_test_phy", "fpll0", 0x064, 8, 1),
	[CLK_DIV_CXP_TEST_ETH_PHY] =
	    SG44_DIV("div_cxp_test_eth_phy", "fpll2", 0x068, 8, 1),
	[CLK_DIV_C2C0_TEST_PHY] =
	    SG44_DIV("div_c2c0_test_phy", "fpll0", 0x05c, 8, 1),
	[CLK_DIV_C2C1_TEST_PHY] =
	    SG44_DIV("div_c2c1_test_phy", "fpll0", 0x060, 8, 1),
	[CLK_DIV_PCIE_1G] = SG44_DIV("div_pcie", "fpll1", 0x160, 8, 1),
	[CLK_DIV_UART_500M] = SG44_DIV("div_uart", "fpll0", 0x0cc, 8, 4),
	[CLK_DIV_GPIO_DB] = SG44_DIV("div_gpio_db", "div_axi", 0x0f8, 16, 1000),
	[CLK_DIV_SD] = SG44_DIV("div_sd", "fpll0", 0x110, 16, 5),
	[CLK_DIV_SD_100K] =
	    SG44_DIV("div_sd_timer", "div_axi", 0x114, 16, 1000),
	[CLK_DIV_EMMC] = SG44_DIV("div_emmc", "fpll0", 0x108, 16, 5),
	[CLK_DIV_EMMC_100K] =
	    SG44_DIV("div_emmc_timer", "div_axi", 0x10c, 16, 1000),
	[CLK_DIV_EFUSE] = SG44_DIV("div_efuse", "fpll0", 0x0f4, 8, 80),
	[CLK_DIV_TX_ETH0] = SG44_DIV("div_eth_tx", "fpll0", 0x0fc, 8, 16),
	[CLK_DIV_PTP_REF_I_ETH0] =
	    SG44_DIV("div_eth_ptp", "fpll0", 0x100, 8, 40),
	[CLK_DIV_REF_ETH0] = SG44_DIV("div_eth_ref", "fpll0", 0x104, 8, 80),
	[CLK_DIV_PKA] = SG44_DIV("div_pka", "fpll0", 0x0f0, 8, 2),
	[CLK_GATE_AP_SYS] = SG_KEEP("ap_sys", "mux_ap_sys", 0),
	[CLK_GATE_RP_SYS] = SG_KEEP("rp_sys", "mux_rp_sys", 2),
	[CLK_GATE_TPU_SYS] = SG_KEEP("tpu_sys", "mux_tpu_sys", 3),
	[CLK_GATE_NOC_SYS] = SG_KEEP("noc_sys", "mux_noc_sys", 8),
	[CLK_GATE_VC_SRC0] = SG_KEEP("vc_src0", "mux_vc_src0", 9),
	[CLK_GATE_VC_SRC1] = SG_KEEP("vc_src1", "mux_vc_src1", 10),
	[CLK_GATE_TOP_50M] = SG_KEEP("top_50m", "div_50m", 1),
	[CLK_GATE_SC_RX] = SG_KEEP("sc_rx", "div_50m", 12),
	[CLK_GATE_SC_RX_X0Y1] = SG_KEEP("sc_rx_x0y1", "div_50m", 13),
	[CLK_GATE_TOP_AXI0] = SG_KEEP("top_axi0", "div_axi", 69),
	[CLK_GATE_TOP_AXI_HSPERI] = SG_KEEP("top_axi_hsperi", "div_hsperi", 70),
	[CLK_GATE_APB_TIMER] = SG_GATE("apb_timer", "div_axi", 39),
	[CLK_GATE_CXP_CFG] = SG_KEEP("cxp_cfg", "div_axi", 15),
	[CLK_GATE_CXP_MAC] = SG_KEEP("cxp_mac", "mux_cxp_mac", 14),
	[CLK_GATE_CXP_TEST_PHY] =
	    SG_GATE("cxp_test_phy", "div_cxp_test_phy", 6),
	[CLK_GATE_CXP_TEST_ETH_PHY] =
	    SG_GATE("cxp_test_eth_phy", "div_cxp_test_eth_phy", 7),
	[CLK_GATE_PCIE_1G] = SG_GATE("pcie_1g", "div_pcie", 79),
	[CLK_GATE_C2C0_TEST_PHY] =
	    SG_GATE("c2c0_test_phy", "div_c2c0_test_phy", 4),
	[CLK_GATE_C2C1_TEST_PHY] =
	    SG_GATE("c2c1_test_phy", "div_c2c1_test_phy", 5),
	[CLK_GATE_UART_500M] = SG_GATE("uart_500m", "div_uart", 33),
	[CLK_GATE_APB_UART] = SG_GATE("apb_uart", "div_hsperi", 34),
	[CLK_GATE_APB_SPI] = SG_GATE("apb_spi", "div_hsperi", 54),
	[CLK_GATE_AHB_SPIFMC] = SG_KEEP("ahb_spifmc", "div_axi", 37),
	[CLK_GATE_APB_I2C] = SG_KEEP("apb_i2c", "div_axi", 55),
	[CLK_GATE_AXI_DBG_I2C] = SG_GATE("axi_dbg_i2c", "div_hsperi", 35),
	[CLK_GATE_GPIO_DB] = SG_KEEP("gpio_db", "div_gpio_db", 53),
	[CLK_GATE_APB_GPIO_INTR] = SG_KEEP("apb_gpio_intr", "div_axi", 52),
	[CLK_GATE_APB_GPIO] = SG_KEEP("apb_gpio", "div_axi", 51),
	[CLK_GATE_SD] = SG_GATE("sd", "div_sd", 67),
	[CLK_GATE_AXI_SD] = SG_GATE("axi_sd", "div_hsperi", 66),
	[CLK_GATE_SD_100K] = SG_GATE("sd_timer", "div_sd_timer", 68),
	[CLK_GATE_EMMC] = SG_GATE("emmc", "div_emmc", 64),
	[CLK_GATE_AXI_EMMC] = SG_GATE("axi_emmc", "div_hsperi", 63),
	[CLK_GATE_EMMC_100K] = SG_GATE("emmc_timer", "div_emmc_timer", 65),
	[CLK_GATE_EFUSE] = SG_GATE("efuse", "div_efuse", 49),
	[CLK_GATE_APB_EFUSE] = SG_GATE("apb_efuse", "div_axi", 50),
	[CLK_GATE_SYSDMA_AXI] = SG_GATE("sysdma", "div_hsperi", 32),
	[CLK_GATE_TX_ETH0] = SG_GATE("tx_eth0", "div_eth_tx", 59),
	[CLK_GATE_AXI_ETH0] = SG_GATE("axi_eth0", "div_hsperi", 60),
	[CLK_GATE_PTP_REF_I_ETH0] = SG_GATE("ptp_eth0", "div_eth_ptp", 61),
	[CLK_GATE_REF_ETH0] = SG_GATE("ref_eth0", "div_eth_ref", 62),
	[CLK_GATE_APB_RTC] = SG_KEEP("apb_rtc", "div_axi", 58),
	[CLK_GATE_APB_PWM] = SG_GATE("apb_pwm", "div_axi", 57),
	[CLK_GATE_APB_WDT] = SG_GATE("apb_wdt", "div_axi", 56),
	[CLK_GATE_AXI_SRAM] = SG_KEEP("axi_sram", "div_axi", 38),
	[CLK_GATE_AHB_ROM] = SG_KEEP("ahb_rom", "div_axi", 36),
	[CLK_GATE_PKA] = SG_GATE("pka", "div_pka", 48),
};

#define	SG44_STATUS	0x098
#define	SG44_ENABLE	0x09c
#define	SG44_LOCK(n)	(1U << (16 + (n)))
#define	SG44_UPDATE(n)	(1U << (n))
#define	SG44_VCOSEL	(3U << 16)
#define	SG44_DIVISORS	0x00ffffffU
#define	SG44_CALIBRATE	((1U << 24) | (2U << 27))
#define	SG44_APPLY	(1U << 30)
#define	SG44_PLL_MASK	(SG44_DIVISORS | (1U << 24) | (7U << 27) | SG44_APPLY)

static bool
sg44pll_ready(struct syscon *syscon, u_int pll)
{
	uint32_t status;

	status = SYSCON_READ_4(syscon, SG44_STATUS);
	return ((status & (SG44_LOCK(pll) | SG44_UPDATE(pll))) ==
	    SG44_LOCK(pll));
}

static int
sg44clk_set_mux(struct sgclk_node *cn, int idx)
{
	struct sgclk_softc *sc = cn->sc;
	struct syscon *syscon;
	uint32_t mask, reg, v;
	u_int bit, pll;

	bit = cn->def.bit;
	if (cn->def.readonly || bit >= nitems(sc->mux44) ||
	    (idx != 0 && idx != 1))
		return (EINVAL);
	syscon = sc->pll->syscon;
	/* Status bits 0..5 are MPLL0..5, followed by FPLL0 and FPLL1. */
	pll = idx == 0 ? 6 : (bit == 6 ? 7 : bit);
	if (!sg44pll_ready(syscon, pll) ||
	    (SYSCON_READ_4(syscon, SG44_ENABLE) & (1U << pll)) == 0)
		return (EBUSY);

	reg = gen44[2 * bit + idx].reg;
	mask = 1U << bit;
	mtx_lock(&sc->lock);
	v = bus_read_4(sc->regs, reg);
	if ((v & DIV_GATE) == 0) {
		bus_write_4(sc->regs, reg, v | DIV_GATE);
		fence();
		if ((bus_read_4(sc->regs, reg) & DIV_GATE) == 0) {
			mtx_unlock(&sc->lock);
			return (EIO);
		}
	}
	v = bus_read_4(sc->regs, CLKSEL) & ~mask;
	bus_write_4(sc->regs, CLKSEL, idx ? v | mask : v);
	fence();
	v = bus_read_4(sc->regs, CLKSEL);
	mtx_unlock(&sc->lock);
	return (((v & mask) != 0) == idx ? 0 : EIO);
}

/* The two post-divider fields encode factors 1 through 8 as 0 through 7. */
static int
sg44pll_choose(uint64_t fin, uint64_t *freq, int flags, uint32_t *high,
    uint32_t *low)
{
	uint64_t best, delta, diff, rate, vco;
	u_int a, b, fb, ref;

	if (fin != 25000000 || *freq < 25000000 || *freq > 3200000000ULL)
		return (ERANGE);
	delta = UINT64_MAX;
	best = 0;
	for (ref = 1; ref <= 63; ref++) {
		for (fb = 8; fb <= 1066; fb++) {
			vco = fin * fb / ref;
			if (vco < 1600000000)
				continue;
			if (vco > 3200000000ULL)
				break;
			for (a = 1; a <= 8; a++) {
				for (b = 1; b <= a; b++) {
					rate = vco / (a * b);
					if (rate > *freq &&
					    !(flags & CLK_SET_ROUND_UP))
						continue;
					if (rate < *freq &&
					    !(flags & CLK_SET_ROUND_DOWN))
						continue;
					diff = rate > *freq ? rate - *freq :
					    *freq - rate;
					if (diff >= delta)
						continue;
					*low = (vco < 2400000000ULL ? 2U : 3U)
					    << 16;
					*high = fb | (ref << 12) |
					    ((a - 1) << 18) | ((b - 1) << 21);
					if (diff == 0)
						return (0);
					best = rate;
					delta = diff;
				}
			}
		}
	}
	if (best == 0)
		return (ERANGE);
	*freq = best;
	return (0);
}

static int
sg44pll_program(struct sgclk_node *cn, uint32_t high, uint32_t low)
{
	struct syscon *syscon = cn->sc->syscon;
	u_int pll = cn->id - CLK_MPLL0;
	uint32_t reg = cn->def.reg;
	sbintime_t deadline;
	int error;

	error = SYSCON_MODIFY_4(syscon, reg - 4, SG44_VCOSEL, low & SG44_VCOSEL);
	if (error != 0)
		return (error);
	fence();
	error = SYSCON_MODIFY_4(syscon, reg, SG44_PLL_MASK,
	    (high & SG44_DIVISORS) | SG44_CALIBRATE | SG44_APPLY);
	if (error != 0)
		return (error);
	fence();
	deadline = sbinuptime() + 100 * SBT_1MS;
	do {
		if (sg44pll_ready(syscon, pll) &&
		    ((SYSCON_READ_4(syscon, reg) ^ high) & SG44_DIVISORS) == 0)
			return (0);
		DELAY(1);
	} while (sbinuptime() < deadline);
	return (ETIMEDOUT);
}

/* The clock topology lock serializes mux, divider and PLL updates. */
static int
sg44pll_set_freq(struct sgclk_node *cn, uint64_t fin, uint64_t *freq, int flags)
{
	struct sgclk_softc *gen = cn->sc->generator;
	struct syscon *syscon = cn->sc->syscon;
	u_int pll = cn->id - CLK_MPLL0;
	struct clknode *mux;
	uint32_t high, low, oldhigh, oldlow, mask;
	int error, parent, rv;

	error = sg44pll_choose(fin, freq, flags, &high, &low);
	if (error != 0 || (flags & CLK_SET_DRYRUN) != 0)
		return (error);
	if (gen == NULL || pll >= 6 || !sg44pll_ready(syscon, pll))
		return (EBUSY);
	mask = 1U << pll;
	if ((SYSCON_READ_4(syscon, SG44_ENABLE) & mask) == 0)
		return (EBUSY);
	oldhigh = SYSCON_READ_4(syscon, cn->def.reg);
	oldlow = SYSCON_READ_4(syscon, cn->def.reg - 4);
	if ((oldhigh & SG44_DIVISORS) == high)
		return (0);

	mux = gen->mux44[pll];
	parent = clknode_get_parent_idx(mux);
	error = clknode_set_parent_by_idx(mux, 0);
	if (error != 0)
		return (error);
	if ((bus_read_4(gen->regs, CLKSEL) & mask) != 0)
		return (EIO);
	error = SYSCON_MODIFY_4(syscon, SG44_ENABLE, mask, 0);
	if (error != 0)
		goto restore;
	fence();
	if ((SYSCON_READ_4(syscon, SG44_ENABLE) & mask) != 0)
		return (EIO);
	error = sg44pll_program(cn, high, low);
	/* Keep the fixed input if neither configuration locks. */
	if (error != 0 && sg44pll_program(cn, oldhigh, oldlow) != 0)
		return (EIO);
	rv = SYSCON_MODIFY_4(syscon, SG44_ENABLE, 0, mask);
	fence();
	if (rv != 0 || (SYSCON_READ_4(syscon, SG44_ENABLE) & mask) == 0)
		return (EIO);
restore:
	rv = clknode_set_parent_by_idx(mux, parent);
	return (error != 0 ? error : rv);
}

static int
sg44clk_probe(device_t dev)
{

	if (!ofw_bus_status_okay(dev) ||
	    !ofw_bus_is_compatible(dev, "sophgo,sg2044-clk"))
		return (ENXIO);
	device_set_desc(dev, "SOPHGO SG2044 peripheral clocks");
	return (BUS_PROBE_DEFAULT);
}

static int
sg44clk_attach(device_t dev)
{
	struct sgclk_softc *sc = device_get_softc(dev);
	struct sg44pll_softc *pll;
	device_t provider;
	phandle_t xref;
	pcell_t *cells;
	clk_t parent;
	u_int i;
	int error, n, rid;

	CTASSERT(nitems(gen44) == CLK_GATE_PKA + 1);
	for (i = 0; i < nitems(gen44); i++) {
		if (gen44[i].name == NULL)
			return (EINVAL);
	}
	error = ofw_bus_parse_xref_list_alloc(ofw_bus_get_node(dev), "clocks",
	    "#clock-cells", 0, &xref, &n, &cells);
	if (error != 0)
		return (error);
	OF_prop_free(cells);
	provider = OF_device_from_xref(xref);
	if (n != 1 || provider == NULL ||
	    device_get_driver(provider) != &sg44pll_driver)
		return (ENXIO);
	pll = device_get_softc(provider);
	sc->pll = &pll->clocks;
	for (i = 0; i < nitems(sg44_inputs); i++) {
		error = clk_get_by_ofw_name(dev, 0, sg44_inputs[i], &parent);
		if (error != 0)
			return (error);
		if (strcmp(clk_get_name(parent), sg44_inputs[i]) != 0)
			error = EINVAL;
		clk_release(parent);
		if (error != 0)
			return (error);
	}
	rid = 0;
	sc->regs = bus_alloc_resource_any(dev, SYS_RES_MEMORY, &rid, RF_ACTIVE);
	if (sc->regs == NULL || rman_get_size(sc->regs) < 0x164) {
		if (sc->regs != NULL)
			bus_release_resource(dev, SYS_RES_MEMORY, rid, sc->regs);
		return (ENXIO);
	}
	mtx_init(&sc->lock, "SG2044 clocks", NULL, MTX_DEF);
	sc->dom = clkdom_create(dev);
	for (i = 0; i < nitems(gen44); i++)
		sgclk_register(sc, i, &gen44[i]);
	error = clkdom_finit(sc->dom);
	if (error == 0)
		sc->pll->generator = sc;
	return (error);
}

static device_method_t sg44clk_methods[] = {
	DEVMETHOD(device_probe,		sg44clk_probe),
	DEVMETHOD(device_attach,	sg44clk_attach),
	DEVMETHOD_END
};

static driver_t sg44clk_driver = {
	"sg44clk", sg44clk_methods, sizeof(struct sgclk_softc)
};
EARLY_DRIVER_MODULE(sg44clk, simplebus, sg44clk_driver, 0, 0,
    BUS_PASS_BUS + BUS_PASS_ORDER_LAST);
