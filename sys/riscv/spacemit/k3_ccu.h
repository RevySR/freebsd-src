/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#ifndef _SPACEMIT_K3_CCU_H_
#define	_SPACEMIT_K3_CCU_H_

/* Additional IDs in the K3 clock binding. */
#ifndef CLK_MPMU_I2S_SYSCLK
#define	CLK_MPMU_I2S_SYSCLK	51
#define	CLK_MPMU_I2S_BCLK_FACTOR 52
#define	CLK_MPMU_I2S1_SYSCLK_SRC 53
#endif
#ifndef CLK_APMU_PCIE_PORTA_DBI
#define	CLK_APMU_PCIE_PORTA_DBI	89
#define	CLK_APMU_PCIE_PORTB_DBI	90
#define	CLK_APMU_PCIE_PORTC_DBI	91
#define	CLK_APMU_PCIE_PORTD_DBI	92
#define	CLK_APMU_PCIE_PORTE_DBI	93
#endif
#ifndef CLK_APMU_UFS_REFCLK
#define	CLK_APMU_UFS_REFCLK	94
#endif

/* Ethernet clock selectors, gates and reset lines share these registers. */
#define	K3_APMU_EMAC0_CLK_RES_CTRL	0x3e4
#define	K3_APMU_EMAC1_CLK_RES_CTRL	0x3ec
#define	K3_APMU_EMAC2_CLK_RES_CTRL	0x248

#define	K3_APMU_ACLK_CLK_CTRL		0x388
#define	 K3_APMU_ACLK_FC		(1U << 4)

enum k3_unit {
	K3_PLL, K3_MPMU, K3_APBC, K3_APMU, K3_DCIU
};

struct clkdom;
struct syscon;

void k3_pll_register(struct clkdom *, struct syscon *, int, const char *,
    const char *, u_int);
int k3_reset_assert(device_t, intptr_t, bool);
int k3_reset_status(device_t, intptr_t, bool *);
enum k3_unit k3_ccu_unit(device_t);

#endif
