/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#ifndef _SPACEMIT_K3_CCU_H_
#define	_SPACEMIT_K3_CCU_H_

/* Additional IDs in the K3 clock binding. */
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

enum k3_unit {
	K3_PLL, K3_MPMU, K3_APBC, K3_APMU, K3_DCIU
};

struct clkdom;
struct syscon;

void k3_pll_register(struct clkdom *, struct syscon *, int, const char *,
    const char *, u_int);
enum k3_unit k3_ccu_unit(device_t);

#endif
