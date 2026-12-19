/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#ifndef _SPACEMIT_K3_PCIE_H_
#define	_SPACEMIT_K3_PCIE_H_

/* APMU clock and reset registers for the five root complexes. */
#define	K3_PCIE_A		0x1f0
#define	K3_PCIE_B		0x1d0
#define	K3_PCIE_C		0x1c8
#define	K3_PCIE_D		0x1e0
#define	K3_PCIE_E		0x1e8
#define	K3_APMU_LTSSM		(1U << 6)
#define	K3_APMU_HOLD_PHY	(1U << 30)

#define	K3_LANE_MATRIX		0x1d8
#define	K3_MATRIX_MASK		0x1f
#define	K3_MATRIX_SPLIT		(1U << 4)
#define	K3_MATRIX_PORT_B	(1U << 3)
#define	K3_PHY_GROUPS		6

/* Groups 0 and 1 each contain two lanes. Groups 2 through 5 have one. */
static inline u_int
k3_phy_width(u_int group)
{

	return (group < 2 ? 2 : 1);
}

/* Return the owning PCIe port register, or zero for a USB3 lane. */
static inline u_int
k3_phy_port(uint32_t matrix, u_int group)
{

	if ((matrix & K3_MATRIX_SPLIT) == 0 || group == 0)
		return (K3_PCIE_A);
	if (group == 1)
		return ((matrix & K3_MATRIX_PORT_B) ? K3_PCIE_B : K3_PCIE_A);
	if (group == 5)
		return (K3_PCIE_E);
	if ((matrix & (1U << (4 - group))) != 0)
		return (0);
	return (group == 4 ? K3_PCIE_D : K3_PCIE_C);
}

#endif
