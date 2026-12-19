/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/lock.h>
#include <sys/mutex.h>
#include <sys/rman.h>

#include <machine/bus.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/syscon/syscon.h>
#include <dev/syscon/syscon_generic.h>
#include <dt-bindings/reset/spacemit,k3-resets.h>

#include "syscon_if.h"
#include "k3_ccu.h"

struct k3_reset {
	uint16_t reg;
	uint8_t bit;
	bool active_low;
	bool valid;
};

#define	HIGH(id, reg, bit)	[id] = { reg, bit, false, true }
#define	LOW(id, reg, bit)	[id] = { reg, bit, true, true }

static const struct k3_reset mpmu_lines[] = {
	HIGH(RESET_MPMU_WDT, 0x200, 2),
	HIGH(RESET_MPMU_RIPC, 0x210, 2),
};

static const struct k3_reset apbc_lines[] = {
	HIGH(RESET_APBC_UART0, 0x000, 2),
	HIGH(RESET_APBC_UART2, 0x004, 2),
	HIGH(RESET_APBC_UART3, 0x024, 2),
	HIGH(RESET_APBC_UART4, 0x070, 2),
	HIGH(RESET_APBC_UART5, 0x074, 2),
	HIGH(RESET_APBC_UART6, 0x078, 2),
	HIGH(RESET_APBC_UART7, 0x094, 2),
	HIGH(RESET_APBC_UART8, 0x098, 2),
	HIGH(RESET_APBC_UART9, 0x09c, 2),
	HIGH(RESET_APBC_UART10, 0x154, 2),
	HIGH(RESET_APBC_GPIO, 0x008, 2),
	HIGH(RESET_APBC_PWM0, 0x00c, 2),
	HIGH(RESET_APBC_PWM1, 0x010, 2),
	HIGH(RESET_APBC_PWM2, 0x014, 2),
	HIGH(RESET_APBC_PWM3, 0x018, 2),
	HIGH(RESET_APBC_PWM4, 0x0a8, 2),
	HIGH(RESET_APBC_PWM5, 0x0ac, 2),
	HIGH(RESET_APBC_PWM6, 0x0b0, 2),
	HIGH(RESET_APBC_PWM7, 0x0b4, 2),
	HIGH(RESET_APBC_PWM8, 0x0b8, 2),
	HIGH(RESET_APBC_PWM9, 0x0bc, 2),
	HIGH(RESET_APBC_PWM10, 0x0c0, 2),
	HIGH(RESET_APBC_PWM11, 0x0c4, 2),
	HIGH(RESET_APBC_PWM12, 0x0c8, 2),
	HIGH(RESET_APBC_PWM13, 0x0cc, 2),
	HIGH(RESET_APBC_PWM14, 0x0d0, 2),
	HIGH(RESET_APBC_PWM15, 0x0d4, 2),
	HIGH(RESET_APBC_PWM16, 0x0d8, 2),
	HIGH(RESET_APBC_PWM17, 0x0dc, 2),
	HIGH(RESET_APBC_PWM18, 0x0e0, 2),
	HIGH(RESET_APBC_PWM19, 0x0e4, 2),
	HIGH(RESET_APBC_SPI0, 0x158, 2),
	HIGH(RESET_APBC_SPI1, 0x15c, 2),
	HIGH(RESET_APBC_SPI3, 0x07c, 2),
	HIGH(RESET_APBC_RTC, 0x028, 2),
	HIGH(RESET_APBC_TWSI0, 0x02c, 2),
	HIGH(RESET_APBC_TWSI1, 0x030, 2),
	HIGH(RESET_APBC_TWSI2, 0x038, 2),
	HIGH(RESET_APBC_TWSI4, 0x040, 2),
	HIGH(RESET_APBC_TWSI5, 0x04c, 2),
	HIGH(RESET_APBC_TWSI6, 0x060, 2),
	HIGH(RESET_APBC_TWSI8, 0x020, 2),
	HIGH(RESET_APBC_TIMERS0, 0x034, 2),
	HIGH(RESET_APBC_TIMERS1, 0x044, 2),
	HIGH(RESET_APBC_TIMERS2, 0x11c, 2),
	HIGH(RESET_APBC_TIMERS3, 0x120, 2),
	HIGH(RESET_APBC_TIMERS4, 0x124, 2),
	HIGH(RESET_APBC_TIMERS5, 0x128, 2),
	HIGH(RESET_APBC_TIMERS6, 0x12c, 2),
	HIGH(RESET_APBC_TIMERS7, 0x130, 2),
	HIGH(RESET_APBC_AIB, 0x03c, 2),
	HIGH(RESET_APBC_ONEWIRE, 0x048, 2),
	HIGH(RESET_APBC_I2S0, 0x080, 2),
	HIGH(RESET_APBC_I2S1, 0x084, 2),
	HIGH(RESET_APBC_I2S2, 0x088, 2),
	HIGH(RESET_APBC_I2S3, 0x08c, 2),
	HIGH(RESET_APBC_I2S4, 0x160, 2),
	HIGH(RESET_APBC_I2S5, 0x164, 2),
	HIGH(RESET_APBC_DRO, 0x058, 2),
	HIGH(RESET_APBC_IR0, 0x05c, 2),
	HIGH(RESET_APBC_IR1, 0x01c, 2),
	HIGH(RESET_APBC_TSEN, 0x06c, 2),
	HIGH(RESET_IPC_AP2AUD, 0x090, 2),
	HIGH(RESET_APBC_CAN0, 0x0a0, 2),
	HIGH(RESET_APBC_CAN1, 0x0a4, 2),
	HIGH(RESET_APBC_CAN2, 0x148, 2),
	HIGH(RESET_APBC_CAN3, 0x14c, 2),
	HIGH(RESET_APBC_CAN4, 0x150, 2),
};

static const struct k3_reset apmu_lines[] = {
	LOW(RESET_APMU_CSI, 0x024, 1),
	LOW(RESET_APMU_CCIC2PHY, 0x024, 2),
	LOW(RESET_APMU_CCIC3PHY, 0x024, 29),
	LOW(RESET_APMU_ISP_CIBUS, 0x038, 16),
	LOW(RESET_APMU_DSI_ESC, 0x044, 3),
	LOW(RESET_APMU_LCD, 0x044, 4),
	LOW(RESET_APMU_V2D, 0x044, 27),
	LOW(RESET_APMU_LCD_MCLK, 0x04c, 9),
	LOW(RESET_APMU_LCD_DSCCLK, 0x04c, 15),
	LOW(RESET_APMU_SC2_HCLK, 0x050, 0),
	LOW(RESET_APMU_CCIC_4X, 0x050, 1),
	LOW(RESET_APMU_CCIC1_PHY, 0x050, 2),
	LOW(RESET_APMU_SDH_AXI, 0x054, 0),
	LOW(RESET_APMU_SDH0, 0x054, 1),
	LOW(RESET_APMU_SDH1, 0x058, 1),
	LOW(RESET_APMU_SDH2, 0x0e0, 1),
	LOW(RESET_APMU_USB2_AHB, 0x05c, 0),
	LOW(RESET_APMU_USB2_VCC, 0x05c, 2),
	LOW(RESET_APMU_USB2_PHY, 0x05c, 3),
	LOW(RESET_APMU_USB3_A_AHB, 0x05c, 5),
	LOW(RESET_APMU_USB3_A_VCC, 0x05c, 6),
	LOW(RESET_APMU_QSPI, 0x060, 1),
	LOW(RESET_APMU_QSPI_BUS, 0x060, 0),
	LOW(RESET_APMU_DMA, 0x064, 0),
	LOW(RESET_APMU_AES_WTM, 0x068, 4),
	LOW(RESET_APMU_MCB_DCLK, 0x06c, 0),
	LOW(RESET_APMU_MCB_ACLK, 0x06c, 1),
	LOW(RESET_APMU_VPU, 0x0a4, 0),
	LOW(RESET_APMU_DTC, 0x0ac, 0),
	LOW(RESET_APMU_GPU, 0x0cc, 1),
	LOW(RESET_APMU_MC, 0x0e8, 0),
	HIGH(RESET_APMU_CPU0_POP, 0x100, 0),
	HIGH(RESET_APMU_CPU0_SW, 0x100, 1),
	HIGH(RESET_APMU_CPU1_POP, 0x100, 3),
	HIGH(RESET_APMU_CPU1_SW, 0x100, 4),
	HIGH(RESET_APMU_CPU2_POP, 0x100, 6),
	HIGH(RESET_APMU_CPU2_SW, 0x100, 7),
	HIGH(RESET_APMU_CPU3_POP, 0x100, 9),
	HIGH(RESET_APMU_CPU3_SW, 0x100, 10),
	HIGH(RESET_APMU_C0_MPSUB_SW, 0x100, 12),
	HIGH(RESET_APMU_CPU4_POP, 0x100, 16),
	HIGH(RESET_APMU_CPU4_SW, 0x100, 17),
	HIGH(RESET_APMU_CPU5_POP, 0x100, 19),
	HIGH(RESET_APMU_CPU5_SW, 0x100, 20),
	HIGH(RESET_APMU_CPU6_POP, 0x100, 22),
	HIGH(RESET_APMU_CPU6_SW, 0x100, 23),
	HIGH(RESET_APMU_CPU7_POP, 0x100, 25),
	HIGH(RESET_APMU_CPU7_SW, 0x100, 26),
	HIGH(RESET_APMU_C1_MPSUB_SW, 0x100, 28),
	HIGH(RESET_APMU_MPSUB_DBG, 0x100, 29),
	LOW(RESET_APMU_USB3_A_PHY, 0x05c, 7),
	LOW(RESET_APMU_USB3_B_AHB, 0x05c, 9),
	LOW(RESET_APMU_DSI4LN2_ESCCLK, 0x26c, 3),
	LOW(RESET_APMU_DSI4LN2_LCD_SW, 0x26c, 4),
	LOW(RESET_APMU_DSI4LN2_LCD_MCLK, 0x270, 9),
	LOW(RESET_APMU_DSI4LN2_LCD_DSCCLK, 0x270, 15),
	LOW(RESET_APMU_DSI4LN2_DPU_ACLK, 0x274, 0),
	LOW(RESET_APMU_DPU_ACLK, 0x274, 15),
	LOW(RESET_APMU_UFS_ACLK, 0x268, 0),
	LOW(RESET_APMU_EDP0, 0x23c, 0),
	LOW(RESET_APMU_EDP1, 0x23c, 16),
	LOW(RESET_APMU_USB3_B_VCC, 0x05c, 10),
	LOW(RESET_APMU_USB3_B_PHY, 0x05c, 11),
	LOW(RESET_APMU_USB3_C_AHB, 0x05c, 13),
	LOW(RESET_APMU_USB3_C_VCC, 0x05c, 14),
	LOW(RESET_APMU_USB3_C_PHY, 0x05c, 15),
	LOW(RESET_APMU_EMAC0, K3_APMU_EMAC0_CLK_RES_CTRL, 1),
	LOW(RESET_APMU_EMAC1, K3_APMU_EMAC1_CLK_RES_CTRL, 1),
	LOW(RESET_APMU_EMAC2, K3_APMU_EMAC2_CLK_RES_CTRL, 1),
	LOW(RESET_APMU_ESPI_MCLK, 0x240, 0),
	LOW(RESET_APMU_ESPI_SCLK, 0x240, 2),
	LOW(RESET_APMU_USB3_D_AHB, 0x05c, 17),
	LOW(RESET_APMU_USB3_D_VCC, 0x05c, 18),
	LOW(RESET_APMU_USB3_D_PHY, 0x05c, 19),
	HIGH(RESET_APMU_UCIE_IP, 0x11c, 1),
	HIGH(RESET_APMU_UCIE_HOT, 0x11c, 2),
	HIGH(RESET_APMU_UCIE_MON, 0x11c, 3),
	LOW(RESET_APMU_RCPU_AUDIO_SYS, 0x14c, 0),
	LOW(RESET_APMU_RCPU_MCU_CORE, 0x14c, 2),
	LOW(RESET_APMU_RCPU_AUDIO_APMU, 0x14c, 3),
	LOW(RESET_APMU_PCIE_A_DBI, 0x1f0, 3),
	LOW(RESET_APMU_PCIE_A_SLAVE, 0x1f0, 4),
	LOW(RESET_APMU_PCIE_A_MASTER, 0x1f0, 5),
	LOW(RESET_APMU_PCIE_B_DBI, 0x1d0, 3),
	LOW(RESET_APMU_PCIE_B_SLAVE, 0x1d0, 4),
	LOW(RESET_APMU_PCIE_B_MASTER, 0x1d0, 5),
	LOW(RESET_APMU_PCIE_C_DBI, 0x1c8, 3),
	LOW(RESET_APMU_PCIE_C_SLAVE, 0x1c8, 4),
	LOW(RESET_APMU_PCIE_C_MASTER, 0x1c8, 5),
	LOW(RESET_APMU_PCIE_D_DBI, 0x1e0, 3),
	LOW(RESET_APMU_PCIE_D_SLAVE, 0x1e0, 4),
	LOW(RESET_APMU_PCIE_D_MASTER, 0x1e0, 5),
	LOW(RESET_APMU_PCIE_E_DBI, 0x1e8, 3),
	LOW(RESET_APMU_PCIE_E_SLAVE, 0x1e8, 4),
	LOW(RESET_APMU_PCIE_E_MASTER, 0x1e8, 5),
};

static const struct k3_reset dciu_lines[] = {
	LOW(RESET_DCIU_HDMA, 0x22c, 0),
	LOW(RESET_DCIU_DMA350, 0x230, 0),
	LOW(RESET_DCIU_DMA350_0, 0x204, 0),
	LOW(RESET_DCIU_DMA350_1, 0x208, 0),
	LOW(RESET_DCIU_AXIDMA0, 0x20c, 0),
	LOW(RESET_DCIU_AXIDMA1, 0x210, 0),
	LOW(RESET_DCIU_AXIDMA2, 0x214, 0),
	LOW(RESET_DCIU_AXIDMA3, 0x218, 0),
	LOW(RESET_DCIU_AXIDMA4, 0x21c, 0),
	LOW(RESET_DCIU_AXIDMA5, 0x220, 0),
	LOW(RESET_DCIU_AXIDMA6, 0x224, 0),
	LOW(RESET_DCIU_AXIDMA7, 0x228, 0),
};

static const struct k3_reset *
k3_reset_lookup(device_t dev, intptr_t id)
{
	struct syscon_generic_softc *sc = device_get_softc(dev);
	static const struct {
		const struct k3_reset *lines;
		size_t count;
	} units[] = {
		[K3_MPMU] = { mpmu_lines, nitems(mpmu_lines) },
		[K3_APBC] = { apbc_lines, nitems(apbc_lines) },
		[K3_APMU] = { apmu_lines, nitems(apmu_lines) },
		[K3_DCIU] = { dciu_lines, nitems(dciu_lines) },
	};
	const struct k3_reset *r;
	enum k3_unit u;

	u = k3_ccu_unit(dev);
	if (id < 0 || id >= units[u].count)
		return (NULL);
	r = &units[u].lines[id];
	if (!r->valid || r->reg + 4 > rman_get_size(sc->mem_res))
		return (NULL);
	return (r);
}

int
k3_reset_assert(device_t dev, intptr_t id, bool asserted)
{
	struct syscon_generic_softc *sc = device_get_softc(dev);
	const struct k3_reset *r;
	uint32_t mask;
	int error;

	r = k3_reset_lookup(dev, id);
	if (r == NULL)
		return (EINVAL);
	mask = 1U << r->bit;
	error = SYSCON_MODIFY_4(sc->syscon, r->reg, mask,
	    asserted != r->active_low ? mask : 0);
	fence();
	return (error);
}

int
k3_reset_status(device_t dev, intptr_t id, bool *asserted)
{
	struct syscon_generic_softc *sc = device_get_softc(dev);
	const struct k3_reset *r;
	uint32_t v;

	r = k3_reset_lookup(dev, id);
	if (r == NULL)
		return (EINVAL);
	v = SYSCON_READ_4(sc->syscon, r->reg);
	*asserted = ((v & (1U << r->bit)) != 0) != r->active_low;
	return (0);
}
