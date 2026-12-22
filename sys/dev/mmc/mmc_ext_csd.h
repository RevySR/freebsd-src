/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#ifndef DEV_MMC_EXT_CSD_H
#define	DEV_MMC_EXT_CSD_H

#include <dev/mmc/mmcreg.h>

#define	MMC_CMD6_DEFAULT_MS	500
#define	EXT_CSD_REV_4_5		6
#define	EXT_CSD_SWITCH_UNIT_MS	10

static inline uint32_t
mmc_ext_csd_cmd6_ms(const uint8_t *ext_csd)
{

	if (ext_csd[EXT_CSD_REV] < EXT_CSD_REV_4_5 ||
	    ext_csd[EXT_CSD_GEN_CMD6_TIME] == 0)
		return (MMC_CMD6_DEFAULT_MS);
	return (ext_csd[EXT_CSD_GEN_CMD6_TIME] * EXT_CSD_SWITCH_UNIT_MS);
}

#endif /* DEV_MMC_EXT_CSD_H */
