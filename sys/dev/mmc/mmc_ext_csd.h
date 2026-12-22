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

/* Compare stable, read-only fields across a bus width change. */
static inline bool
mmc_ext_csd_matches(const uint8_t *a, const uint8_t *b)
{
	static const uint8_t fields[] = {
		EXT_CSD_PART_SUPPORT, EXT_CSD_ERASED_MEM_CONT,
		EXT_CSD_REV, EXT_CSD_STRUCTURE, EXT_CSD_CARD_TYPE,
		EXT_CSD_PWR_CL_52_195, EXT_CSD_PWR_CL_26_195,
		EXT_CSD_PWR_CL_52_360, EXT_CSD_PWR_CL_26_360,
		EXT_CSD_S_A_TIMEOUT, EXT_CSD_HC_WP_GRP_SIZE,
		EXT_CSD_ERASE_TO_MULT, EXT_CSD_ERASE_GRP_SIZE,
		EXT_CSD_SEC_TRIM_MULT, EXT_CSD_SEC_ERASE_MULT,
		EXT_CSD_SEC_FEATURE_SUPPORT, EXT_CSD_TRIM_MULT,
		EXT_CSD_PWR_CL_200_195, EXT_CSD_PWR_CL_200_360,
		EXT_CSD_PWR_CL_52_195_DDR, EXT_CSD_PWR_CL_52_360_DDR,
		EXT_CSD_PWR_CL_200_360_DDR,
	};
	u_int i;

	for (i = 0; i < nitems(fields); i++) {
		if (a[fields[i]] != b[fields[i]])
			return (false);
	}
	return (memcmp(a + EXT_CSD_SEC_CNT, b + EXT_CSD_SEC_CNT,
	    sizeof(uint32_t)) == 0);
}

#endif /* DEV_MMC_EXT_CSD_H */
