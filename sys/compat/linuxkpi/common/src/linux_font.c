/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include "opt_syscons.h"

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#ifdef DEV_VT
#include <dev/vt/vt.h>
#endif

#include <linux/bitops.h>
#include <linux/font.h>

#ifdef DEV_VT
extern struct vt_font vt_font_default;

static struct font_desc lkpi_font;
static MALLOC_DEFINE(M_LKPI_FONT, "lkpi_font", "LinuxKPI console glyphs");

/*
 * DRM indexes a flat bitmap by byte. Resolve the VT Unicode mapping while
 * loading the module so the panic handler can use the font directly.
 */
static void
lkpi_font_init(void *arg __unused)
{
	const struct vt_font *vf = &vt_font_default;
	uint8_t *bytes;
	size_t stride;
	u_int i;

	lkpi_font.name = "vt";
	lkpi_font.width = vf->vf_width;
	lkpi_font.height = vf->vf_height;
	lkpi_font.charcount = UCHAR_MAX + 1;
	stride = howmany(vf->vf_width, NBBY) * vf->vf_height;
	bytes = mallocarray(lkpi_font.charcount, stride, M_LKPI_FONT, M_WAITOK);
	for (i = 0; i < lkpi_font.charcount; i++)
		memcpy(bytes + i * stride, vtfont_lookup(vf, i), stride);
	lkpi_font.data = bytes;
}

static void
lkpi_font_fini(void *arg __unused)
{

	free(__DECONST(void *, lkpi_font.data), M_LKPI_FONT);
	lkpi_font.data = NULL;
}
SYSINIT(lkpi_font, SI_SUB_DRIVERS, SI_ORDER_FIRST, lkpi_font_init, NULL);
SYSUNINIT(lkpi_font, SI_SUB_DRIVERS, SI_ORDER_FIRST, lkpi_font_fini, NULL);
#endif

const struct font_desc *
get_default_font(int xres, int yres, unsigned long *font_w,
    unsigned long *font_h)
{

#ifdef DEV_VT
	if (lkpi_font.data != NULL &&
	    (font_w == NULL || test_bit(lkpi_font.width - 1, font_w)) &&
	    (font_h == NULL || test_bit(lkpi_font.height - 1, font_h)))
		return (&lkpi_font);
#endif
	return (NULL);
}
