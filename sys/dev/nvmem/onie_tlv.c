/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

/* Read-only ONIE TlvInfo layout for NVMEM providers. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/endian.h>
#include <sys/gsb_crc32.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <machine/bus.h>

#include <dev/ofw/openfirm.h>
#include "nvmem.h"
#include "nvmem_if.h"

#define	ONIE_HEADER	11
#define	ONIE_MAX	2048
#define	ONIE_CRC	0xfe
#define	ONIE_MAC	0x24
#define	ONIE_COUNT	0x2a

static const char * const fields[] = {
	[0x21] = "product-name",
	[0x22] = "part-number",
	[0x23] = "serial-number",
	[ONIE_MAC] = "mac-address",
	[0x25] = "manufacture-date",
	[0x26] = "device-version",
	[0x27] = "label-revision",
	[0x28] = "platform-name",
	[0x29] = "onie-version",
	[ONIE_COUNT] = "num-macs",
	[0x2b] = "manufacturer",
	[0x2c] = "country-code",
	[0x2d] = "vendor",
	[0x2e] = "diag-version",
	[0x2f] = "service-tag",
};

/* Validate the whole table, including the final CRC TLV, before using it. */
static int
onie_lookup(const uint8_t *data, size_t len, const char *name, uint32_t index,
    void *buf, size_t *size)
{
	const uint8_t *value = NULL;
	uint32_t count = 0, carry, sum;
	uint8_t addr[6], type, n;
	size_t end, off, bytes = 0;
	bool have_count = false;
	int i;

	if (len < ONIE_HEADER + 6 || len > ONIE_MAX ||
	    memcmp(data, "TlvInfo\0\1", 9) != 0 ||
	    be16dec(data + 9) != len - ONIE_HEADER)
		return (EINVAL);
	end = len - 6;
	if (data[end] != ONIE_CRC || data[end + 1] != 4 ||
	    crc32(data, len - 4) != be32dec(data + len - 4))
		return (EIO);
	for (off = ONIE_HEADER; off < end; off += n) {
		if (end - off < 2)
			return (EINVAL);
		type = data[off++];
		n = data[off++];
		if (n > end - off || type == ONIE_CRC)
			return (EINVAL);
		if (type == ONIE_COUNT) {
			if (n != 2 || have_count)
				return (EINVAL);
			have_count = true;
			count = be16dec(data + off);
		}
		if (type < nitems(fields) && fields[type] != NULL &&
		    strcmp(name, fields[type]) == 0) {
			if (value != NULL)
				return (EINVAL);
			value = data + off;
			bytes = n;
		}
	}
	if (value == NULL)
		return (ENOENT);
	if (strcmp(name, fields[ONIE_MAC]) == 0) {
		if (bytes != sizeof(addr) || (have_count ? index >= count :
		    index != 0))
			return (EINVAL);
		carry = index;
		for (i = sizeof(addr) - 1; i >= 0; i--) {
			sum = value[i] + carry;
			addr[i] = sum;
			carry = sum >> 8;
		}
		if (carry != 0 || (addr[0] & 1) != 0)
			return (ERANGE);
		value = addr;
	} else if (index != 0)
		return (EINVAL);
	if (buf != NULL) {
		if (*size != bytes)
			return (EINVAL);
		memcpy(buf, value, bytes);
	}
	*size = bytes;
	return (0);
}

int
nvmem_onie_read(device_t dev, const char *name, uint32_t index,
    void *buf, size_t *size)
{
	uint8_t header[ONIE_HEADER], *data;
	size_t len;
	int error;

	error = NVMEM_READ(dev, 0, sizeof(header), header);
	if (error != 0)
		return (error);
	if (memcmp(header, "TlvInfo\0\1", 9) != 0)
		return (EINVAL);
	len = ONIE_HEADER + be16dec(header + 9);
	if (len > ONIE_MAX || len < ONIE_HEADER + 6)
		return (EINVAL);
	data = malloc(len, M_DEVBUF, M_WAITOK);
	error = NVMEM_READ(dev, 0, len, data);
	if (error == 0)
		error = onie_lookup(data, len, name, index, buf, size);
	free(data, M_DEVBUF);
	return (error);
}
