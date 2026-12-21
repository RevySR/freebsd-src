/*
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2025-2026 The FreeBSD Foundation
 * Copyright (c) 2025-2026 Jean-Sébastien Pédron <dumbbell@FreeBSD.org>
 *
 * This software was developed by Jean-Sébastien Pédron under sponsorship
 * from the FreeBSD Foundation.
 */

#ifndef _LINUXKPI_LINUX_KMSG_DUMP_H_
#define	_LINUXKPI_LINUX_KMSG_DUMP_H_

#include <linux/errno.h>
#include <linux/list.h>

enum kmsg_dump_reason {
	KMSG_DUMP_UNDEF,
	KMSG_DUMP_PANIC,
	KMSG_DUMP_OOPS,
	KMSG_DUMP_EMERG,
	KMSG_DUMP_SHUTDOWN,
	KMSG_DUMP_MAX
};

struct kmsg_dump_iter {
	uint64_t	cur_seq;
	uint64_t	next_seq;
};

struct kmsg_dump_detail {
	enum kmsg_dump_reason reason;
	const char *description;
};

struct kmsg_dumper {
	/* Keep the private list storage and the layout of embedded dumpers. */
	union {
		struct list_head list;
		struct eventhandler_entry *tag;
	};
#if defined(LINUXKPI_VERSION) && LINUXKPI_VERSION < 61200
	void (*dump)(struct kmsg_dumper *dumper, enum kmsg_dump_reason reason);
#else
	void (*dump)(struct kmsg_dumper *dumper, struct kmsg_dump_detail *detail);
#endif
	enum kmsg_dump_reason max_reason;
	bool registered;
};

void kmsg_dump_desc(enum kmsg_dump_reason, const char *);
const char *kmsg_dump_reason_str(enum kmsg_dump_reason);

static inline void
kmsg_dump(enum kmsg_dump_reason reason)
{

	kmsg_dump_desc(reason, NULL);
}

typedef void (*lkpi_kmsg_handler_t)(void *, enum kmsg_dump_reason,
    const char *);

int lkpi_kmsg_dump_register(struct kmsg_dumper *, lkpi_kmsg_handler_t);
int kmsg_dump_unregister(struct kmsg_dumper *);

/* Compile the callback adapter with the consumer's LinuxKPI version. */
static inline void
lkpi_kmsg_dispatch(void *arg, enum kmsg_dump_reason reason, const char *desc)
{
	struct kmsg_dumper *dumper = arg;
	enum kmsg_dump_reason limit;
#if !defined(LINUXKPI_VERSION) || LINUXKPI_VERSION >= 61200
	struct kmsg_dump_detail detail = { reason, desc };
#endif

	limit = dumper->max_reason;
	if (limit == KMSG_DUMP_UNDEF)
		limit = KMSG_DUMP_OOPS;
	if (reason > limit)
		return;
#if defined(LINUXKPI_VERSION) && LINUXKPI_VERSION < 61200
	dumper->dump(dumper, reason);
#else
	dumper->dump(dumper, &detail);
#endif
}

static inline int
kmsg_dump_register(struct kmsg_dumper *dumper)
{

	if (dumper == NULL || dumper->dump == NULL)
		return (-EINVAL);
	return (lkpi_kmsg_dump_register(dumper, lkpi_kmsg_dispatch));
}

void kmsg_dump_rewind(struct kmsg_dump_iter *);
bool kmsg_dump_get_line(struct kmsg_dump_iter *, bool, char *, size_t,
    size_t *);
bool kmsg_dump_get_buffer(struct kmsg_dump_iter *, bool, char *, size_t,
    size_t *);

#endif
