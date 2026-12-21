/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Han Gao <gaohan@iscas.ac.cn>
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/eventhandler.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/msgbuf.h>
#include <sys/sx.h>

#include <linux/kmsg_dump.h>

/* Allow for the priority prefix written by msgbuf_addstr(). */
#define	LKPI_KMSG_PREFIX_MAX	(sizeof(int) * NBBY + sizeof("<>") - 1)

static struct sx lkpi_dump_lock;
SX_SYSINIT(lkpi_dump_lock, &lkpi_dump_lock, "lkpi kmsg dump");

EVENTHANDLER_DECLARE(lkpi_kmsg, lkpi_kmsg_handler_t);
EVENTHANDLER_LIST_DEFINE(lkpi_kmsg);

int
lkpi_kmsg_dump_register(struct kmsg_dumper *dumper, lkpi_kmsg_handler_t handler)
{

	sx_xlock(&lkpi_dump_lock);
	if (dumper->registered) {
		sx_xunlock(&lkpi_dump_lock);
		return (-EBUSY);
	}
	dumper->registered = true;
	dumper->tag = EVENTHANDLER_REGISTER(lkpi_kmsg, handler, dumper,
	    EVENTHANDLER_PRI_ANY);
	sx_xunlock(&lkpi_dump_lock);
	return (0);
}

int
kmsg_dump_unregister(struct kmsg_dumper *dumper)
{

	sx_xlock(&lkpi_dump_lock);
	if (dumper == NULL || !dumper->registered) {
		sx_xunlock(&lkpi_dump_lock);
		return (-EINVAL);
	}
	/* Drain callbacks before the caller can free the enclosing object. */
	EVENTHANDLER_DEREGISTER(lkpi_kmsg, dumper->tag);
	dumper->tag = NULL;
	dumper->registered = false;
	sx_xunlock(&lkpi_dump_lock);
	return (0);
}

void
kmsg_dump_desc(enum kmsg_dump_reason reason, const char *desc)
{

	if (reason <= KMSG_DUMP_UNDEF || reason >= KMSG_DUMP_MAX)
		return;
	EVENTHANDLER_DIRECT_INVOKE(lkpi_kmsg, reason, desc);
}

const char *
kmsg_dump_reason_str(enum kmsg_dump_reason reason)
{

	switch (reason) {
	case KMSG_DUMP_PANIC:
		return ("Panic");
	case KMSG_DUMP_OOPS:
		return ("Oops");
	case KMSG_DUMP_EMERG:
		return ("Emergency");
	case KMSG_DUMP_SHUTDOWN:
		return ("Shutdown");
	default:
		return ("Unknown");
	}
}

static void
lkpi_kmsg_shutdown(void *arg __unused, int howto __unused)
{
	static bool in_panic;

	if (KERNEL_PANICKED()) {
		if (in_panic)
			return;
		in_panic = true;
		kmsg_dump_desc(KMSG_DUMP_PANIC, panicstr);
	} else
		kmsg_dump(KMSG_DUMP_SHUTDOWN);
}
EVENTHANDLER_DEFINE(shutdown_pre_sync, lkpi_kmsg_shutdown, NULL,
    SHUTDOWN_PRI_FIRST);

static void
lkpi_kmsg_uninit(void *arg __unused)
{

	EVENTHANDLER_DEREGISTER(shutdown_pre_sync, shutdown_pre_sync_tag);
}
SYSUNINIT(lkpi_kmsg, SI_SUB_CONFIGURE, SI_ORDER_ANY, lkpi_kmsg_uninit, NULL);

/*
 * Snapshot the byte range, not the /dev/klog reader cursor. Bias both
 * offsets by one cycle so the range is linear across a sequence wrap.
 */
void
kmsg_dump_rewind(struct kmsg_dump_iter *iter)
{
	struct msgbuf *mb = msgbufp;

	iter->cur_seq = iter->next_seq = 0;
	if (mb == NULL)
		return;
	mtx_lock_spin(&mb->msg_lock);
	iter->next_seq = (uint64_t)mb->msg_seqmod + mb->msg_wseq;
	iter->cur_seq = iter->next_seq -
	    ((mb->msg_flags & MSGBUF_WRAP) ? mb->msg_size : mb->msg_wseq);
	mtx_unlock_spin(&mb->msg_lock);
}

/* Discard overwritten bytes without extending the original snapshot. */
static bool
lkpi_kmsg_available(struct msgbuf *mb, struct kmsg_dump_iter *iter)
{
	u_int available, end, newer;

	mtx_assert(&mb->msg_lock, MA_OWNED);
	if (iter->next_seq <= iter->cur_seq)
		return (false);
	end = iter->next_seq % mb->msg_seqmod;
	newer = MSGBUF_SEQSUB(mb, mb->msg_wseq, end);
	available = (mb->msg_flags & MSGBUF_WRAP) ? mb->msg_size : mb->msg_wseq;
	if (newer >= available) {
		iter->cur_seq = iter->next_seq;
		return (false);
	}
	if (iter->next_seq - iter->cur_seq > available - newer)
		iter->cur_seq = iter->next_seq - (available - newer);
	return (true);
}

static inline char
lkpi_kmsg_byte(struct msgbuf *mb, uint64_t seq)
{

	return (mb->msg_ptr[MSGBUF_SEQ_TO_POS(mb, seq)]);
}

/* FreeBSD stores the syslog priority in the text of each record. */
static uint64_t
lkpi_kmsg_text(struct msgbuf *mb, uint64_t start, uint64_t end, bool syslog)
{
	uint64_t pos;
	char c;

	if (syslog || start == end || lkpi_kmsg_byte(mb, start) != '<')
		return (start);
	for (pos = start + 1; pos < end && pos - start < LKPI_KMSG_PREFIX_MAX;
	    pos++) {
		c = lkpi_kmsg_byte(mb, pos);
		if (c == '>' && pos > start + 1 && pos + 1 < end)
			return (pos + 1);
		if (c < '0' || c > '9')
			break;
	}
	return (start);
}

static void
lkpi_kmsg_copy(struct msgbuf *mb, uint64_t start, char *dst, size_t len)
{
	size_t first, off;

	off = MSGBUF_SEQ_TO_POS(mb, start);
	first = MIN(len, mb->msg_size - off);
	memcpy(dst, mb->msg_ptr + off, first);
	if (first < len)
		memcpy(dst + first, mb->msg_ptr, len - first);
}

bool
kmsg_dump_get_line(struct kmsg_dump_iter *iter, bool syslog, char *line,
    size_t size, size_t *len)
{
	struct msgbuf *mb = msgbufp;
	uint64_t start, end;
	size_t n;

	if (len != NULL)
		*len = 0;
	if (mb == NULL || (line != NULL && size == 0))
		return (false);
	mtx_lock_spin(&mb->msg_lock);
	if (!lkpi_kmsg_available(mb, iter)) {
		mtx_unlock_spin(&mb->msg_lock);
		return (false);
	}
	end = iter->cur_seq;
	while (end < iter->next_seq && lkpi_kmsg_byte(mb, end++) != '\n')
		continue;
	start = lkpi_kmsg_text(mb, iter->cur_seq, end, syslog);
	n = end - start;
	if (line != NULL) {
		n = MIN(n, size - 1);
		lkpi_kmsg_copy(mb, start, line, n);
		line[n] = '\0';
	}
	iter->cur_seq = end;
	mtx_unlock_spin(&mb->msg_lock);
	if (len != NULL)
		*len = n;
	return (true);
}

/*
 * Fetch the newest remaining lines in chronological order. Work from
 * the end of the caller's buffer so the panic path needs no allocation.
 */
bool
kmsg_dump_get_buffer(struct kmsg_dump_iter *iter, bool syslog, char *buf,
    size_t size, size_t *len)
{
	struct msgbuf *mb = msgbufp;
	uint64_t start, text, end, limit;
	size_t n, used;

	if (len != NULL)
		*len = 0;
	if (mb == NULL || buf == NULL || size < 2)
		return (false);
	used = 0;
	mtx_lock_spin(&mb->msg_lock);
	if (lkpi_kmsg_available(mb, iter)) {
		size = MIN(size - 1, mb->msg_size);
		while (iter->cur_seq < iter->next_seq && used < size) {
			end = iter->next_seq;
			/* Bound rescans when a single line spans many buffers. */
			limit = end - MIN(end - iter->cur_seq,
			    size - used + LKPI_KMSG_PREFIX_MAX);
			start = end - 1;
			while (start > limit &&
			    lkpi_kmsg_byte(mb, start - 1) != '\n')
				start--;
			text = lkpi_kmsg_text(mb, start, end, syslog);
			n = end - text;
			if (n > size - used) {
				if (used != 0)
					break;
				/* Split a line longer than an empty buffer. */
				start = text = end - size;
				n = size;
			}
			used += n;
			lkpi_kmsg_copy(mb, text, buf + size - used, n);
			iter->next_seq = start;
		}
	}
	mtx_unlock_spin(&mb->msg_lock);
	if (used == 0)
		return (false);
	memmove(buf, buf + size - used, used);
	buf[used] = '\0';
	if (len != NULL)
		*len = used;
	return (true);
}
