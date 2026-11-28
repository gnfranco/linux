/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ESP32S31_WIFI_CLOCK_LEASE_H
#define ESP32S31_WIFI_CLOCK_LEASE_H

#include <linux/types.h>
#ifdef __KERNEL__
#include <linux/errno.h>
#else
#include <errno.h>
#endif

/* Offline register identities. There is deliberately no address backend. */
enum s31_icg_reg {
	S31_ICG_SYSCON,	/* CLK_CONF_POWER_ST, offset 0x0c */
	S31_ICG_LPCON,	/* CLK_CONF_POWER_ST, offset 0x20 */
	S31_ICG_COUNT
};

#define S31_ICG_ACTIVE		(1U << 2)
#define S31_ICG_ACTIVE_MODEM	(S31_ICG_ACTIVE | (1U << 1))

/* MODEM_APB, MODEM_PERI, WIFI, FE. BT and ZB maps are outside this lease. */
#define S31_ICG_SYS_BITS ((S31_ICG_ACTIVE_MODEM << 28) | (S31_ICG_ACTIVE << 24) | \
			  (S31_ICG_ACTIVE_MODEM << 20) | (S31_ICG_ACTIVE_MODEM << 12))
/* BT and ZB ACTIVE maps, only for the calibration clock experiment. */
#define S31_ICG_CAL_BITS ((S31_ICG_ACTIVE << 16) | (S31_ICG_ACTIVE << 8))
/* LP_APB, I2C_MST, COEX, WIFIPWR. These are state maps, including I2C_MST. */
#define S31_ICG_LP_BITS ((S31_ICG_ACTIVE_MODEM << 28) | (S31_ICG_ACTIVE_MODEM << 24) | \
			 (S31_ICG_ACTIVE_MODEM << 20) | (S31_ICG_ACTIVE_MODEM << 16))

struct s31_icg_request {
	unsigned int reg;
	__u32 bits;	/* Additive, disjoint subsets of the whitelist */
};

/*
 * One zero-initialized lease per register bank. Caller serializes ALL
 * operations and backend changes with the same lock. The owner is a unique
 * live token. owned() models an independent grant, stable during each API
 * call. Hold the backend and token alive through release or fault diagnosis.
 * A real system's exclusion of other writers is unqualified.
 */
struct s31_icg_io {
	void *ctx;
	int (*owned)(void *ctx, const void *owner);
	int (*read)(void *ctx, unsigned int reg, __u32 *value);
	int (*update)(void *ctx, unsigned int reg, __u32 mask, __u32 value);
};

enum s31_icg_state { S31_ICG_IDLE, S31_ICG_HELD, S31_ICG_FAULT };

struct s31_icg_lease {
	enum s31_icg_state state;
	const void *owner;
	struct s31_icg_io io;
	__u32 baseline[S31_ICG_COUNT];
	__u32 added[S31_ICG_COUNT];	/* Journal before each attempted update */
	int cause;
};

static inline int s31_icg_restore_journal(struct s31_icg_lease *l, int releasing)
{
	int reg, fault = 0;
	__u32 value;

	for (reg = S31_ICG_COUNT - 1; reg >= 0; reg--) {
		__u32 mask = l->added[reg];

		if (!l->io.owned(l->io.ctx, l->owner)) {
			fault = -ESTALE;
			break;
		}
		if (releasing) {
			/* Drift invalidates our exclusive-ownership assumption. */
			if (l->io.read(l->io.ctx, reg, &value) ||
			    value != (l->baseline[reg] | mask)) {
				fault = -EIO;
				continue;
			}
		}
		if (!mask)
			continue;
		/* Even a failed update may have applied some of its mask. */
		if (l->io.update(l->io.ctx, reg, mask, 0)) {
			fault = -EIO;
			continue;
		}
		if (l->io.read(l->io.ctx, reg, &value) || value != l->baseline[reg]) {
			fault = -EIO;
			continue;
		}
		l->added[reg] = 0;
	}
	/* Detect collateral changes even in a register with no journal entry. */
	if (!fault) {
		for (reg = 0; reg < S31_ICG_COUNT; reg++) {
			if (l->io.read(l->io.ctx, reg, &value) ||
			    value != l->baseline[reg]) {
				fault = -EIO;
				break;
			}
		}
	}
	if (fault) {
		l->state = S31_ICG_FAULT;
	} else {
		l->state = S31_ICG_IDLE;
		l->owner = 0;
	}
	return fault;
}

static inline int
s31_icg_acquire(struct s31_icg_lease *l, const struct s31_icg_io *io,
		const void *owner, const __u32 expected[S31_ICG_COUNT],
		const struct s31_icg_request *req, unsigned int count)
{
	const __u32 allowed[] = { S31_ICG_SYS_BITS | S31_ICG_CAL_BITS, S31_ICG_LP_BITS };
	__u32 want[S31_ICG_COUNT] = { 0 }, value, delta;
	unsigned int i, reg;
	int err;

	if (!l || !io || !owner || !expected || !req || !count ||
	    !io->owned || !io->read || !io->update)
		return -EINVAL;
	if (l->state != S31_ICG_IDLE)
		return l->state == S31_ICG_FAULT ? -EIO : -EBUSY;
	for (i = 0; i < count; i++) {
		reg = req[i].reg;
		if (reg >= S31_ICG_COUNT || !req[i].bits ||
		    (req[i].bits & (~allowed[reg] | want[reg])))
			return -EINVAL;
		want[reg] |= req[i].bits;
	}
	if (!io->owned(io->ctx, owner))
		return -ESTALE;
	for (reg = 0; reg < S31_ICG_COUNT; reg++) {
		err = io->read(io->ctx, reg, &value);
		if (err)
			return err;
		if (value != expected[reg])
			return -ESTALE;
		l->baseline[reg] = value;
	}
	l->owner = owner;
	l->io = *io;
	l->cause = 0;
	for (reg = 0; reg < S31_ICG_COUNT; reg++) {
		delta = want[reg] & ~l->baseline[reg];
		if (!delta)
			continue;
		err = io->read(io->ctx, reg, &value);
		if (err)
			goto rollback;
		if (value != l->baseline[reg]) {
			err = -ESTALE;
			goto rollback;
		}
		l->added[reg] = delta;
		err = io->update(io->ctx, reg, delta, delta);
		if (err)
			goto rollback;
		err = io->read(io->ctx, reg, &value);
		if (err)
			goto rollback;
		if (value != (l->baseline[reg] | delta)) {
			err = -EIO;
			goto rollback;
		}
	}
	/* A later callback could also have disturbed the earlier register. */
	for (reg = 0; reg < S31_ICG_COUNT; reg++) {
		err = io->read(io->ctx, reg, &value);
		if (err)
			goto rollback;
		if (value != (l->baseline[reg] | l->added[reg])) {
			err = -EIO;
			goto rollback;
		}
	}
	l->state = S31_ICG_HELD;
	return 0;

rollback:
	l->cause = err;
	if (s31_icg_restore_journal(l, 0))
		return -EIO;
	return err;
}

static inline int s31_icg_release(struct s31_icg_lease *l, const void *owner)
{
	if (!l || !owner)
		return -EINVAL;
	if (l->state == S31_ICG_FAULT)
		return -EIO;
	if (l->state != S31_ICG_HELD || owner != l->owner)
		return -EPERM;
	return s31_icg_restore_journal(l, 1);
}

#endif
