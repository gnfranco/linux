/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ESP32S31_WIFI_CAL_LEASE_H
#define ESP32S31_WIFI_CAL_LEASE_H

#include <linux/types.h>
#ifdef __KERNEL__
#include <linux/errno.h>
#else
#include <errno.h>
#endif

/* Logical prerequisites in dependency order. No register or PHY backend. */
enum s31_cal_resource {
	S31_CAL_RADIO_GRANT,	/* Includes exclusion of other SAR/analog users */
	S31_CAL_ICG_MAPS,
	S31_CAL_ACTIVE_SELECTOR,
	S31_CAL_MODEM_PLL,
	S31_CAL_WIFI_APB_BB,
	S31_CAL_FE_GATES,
	S31_CAL_SHARED_CLOCKS,
	S31_CAL_RESOURCE_COUNT
};

enum s31_cal_phase {
	S31_CAL_IDLE,
	S31_CAL_PREPARED,
	S31_CAL_VENDOR_ACTIVE,
	S31_CAL_QUARANTINED
};

/*
 * take returns 0 for a verified acquisition, -EAGAIN ONLY for a refusal
 * known to have changed nothing and left the prefix intact. Any other
 * result may mean partial acquisition. drop must check ownership and drift
 * before restoring its stage. It returns 0 only for verified restoration
 * with the lower prerequisites intact. Stop at the first doubt.
 *
 * verify must positively confirm the entire grant, resource configuration
 * and calibration prerequisites (including SAR and XTAL). quiet must prove
 * RF quiescence stable through teardown, even for a partially acquired
 * prefix. Both predicates return exactly 1 for proof. A quiet result of 0
 * means known busy, any other value means unknown. Clock state, a returned
 * call or lack of an interrupt alone cannot establish RF quiescence.
 */
struct s31_cal_ops {
	void *ctx;
	int (*take)(void *ctx, enum s31_cal_resource resource);
	int (*drop)(void *ctx, enum s31_cal_resource resource);
	int (*verify)(void *ctx);
	int (*quiet)(void *ctx);
};

struct s31_cal_handle {
	const void *owner;
	__u64 generation;
};

/*
 * One boot-lifetime, zero-initialized object per radio. The caller must
 * serialize all operations including owner death, forbid callback reentry,
 * authenticate owner tokens and pin the backend independently of its owner.
 * Grants must exclude other drivers and firmware between calls. The caller
 * must bracket all vendor execution, including deferred work, with a ticket.
 * The model admits one outstanding call and relies on the caller and
 * backend for these guarantees.
 * Quarantine pins the possible resource prefix until reboot.
 */
struct s31_cal_lease {
	struct s31_cal_ops ops;
	struct s31_cal_handle live;
	enum s31_cal_phase phase;
	unsigned int prefix;	/* Includes a possibly partially taken last stage */
	__u64 last_call;
	__u64 in_flight;
};

static inline int s31_cal_fault(struct s31_cal_lease *l)
{
	l->phase = S31_CAL_QUARANTINED;
	return -EIO;
}

static inline int s31_cal_check(const struct s31_cal_lease *l,
				struct s31_cal_handle h)
{
	if (!l)
		return -EINVAL;
	if (l->phase == S31_CAL_QUARANTINED)
		return -EIO;
	if (!h.owner || l->live.owner != h.owner ||
	    l->live.generation != h.generation)
		return -ESTALE;
	return 0;
}

/* Internal, with owner validated or during an unpublished acquire. */
static inline int s31_cal_unwind(struct s31_cal_lease *l, int rollback)
{
	int quiet;

	if (l->in_flight)
		return -EBUSY;
	if (l->prefix) {
		quiet = l->ops.quiet(l->ops.ctx);
		if (!quiet && !rollback)
			return -EBUSY;
		if (quiet != 1)
			return s31_cal_fault(l);
	}
	while (l->prefix) {
		if (l->ops.drop(l->ops.ctx, l->prefix - 1))
			return s31_cal_fault(l);
		l->prefix--;
	}
	l->phase = S31_CAL_IDLE;
	l->live.owner = 0;
	l->ops = (struct s31_cal_ops){ 0 };
	return 0;
}

static inline int s31_cal_acquire(struct s31_cal_lease *l,
				  const struct s31_cal_ops *ops,
				  const void *owner, struct s31_cal_handle *out)
{
	int ret;

	if (!l || !ops || !ops->take || !ops->drop || !ops->verify ||
	    !ops->quiet || !owner || !out)
		return -EINVAL;
	if (l->phase != S31_CAL_IDLE)
		return l->phase == S31_CAL_QUARANTINED ? -EIO : -EBUSY;
	if (l->live.generation == ~(__u64)0)
		return -EOVERFLOW;
	l->live.generation++;
	l->live.owner = owner;
	l->ops = *ops;
	l->last_call = 0;
	while (l->prefix < S31_CAL_RESOURCE_COUNT) {
		/* Journal the stage before a callback that may partially apply. */
		l->prefix++;
		ret = ops->take(ops->ctx, l->prefix - 1);
		if (ret == -EAGAIN) {
			l->prefix--;
			if (s31_cal_unwind(l, 1))
				return -EIO;
			return ret;
		}
		if (ret)
			return s31_cal_fault(l);
	}
	l->phase = S31_CAL_PREPARED;
	*out = l->live;
	return 0;
}

static inline int s31_cal_activate(struct s31_cal_lease *l, struct s31_cal_handle h)
{
	int ret = s31_cal_check(l, h);

	if (ret)
		return ret;
	if (l->phase != S31_CAL_PREPARED)
		return -EPERM;
	if (l->ops.verify(l->ops.ctx) != 1)
		return s31_cal_fault(l);
	l->phase = S31_CAL_VENDOR_ACTIVE;
	return 0;
}

static inline int s31_cal_begin_call(struct s31_cal_lease *l, struct s31_cal_handle h,
				     __u64 *ticket)
{
	int ret = s31_cal_check(l, h);

	if (ret)
		return ret;
	if (!ticket)
		return -EINVAL;
	if (l->phase != S31_CAL_VENDOR_ACTIVE)
		return -EPERM;
	if (l->in_flight)
		return -EBUSY;
	if (l->last_call == ~(__u64)0)
		return -EOVERFLOW;
	l->in_flight = ++l->last_call;
	*ticket = l->in_flight;
	return 0;
}

/* Only report completion when the caller can account for all effects. */
static inline int s31_cal_end_call(struct s31_cal_lease *l, struct s31_cal_handle h,
				   __u64 ticket)
{
	int ret = s31_cal_check(l, h);

	if (ret)
		return ret;
	if (!ticket || ticket != l->in_flight)
		return -ESTALE;
	l->in_flight = 0;
	return 0;
}

/* A trapped, timed-out or otherwise uncertain invocation is not complete. */
static inline int s31_cal_fail_call(struct s31_cal_lease *l, struct s31_cal_handle h,
				    __u64 ticket)
{
	int ret = s31_cal_check(l, h);

	if (ret)
		return ret;
	if (!ticket || ticket != l->in_flight)
		return -ESTALE;
	return s31_cal_fault(l);
}

static inline int s31_cal_release(struct s31_cal_lease *l, struct s31_cal_handle h)
{
	int ret = s31_cal_check(l, h);

	if (ret)
		return ret;
	return s31_cal_unwind(l, 0);
}

static inline int s31_cal_owner_died(struct s31_cal_lease *l, struct s31_cal_handle h)
{
	int ret = s31_cal_check(l, h);

	if (ret)
		return ret;
	return s31_cal_fault(l);
}

#endif
