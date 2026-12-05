/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ESP32S31_WIFI_RUNTIME_H
#define ESP32S31_WIFI_RUNTIME_H

#include "esp32s31-wifi-prepared.h"

#define S31_RUNTIME_DWELL_MS 1000U
#define S31_RUNTIME_PBUS_DWELL_MS 1500U
#define S31_RUNTIME_PBUS_GROUP_DWELL_MS 1800U
#define S31_RUNTIME_SW_TIMING_DWELL_MS 2300U
#define S31_RUNTIME_PWDET_FE_PARTIAL_DWELL_MS 2700U
#define S31_RUNTIME_TSENS_DAC_DWELL_MS 3100U
/* Terminal TSENS profile includes the continuous raw sampling reserve. */
#define S31_RUNTIME_TSENS_MEASURE_DWELL_MS 4000U
#define S31_RUNTIME_RC_DWELL_MS 5500U
#define S31_RUNTIME_FILTER_DWELL_MS 10000U
#define S31_RUNTIME_RFPLL_DWELL_MS 15000U
#define S31_RUNTIME_RFPLL_FREQ_DWELL_MS 23000U
#define S31_RUNTIME_POST_CAP_DWELL_MS 25000U
#define S31_RUNTIME_SAR2_XTAL_DWELL_MS 25400U
#define S31_RUNTIME_RX_BOOTSTRAP_DWELL_MS 29400U
#define S31_RUNTIME_RX_ACTIVE_DWELL_MS 29650U
#define S31_RUNTIME_RX_ANALOG_DWELL_MS 31150U
#define S31_RUNTIME_MAC_RX_DWELL_MS 33150U
#define S31_MAC_POLICY_MS 1000U
#define S31_RUNTIME_MAC_POLICY_DWELL_MS (S31_RUNTIME_MAC_RX_DWELL_MS + S31_MAC_POLICY_MS)
#define S31_MAC_TX_MS 1000U
#define S31_RUNTIME_MAC_TX_DWELL_MS (S31_RUNTIME_MAC_POLICY_DWELL_MS + S31_MAC_TX_MS)
#define S31_MAC_CLOCK_MS 7000U
#define S31_RUNTIME_MAC_CLOCK_DWELL_MS (S31_RUNTIME_MAC_RESPONSE_DWELL_MS + S31_MAC_CLOCK_MS)
#define S31_MAC_ON_RX_ANALOG_MS 4000U
#define S31_RUNTIME_MAC_ON_RX_ANALOG_DWELL_MS \
	(S31_RUNTIME_MAC_CLOCK_DWELL_MS + S31_MAC_ON_RX_ANALOG_MS)
#define S31_MAC_ON_RX_RELOAD_MS 2000U
#define S31_RUNTIME_MAC_ON_RX_RELOAD_DWELL_MS \
	(S31_RUNTIME_MAC_ON_RX_ANALOG_DWELL_MS + S31_MAC_ON_RX_RELOAD_MS)
#define S31_MAC_ON_RX_ENABLE_MS 2000U
#define S31_RUNTIME_MAC_ON_RX_ENABLE_DWELL_MS \
	(S31_RUNTIME_MAC_ON_RX_RELOAD_DWELL_MS + S31_MAC_ON_RX_ENABLE_MS)
#define S31_MAC_ON_TX_ISOLATION_MS 1000U
#define S31_RUNTIME_MAC_ON_TX_ISOLATION_DWELL_MS \
	(S31_RUNTIME_MAC_ON_RX_ENABLE_DWELL_MS + S31_MAC_ON_TX_ISOLATION_MS)
#define S31_MAC_ON_RX_WINDOW_MS 4000U
#define S31_RUNTIME_MAC_ON_RX_WINDOW_DWELL_MS \
	(S31_RUNTIME_MAC_ON_TX_ISOLATION_DWELL_MS + S31_MAC_ON_RX_WINDOW_MS)
#define S31_MAC_RESPONSE_MS 1000U
#define S31_RUNTIME_MAC_RESPONSE_DWELL_MS (S31_RUNTIME_MAC_TX_DWELL_MS + S31_MAC_RESPONSE_MS)

/*
 * Offline PREPARED orchestration. The independent owner zero-initializes
 * the state, supplies permanent ops and journal, serializes all entries and
 * forbids callback reentry. No requester's storage may back this object.
 * Quarantine pins the owner, claims, journal and callbacks until reset.
 *
 * grant returns exactly 1 for an external reservation covering all writers
 * and pending work. This model cannot establish a physical grant. Resource
 * callbacks must also check reservation and expected state at each write,
 * including sub-operations inside a reset pulse. verify proves full PREPARED;
 * quiet proves quiescence even for a partial prefix. idle checks the saved
 * baseline, clear backend-local grant and admission/profile prerequisites.
 *
 * arm queues one owner-owned delivery before start returns. The clock and
 * explicit expiry timestamps are monotonic milliseconds in the same domain.
 * The timer is a scheduling target, not a hard physical deadline. Record
 * expiry service time even when late. Caller drains queued deliveries before
 * freeing a successfully detached owner, outside the serialization lock.
 * An early delivery (-EAGAIN) must still be serviced at the original deadline.
 * Capture delivery timestamps under the same serialization lock. A backwards
 * timestamp in a live generation is a clock contract fault, not a renewal.
 */
struct s31_runtime_ops {
	struct s31_cal_ops resource;
	int (*grant)(void *ctx);
	int (*idle)(void *ctx);
	__u64 (*now_ms)(void *ctx);
	int (*arm)(void *ctx, __u64 generation, __u64 deadline_ms);
};

struct s31_runtime {
	struct s31_runtime_ops ops;
	struct s31_prepared_journal *journal;
	struct s31_prepared_session session;
	__u64 started_ms;
	__u64 deadline_ms;
	__u64 serviced_ms;
	__u64 last_observed_ms;
	bool took_grant;	/* Includes a grant since unwound during this start. */
	bool closed;
};

static inline bool s31_runtime_granted(struct s31_runtime *r)
{
	return r->ops.grant(r->ops.resource.ctx) == 1;
}

static inline int s31_runtime_take(void *ctx, enum s31_cal_resource res)
{
	struct s31_runtime *r = ctx;
	struct s31_cal_ops *op = &r->ops.resource;
	int ret;

	if (!s31_runtime_granted(r))
		return res == S31_CAL_RADIO_GRANT ? -EAGAIN : -EIO;
	ret = op->take(op->ctx, res);
	if (res == S31_CAL_RADIO_GRANT && !ret)
		r->took_grant = true;
	return s31_runtime_granted(r) ? ret : -EIO;
}

static inline int s31_runtime_drop(void *ctx, enum s31_cal_resource res)
{
	struct s31_runtime *r = ctx;
	struct s31_cal_ops *op = &r->ops.resource;
	int ret;

	if (!s31_runtime_granted(r))
		return -EIO;
	ret = op->drop(op->ctx, res);
	return s31_runtime_granted(r) ? ret : -EIO;
}

static inline int s31_runtime_full(void *ctx)
{
	struct s31_runtime *r = ctx;
	struct s31_cal_ops *op = &r->ops.resource;

	return s31_runtime_granted(r) && op->verify(op->ctx) == 1 &&
	       s31_runtime_granted(r);
}

static inline int s31_runtime_quiet(void *ctx)
{
	struct s31_runtime *r = ctx;
	struct s31_cal_ops *op = &r->ops.resource;

	return s31_runtime_granted(r) && op->quiet(op->ctx) == 1 &&
	       s31_runtime_granted(r);
}

static inline bool s31_runtime_idle(struct s31_runtime *r)
{
	struct s31_cal_lease *l = &r->session.lease;

	/* idle() includes proof of a clear local grant. */
	return r->ops.idle(r->ops.resource.ctx) == 1 &&
	       s31_prepared_session_disposable(&r->session, r->journal, false) &&
	       !l->live.owner && !l->last_call && !l->in_flight;
}

static inline bool s31_runtime_restored(struct s31_runtime *r)
{
	return s31_runtime_granted(r) && s31_runtime_idle(r) &&
	       s31_runtime_granted(r);
}

static inline int s31_runtime_start(struct s31_runtime *r, unsigned int dwell_ms)
{
	const struct s31_cal_ops wrapped = {
		.ctx = r, .take = s31_runtime_take, .drop = s31_runtime_drop,
		.verify = s31_runtime_full, .quiet = s31_runtime_quiet,
	};
	struct s31_cal_ops *op = &r->ops.resource;
	struct s31_cal_lease *l = &r->session.lease;
	int ret;

	if (dwell_ms != S31_RUNTIME_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_PBUS_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_PBUS_GROUP_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_SW_TIMING_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_PWDET_FE_PARTIAL_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_TSENS_DAC_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_TSENS_MEASURE_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_RC_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_FILTER_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_RFPLL_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_RFPLL_FREQ_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_POST_CAP_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_SAR2_XTAL_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_RX_BOOTSTRAP_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_RX_ACTIVE_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_RX_ANALOG_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_MAC_RX_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_MAC_POLICY_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_MAC_TX_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_MAC_RESPONSE_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_MAC_CLOCK_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_MAC_ON_RX_ANALOG_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_MAC_ON_RX_RELOAD_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_MAC_ON_RX_ENABLE_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_MAC_ON_TX_ISOLATION_DWELL_MS &&
	    dwell_ms != S31_RUNTIME_MAC_ON_RX_WINDOW_DWELL_MS)
		return -EINVAL;
	if (l->phase == S31_CAL_QUARANTINED)
		return -EIO;
	if (r->closed)
		return -ENODEV;
	if (s31_prepared_session_busy(&r->session))
		return -EBUSY;
	if (!r->journal || !op->take || !op->drop || !op->quiet ||
	    !op->verify || !r->ops.grant || !r->ops.idle ||
	    !r->ops.arm || !r->ops.now_ms)
		return -EINVAL;
	if (!s31_runtime_granted(r) || !s31_runtime_idle(r))
		return -EAGAIN;
	r->took_grant = false;
	ret = s31_prepared_session_start(&r->session, &wrapped);
	if (ret) {
		/* A clean partial rollback also needs a final IDLE proof. */
		if (ret == -EAGAIN && r->took_grant && !s31_runtime_restored(r))
			return s31_cal_fault(l);
		return ret;
	}
	r->started_ms = r->ops.now_ms(op->ctx);
	if (r->started_ms > ~(__u64)0 - dwell_ms)
		return s31_cal_fault(l);
	r->deadline_ms = r->started_ms + dwell_ms;
	r->serviced_ms = 0;
	r->last_observed_ms = r->started_ms;
	if (r->ops.arm(op->ctx, l->live.generation, r->deadline_ms) ||
	    !s31_runtime_granted(r))
		return s31_cal_fault(l);
	return 0;
}

static inline int s31_runtime_verify(struct s31_runtime *r)
{
	if (r->session.lease.phase == S31_CAL_QUARANTINED)
		return -EIO;
	if (r->closed)
		return -ENODEV;
	return s31_prepared_session_verify(&r->session);
}

static inline int s31_runtime_expire(struct s31_runtime *r, __u64 generation,
				     __u64 now_ms)
{
	struct s31_cal_lease *l = &r->session.lease;

	if (l->phase == S31_CAL_QUARANTINED)
		return -EIO;
	if (r->closed || !r->session.handle.owner ||
	    generation != r->session.handle.generation)
		return -ESTALE;
	if (now_ms < r->last_observed_ms)
		return s31_cal_fault(l);
	r->last_observed_ms = now_ms;
	if (now_ms < r->deadline_ms) {
		if (s31_runtime_verify(r))
			return s31_cal_fault(l);
		return -EAGAIN;
	}
	r->serviced_ms = now_ms;
	if (s31_prepared_session_stop(&r->session) ||
	    !s31_runtime_restored(r))
		return s31_cal_fault(l);
	return 0;
}

/* Owner loss or detach closes admission. A held session cannot be freed. */
static inline int s31_runtime_detach(struct s31_runtime *r)
{
	if (r->session.lease.phase == S31_CAL_QUARANTINED)
		return -EIO;
	if (r->closed)
		return 0;
	r->closed = true;
	if (s31_prepared_session_busy(&r->session) || !r->ops.idle ||
	    !r->journal || !s31_runtime_idle(r))
		return s31_cal_fault(&r->session.lease);
	return 0;
}

#endif
