// SPDX-License-Identifier: GPL-2.0-only
/* Host model. These callbacks operate only on the fixture. */
#include <stdio.h>
#include <stdlib.h>

#include "../../../../drivers/soc/esp32s31-wifi-cal-lease.h"

#define CHECK(expr) do {						\
	if (!(expr)) {							\
		fprintf(stderr, "%s:%d: %s\n", __func__, __LINE__, #expr);	\
		exit(1);						\
	}								\
} while (0)

static const enum s31_cal_resource order[S31_CAL_RESOURCE_COUNT] = {
	S31_CAL_RADIO_GRANT, S31_CAL_ICG_MAPS, S31_CAL_ACTIVE_SELECTOR,
	S31_CAL_MODEM_PLL, S31_CAL_WIFI_APB_BB, S31_CAL_FE_GATES,
	S31_CAL_SHARED_CLOCKS
};

struct fixture {
	struct s31_cal_lease lease;
	struct s31_cal_handle h;
	unsigned int depth, takes, drops, proofs, probes;
	unsigned int bad_take, bad_drop;
	int take_result, verified, quiet;
};

static int take(void *ctx, enum s31_cal_resource resource)
{
	struct fixture *f = ctx;

	CHECK(f->depth < S31_CAL_RESOURCE_COUNT && resource == order[f->depth]);
	CHECK(f->lease.prefix == f->depth + 1);
	if (++f->takes == f->bad_take) {
		if (f->take_result != -EAGAIN)
			f->depth++;	/* Side effect before reporting failure */
		return f->take_result;
	}
	f->depth++;
	return 0;
}

static int drop(void *ctx, enum s31_cal_resource resource)
{
	struct fixture *f = ctx;

	CHECK(f->depth && resource == order[f->depth - 1]);
	CHECK(f->lease.prefix == f->depth && !f->lease.in_flight);
	CHECK(f->quiet == 1 && f->probes);
	f->depth--;
	return ++f->drops == f->bad_drop ? -EIO : 0;
}

static int verify(void *ctx)
{
	struct fixture *f = ctx;

	CHECK(f->lease.phase == S31_CAL_PREPARED && f->depth == S31_CAL_RESOURCE_COUNT);
	f->proofs++;
	return f->verified;
}

static int quiet(void *ctx)
{
	struct fixture *f = ctx;

	CHECK(!f->lease.in_flight && f->depth);
	f->probes++;
	return f->quiet;
}

static int acquire(struct fixture *f, const void *owner)
{
	const struct s31_cal_ops ops = { f, take, drop, verify, quiet };

	return s31_cal_acquire(&f->lease, &ops, owner, &f->h);
}

static void lifecycle(void)
{
	struct fixture f = { .quiet = 1, .verified = 1 };
	struct s31_cal_lease *l = &f.lease;
	struct s31_cal_handle old, wrong;
	__u64 first, second;

	CHECK(!acquire(&f, &f));
	old = f.h;
	wrong = old;
	wrong.owner = &wrong;
	CHECK(acquire(&f, wrong.owner) == -EBUSY && acquire(&f, &f) == -EBUSY);
	CHECK(s31_cal_activate(l, wrong) == -ESTALE && !f.proofs);
	CHECK(s31_cal_begin_call(l, f.h, &first) == -EPERM);
	CHECK(!s31_cal_activate(l, f.h) && f.proofs == 1);
	CHECK(s31_cal_activate(l, f.h) == -EPERM);
	CHECK(!s31_cal_begin_call(l, f.h, &first));
	CHECK(s31_cal_begin_call(l, f.h, &second) == -EBUSY);
	CHECK(s31_cal_release(l, f.h) == -EBUSY && !f.probes);
	CHECK(!s31_cal_end_call(l, f.h, first));
	CHECK(!s31_cal_begin_call(l, f.h, &second) && second != first);
	CHECK(s31_cal_end_call(l, old, first) == -ESTALE && l->in_flight == second);
	CHECK(!s31_cal_end_call(l, f.h, second));
	f.quiet = 0;
	CHECK(s31_cal_release(l, f.h) == -EBUSY && !f.drops);
	f.quiet = 1;
	CHECK(!s31_cal_release(l, f.h) && f.probes == 2);
	CHECK(!f.depth && !l->prefix && l->phase == S31_CAL_IDLE);
	CHECK(s31_cal_release(l, old) == -ESTALE);
	CHECK(!acquire(&f, &f) && old.generation != f.h.generation);
	CHECK(s31_cal_activate(l, old) == -ESTALE);
	CHECK(s31_cal_owner_died(l, old) == -ESTALE);
	CHECK(!s31_cal_activate(l, f.h));
	CHECK(!s31_cal_begin_call(l, f.h, &first));
	CHECK(s31_cal_begin_call(l, old, &second) == -ESTALE);
	CHECK(s31_cal_end_call(l, old, first) == -ESTALE && l->in_flight == first);
	CHECK(s31_cal_release(l, old) == -ESTALE && f.probes == 2);
	CHECK(!s31_cal_end_call(l, f.h, first));
	l->last_call = ~(__u64)0;
	CHECK(s31_cal_begin_call(l, f.h, &first) == -EOVERFLOW && !l->in_flight);
	CHECK(!s31_cal_release(l, f.h) && !f.depth);
	l->live.generation = ~(__u64)0;
	CHECK(acquire(&f, &f) == -EOVERFLOW && f.takes == 2 * S31_CAL_RESOURCE_COUNT);
}

static void quarantined(struct fixture *f)
{
	struct s31_cal_lease *l = &f->lease;
	unsigned int calls = f->takes + f->drops + f->proofs + f->probes;
	__u64 ticket;

	CHECK(l->phase == S31_CAL_QUARANTINED && l->live.owner == f);
	CHECK(acquire(f, f) == -EIO);
	CHECK(s31_cal_release(l, f->h) == -EIO);
	CHECK(s31_cal_activate(l, f->h) == -EIO);
	CHECK(s31_cal_begin_call(l, f->h, &ticket) == -EIO);
	CHECK(s31_cal_end_call(l, f->h, 1) == -EIO);
	CHECK(s31_cal_fail_call(l, f->h, 1) == -EIO);
	CHECK(s31_cal_owner_died(l, f->h) == -EIO);
	CHECK(calls == f->takes + f->drops + f->proofs + f->probes);
}

static void stages(void)
{
	unsigned int i;

	for (i = 1; i <= S31_CAL_RESOURCE_COUNT; i++) {
		struct fixture f = { .bad_take = i, .take_result = -EAGAIN, .quiet = 1 };

		CHECK(acquire(&f, &f) == -EAGAIN && !f.h.owner);
		CHECK(f.lease.phase == S31_CAL_IDLE && !f.depth && !f.lease.prefix);
		CHECK(f.drops == i - 1 && f.probes == (i > 1));
		CHECK(!acquire(&f, &f) && !s31_cal_release(&f.lease, f.h));

		f = (struct fixture){ .bad_take = i, .take_result = -EIO };
		CHECK(acquire(&f, &f) == -EIO && !f.h.owner);
		CHECK(f.lease.prefix == i && f.depth == i && !f.drops && !f.probes);
		quarantined(&f);

		f = (struct fixture){ .bad_drop = i, .quiet = 1 };
		CHECK(!acquire(&f, &f));
		CHECK(s31_cal_release(&f.lease, f.h) == -EIO);
		CHECK(f.drops == i && f.lease.prefix == S31_CAL_RESOURCE_COUNT - i + 1);
		quarantined(&f);
	}
}

static void faults(void)
{
	struct fixture f = { .bad_take = 4, .take_result = -EAGAIN, .quiet = 1, .bad_drop = 2 };
	struct s31_cal_lease *l = &f.lease;
	__u64 ticket;

	CHECK(acquire(&f, &f) == -EIO && f.drops == 2 && l->prefix == 2);
	quarantined(&f);

	f = (struct fixture){ .bad_take = 3, .take_result = -EAGAIN };
	CHECK(acquire(&f, &f) == -EIO && !f.drops && l->prefix == 2);
	quarantined(&f);

	f = (struct fixture){ .verified = -EIO };
	CHECK(!acquire(&f, &f));
	CHECK(s31_cal_activate(l, f.h) == -EIO && !f.drops);
	quarantined(&f);

	f = (struct fixture){ .verified = 1, .quiet = -EIO };
	CHECK(!acquire(&f, &f) && !s31_cal_activate(l, f.h));
	CHECK(s31_cal_release(l, f.h) == -EIO && !f.drops && f.probes == 1);
	quarantined(&f);

	f = (struct fixture){ .verified = 1, .quiet = 1 };
	CHECK(!acquire(&f, &f) && !s31_cal_activate(l, f.h));
	CHECK(!s31_cal_begin_call(l, f.h, &ticket));
	CHECK(s31_cal_owner_died(l, f.h) == -EIO && l->in_flight == ticket);
	CHECK(!f.drops && !f.probes);
	quarantined(&f);
}

static void failed_call(void)
{
	struct fixture f = { .verified = 1, .quiet = 1 };
	struct s31_cal_lease *l = &f.lease;
	__u64 ticket;

	CHECK(!acquire(&f, &f) && !s31_cal_activate(l, f.h));
	CHECK(!s31_cal_begin_call(l, f.h, &ticket));
	CHECK(s31_cal_fail_call(l, f.h, ticket + 1) == -ESTALE);
	CHECK(l->phase == S31_CAL_VENDOR_ACTIVE && l->in_flight == ticket);
	CHECK(s31_cal_fail_call(l, f.h, ticket) == -EIO);
	CHECK(l->in_flight == ticket && l->prefix == S31_CAL_RESOURCE_COUNT);
	CHECK(!f.drops && !f.probes);
	quarantined(&f);
}

int main(void)
{
	lifecycle();
	stages();
	faults();
	failed_call();
	puts("PASS: offline S31 persistent calibration lease");
	return 0;
}
