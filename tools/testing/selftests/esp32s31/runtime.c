// SPDX-License-Identifier: GPL-2.0-only
/* Synchronous fake owner, scheduler, reservation producer and registers. */
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BIT(n) (1U << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#include "../../../../drivers/soc/esp32s31-wifi-runtime.h"

#define CHECK(x) do {							\
	if (!(x)) {							\
		fprintf(stderr, "%s:%d: %s\n", __func__, __LINE__, #x);	\
		exit(1);						\
	}								\
} while (0)

static const __u32 baseline[S31_PREP_WORDS] = {
	[S31_PREP_PLL] = 0x25, [S31_PREP_CLK0] = 0x00201002
};

static const __u32 held[S31_PREP_WORDS] = {
	[S31_PREP_SYS] = 0x64646400, [S31_PREP_LP] = 0x66660000,
	[S31_PREP_SELECT] = 0x80000000, [S31_PREP_PLL] = 0x3d,
	[S31_PREP_CLK0] = 0x10201002, [S31_PREP_CLK1] = 0x003be5ff
};

struct fixture {
	struct s31_prepared_journal j;
	struct s31_runtime r;
	__u32 actual[S31_PREP_WORDS];
	__u64 now, due, generation;
	unsigned int arms, writes, pulses, quiet_checks;
	unsigned int grant_checks, lose_at, moves;
	unsigned int before[2 * S31_CAL_RESOURCE_COUNT];
	unsigned int fail_write, drift_write;
	int reservation, quiet_result, refuse, arm_error;
	bool local, bad_final, lose_final, lose_arm;
};

static int grant(void *ctx)
{
	struct fixture *f = ctx;

	if (++f->grant_checks == f->lose_at)
		f->reservation = 0;
	return f->reservation;
}

static int check(struct s31_prepared_journal *j)
{
	struct fixture *f = (struct fixture *)j;

	return f->reservation == 1 && f->local &&
	       !memcmp(j->expected, f->actual, sizeof(f->actual));
}

static int write_word(struct s31_prepared_journal *j,
		      const struct s31_prepared_step *s, __u32 value)
{
	struct fixture *f = (struct fixture *)j;

	CHECK(f->reservation == 1 && f->local);
	f->writes++;
	f->actual[s->word] = value;
	if (f->writes == f->fail_write)
		return -EIO;
	if (s->word == S31_PREP_RESET) {
		CHECK(value == S31_WIFI_BB_RESET && f->reservation == 1);
		f->actual[s->word] = j->prior[j->verified];
		f->pulses++;
	}
	if (f->writes == f->drift_write)
		f->actual[S31_PREP_CLK0] ^= BIT(31);
	return 0;
}

static int move(struct fixture *f, enum s31_cal_resource res, bool take)
{
	CHECK(f->moves < ARRAY_SIZE(f->before));
	f->before[f->moves++] = f->grant_checks;
	if (take && (int)res == f->refuse)
		return -EAGAIN;
	if (res == S31_CAL_RADIO_GRANT) {
		CHECK(f->local != take);
		f->local = take;
		return 0;
	}
	return s31_prepared_move(&f->j, res, take);
}

static int take(void *ctx, enum s31_cal_resource res)
{
	return move(ctx, res, true);
}

static int drop(void *ctx, enum s31_cal_resource res)
{
	return move(ctx, res, false);
}

static int verify(void *ctx)
{
	struct fixture *f = ctx;

	return f->j.verified == ARRAY_SIZE(s31_prepared_steps) &&
	       f->j.attempted == f->j.verified && check(&f->j) &&
	       !memcmp(f->actual, held, sizeof(held));
}

static int quiet(void *ctx)
{
	struct fixture *f = ctx;

	f->quiet_checks++;
	return check(&f->j) ? f->quiet_result : -EIO;
}

static int idle(void *ctx)
{
	struct fixture *f = ctx;

	if (f->writes && f->bad_final)
		f->actual[S31_PREP_CLK0] ^= BIT(31);
	if (f->writes && f->lose_final)
		f->reservation = 0;
	return !f->local && !memcmp(f->actual, baseline, sizeof(baseline));
}

static __u64 now_ms(void *ctx)
{
	struct fixture *f = ctx;

	return f->now;
}

static int arm(void *ctx, __u64 generation, __u64 deadline)
{
	struct fixture *f = ctx;

	f->arms++;
	f->generation = generation;
	f->due = deadline;
	if (f->lose_arm)
		f->reservation = 0;
	return f->arm_error;
}

static void init(struct fixture *f)
{
	memset(f, 0, sizeof(*f));
	memcpy(f->actual, baseline, sizeof(baseline));
	memcpy(f->j.expected, baseline, sizeof(baseline));
	f->j.write = write_word;
	f->j.check = check;
	f->reservation = 1;
	f->quiet_result = 1;
	f->refuse = -1;
	f->now = 150;
	f->r.journal = &f->j;
	f->r.ops = (struct s31_runtime_ops) {
		.resource = { .ctx = f, .take = take, .drop = drop,
			      .verify = verify, .quiet = quiet },
		.grant = grant, .idle = idle, .now_ms = now_ms, .arm = arm,
	};
}

static int cycle(struct fixture *f)
{
	int ret = s31_runtime_start(&f->r, S31_RUNTIME_DWELL_MS);

	if (ret)
		return ret;
	return s31_runtime_expire(&f->r, f->generation, f->due);
}

static void pinned(struct fixture *f)
{
	unsigned int writes = f->writes, checks = f->grant_checks;

	CHECK(f->r.session.lease.phase == S31_CAL_QUARANTINED);
	CHECK(s31_runtime_start(&f->r, S31_RUNTIME_DWELL_MS) == -EIO);
	CHECK(s31_runtime_verify(&f->r) == -EIO);
	CHECK(s31_runtime_expire(&f->r, f->generation, f->due) == -EIO);
	CHECK(s31_runtime_detach(&f->r) == -EIO);
	CHECK(f->writes == writes && f->grant_checks == checks);
}

/* Only this short-lived request frame goes away on requester exit. */
static void request_hold(struct s31_runtime *owner)
{
	CHECK(!s31_runtime_start(owner, S31_RUNTIME_DWELL_MS));
	CHECK(owner->session.handle.owner == &owner->session);
}

static void lifecycle(void)
{
	struct fixture f;
	__u64 old;

	init(&f);
	request_hold(&f.r);
	CHECK(f.due == 1150 && f.arms == 1 && f.writes == 18);
	CHECK(s31_runtime_start(&f.r, S31_RUNTIME_DWELL_MS) == -EBUSY);
	CHECK(!s31_runtime_verify(&f.r));
	CHECK(!s31_runtime_verify(&f.r));
	CHECK(s31_runtime_expire(&f.r, f.generation, f.due - 1) == -EAGAIN);
	CHECK(f.writes == 18 && f.arms == 1 && f.r.deadline_ms == f.due);
	CHECK(!s31_runtime_expire(&f.r, f.generation, f.due + 75));
	CHECK(f.r.serviced_ms - f.r.started_ms == 1075);
	CHECK(f.writes == 35 && f.pulses == 1 && f.quiet_checks == 1);
	CHECK(!memcmp(f.actual, baseline, sizeof(baseline)));
	old = f.generation;
	CHECK(s31_runtime_expire(&f.r, old, f.due + 76) == -ESTALE);
	f.moves = 0;
	f.now = 2000;
	CHECK(!s31_runtime_start(&f.r, S31_RUNTIME_DWELL_MS));
	CHECK(old != f.generation);
	CHECK(s31_runtime_expire(&f.r, old, f.due) == -ESTALE);
	CHECK(f.writes == 53 && f.r.session.lease.phase == S31_CAL_PREPARED);
	CHECK(!s31_runtime_expire(&f.r, f.generation, f.due));
	CHECK(!s31_runtime_detach(&f.r));
	CHECK(s31_runtime_start(&f.r, S31_RUNTIME_DWELL_MS) == -ENODEV);
	CHECK(s31_runtime_expire(&f.r, f.generation, f.due) == -ESTALE);
	CHECK(f.writes == 70 && f.pulses == 2);
}

static void grant_boundaries(void)
{
	struct fixture trace, f;
	unsigned int i, post;
	static const int absent[] = { 0, -EIO, 2 };

	for (i = 0; i < ARRAY_SIZE(absent); i++) {
		init(&f);
		f.reservation = absent[i];
		CHECK(s31_runtime_start(&f.r, S31_RUNTIME_DWELL_MS) == -EAGAIN);
		CHECK(!f.writes && !f.moves && !f.arms && !f.pulses);
		CHECK(!s31_runtime_detach(&f.r));
	}
	init(&f);
	f.r.ops.grant = NULL;
	CHECK(s31_runtime_start(&f.r, S31_RUNTIME_DWELL_MS) == -EINVAL);
	CHECK(!f.moves && !f.writes && !f.arms);
	init(&trace);
	CHECK(!cycle(&trace));
	CHECK(trace.moves == ARRAY_SIZE(trace.before));
	for (i = 0; i < trace.moves; i++) {
		for (post = 0; post <= 1; post++) {
			init(&f);
			f.lose_at = trace.before[i] + post;
			if (!i && !post) {
				CHECK(cycle(&f) == -EAGAIN);
				CHECK(!f.writes && !f.moves && !f.arms);
				CHECK(!s31_runtime_detach(&f.r));
				continue;
			}
			CHECK(cycle(&f) == -EIO);
			CHECK(f.moves == i + post);
			CHECK(f.r.session.lease.prefix ==
			      (i < S31_CAL_RESOURCE_COUNT ? i + 1 :
			       trace.moves - i));
			pinned(&f);
		}
	}
}

static void journal_faults(void)
{
	struct fixture f;
	unsigned int i, drift, index;
	bool take;

	for (i = 1; i <= 35; i++) {
		take = i <= 18;
		index = take ? i - 1 : 36 - i;
		if (!take && index <= 5)
			index--;	/* Reverse skips reset at index 5. */
		for (drift = 0; drift <= 1; drift++) {
			init(&f);
			if (drift)
				f.drift_write = i;
			else
				f.fail_write = i;
			CHECK(cycle(&f) == -EIO);
			CHECK(f.writes == i);
			CHECK(f.j.attempted == index + take);
			CHECK(f.j.verified == index + !take);
			CHECK(f.r.session.lease.prefix ==
			      s31_prepared_steps[index].resource + 1U);
			pinned(&f);
		}
	}
}

static void release_faults(void)
{
	struct fixture f;
	int i;

	for (i = -1; i <= 0; i++) {
		init(&f);
		f.quiet_result = i;
		CHECK(cycle(&f) == -EIO);
		CHECK(f.writes == 18 && f.quiet_checks == 1);
		pinned(&f);
	}
	init(&f);
	f.bad_final = true;
	CHECK(cycle(&f) == -EIO);
	CHECK(f.writes == 35 && !f.local && !f.j.verified);
	pinned(&f);

	init(&f);
	f.lose_final = true;
	CHECK(cycle(&f) == -EIO);
	pinned(&f);

	init(&f);
	f.refuse = S31_CAL_FE_GATES;
	CHECK(cycle(&f) == -EAGAIN);
	CHECK(f.writes == 17 && f.quiet_checks == 1 && !f.arms);
	CHECK(!s31_runtime_detach(&f.r));

	init(&f);
	f.refuse = S31_CAL_FE_GATES;
	f.quiet_result = 0;
	CHECK(cycle(&f) == -EIO);
	CHECK(f.writes == 9);
	pinned(&f);

	init(&f);
	CHECK(!s31_runtime_start(&f.r, S31_RUNTIME_DWELL_MS));
	f.reservation = 0;
	CHECK(s31_runtime_verify(&f.r) == -EIO);
	pinned(&f);

	init(&f);
	CHECK(!s31_runtime_start(&f.r, S31_RUNTIME_DWELL_MS));
	CHECK(s31_runtime_detach(&f.r) == -EIO);
	CHECK(f.writes == 18 && f.local);
	pinned(&f);

	init(&f);
	request_hold(&f.r);
	CHECK(s31_prepared_session_owner_lost(&f.r.session) == -EIO);
	CHECK(f.writes == 18 && f.local);
	pinned(&f);

	init(&f);
	request_hold(&f.r);
	f.actual[S31_PREP_CLK1] ^= BIT(31);
	CHECK(s31_runtime_expire(&f.r, f.generation, f.due) == -EIO);
	CHECK(f.writes == 18 && !f.quiet_checks);
	pinned(&f);

	init(&f);
	f.arm_error = -EIO;
	CHECK(s31_runtime_start(&f.r, S31_RUNTIME_DWELL_MS) == -EIO);
	pinned(&f);

	init(&f);
	f.lose_arm = true;
	CHECK(s31_runtime_start(&f.r, S31_RUNTIME_DWELL_MS) == -EIO);
	CHECK(f.arms == 1 && f.writes == 18);
	pinned(&f);

	init(&f);
	request_hold(&f.r);
	CHECK(s31_runtime_expire(&f.r, f.generation, f.now - 1) == -EIO);
	CHECK(f.writes == 18);
	pinned(&f);

	init(&f);
	request_hold(&f.r);
	CHECK(s31_runtime_expire(&f.r, f.generation, f.due - 1) == -EAGAIN);
	CHECK(s31_runtime_expire(&f.r, f.generation, f.due - 2) == -EIO);
	CHECK(f.writes == 18);
	pinned(&f);

	init(&f);
	f.now = ~(__u64)0 - 999;
	CHECK(s31_runtime_start(&f.r, S31_RUNTIME_DWELL_MS) == -EIO);
	CHECK(!f.arms);
	pinned(&f);

	init(&f);
	f.actual[S31_PREP_CLK1] = 1;
	CHECK(s31_runtime_start(&f.r, S31_RUNTIME_DWELL_MS) == -EAGAIN);
	CHECK(!f.moves && !f.writes && !f.arms);
	CHECK(s31_runtime_detach(&f.r) == -EIO);
	pinned(&f);
}

static void pbus_dwell(void)
{
	struct fixture f;

	init(&f);
	CHECK(s31_runtime_start(&f.r, 0) == -EINVAL);
	CHECK(s31_runtime_start(&f.r, 1499) == -EINVAL);
	CHECK(s31_runtime_start(&f.r, 1501) == -EINVAL);
	CHECK(!f.writes && !f.moves && !f.arms);
	CHECK(!s31_runtime_start(&f.r, S31_RUNTIME_PBUS_DWELL_MS));
	CHECK(f.due == 1650 && f.arms == 1 && f.writes == 18);
	CHECK(s31_runtime_start(&f.r, S31_RUNTIME_PBUS_DWELL_MS) == -EBUSY);
	CHECK(s31_runtime_expire(&f.r, f.generation, f.due - 1) == -EAGAIN);
	CHECK(f.writes == 18 && f.arms == 1 && f.r.deadline_ms == f.due);
	CHECK(!s31_runtime_expire(&f.r, f.generation, f.due));
	CHECK(f.writes == 35 && !memcmp(f.actual, baseline, sizeof(baseline)));
	CHECK(!s31_runtime_detach(&f.r));

	init(&f);
	f.now = ~(__u64)0 - 1499;
	CHECK(s31_runtime_start(&f.r, S31_RUNTIME_PBUS_DWELL_MS) == -EIO);
	CHECK(!f.arms);
	pinned(&f);
	puts("PASS: fixed PBUS dwell, rejection, expiry and overflow");
}

static void pbus_group_dwell(void)
{
	struct fixture f;

	init(&f);
	CHECK(s31_runtime_start(&f.r, 1799) == -EINVAL);
	CHECK(s31_runtime_start(&f.r, 1801) == -EINVAL);
	CHECK(!f.writes && !f.moves && !f.arms);
	CHECK(!s31_runtime_start(&f.r, S31_RUNTIME_PBUS_GROUP_DWELL_MS));
	CHECK(f.due == 1950 && f.arms == 1 && f.writes == 18);
	CHECK(s31_runtime_start(&f.r, S31_RUNTIME_PBUS_GROUP_DWELL_MS) == -EBUSY);
	CHECK(s31_runtime_expire(&f.r, f.generation, f.due - 1) == -EAGAIN);
	CHECK(f.writes == 18 && f.arms == 1 && f.r.deadline_ms == f.due);
	CHECK(!s31_runtime_expire(&f.r, f.generation, f.due));
	CHECK(f.writes == 35 && !memcmp(f.actual, baseline, sizeof(baseline)));
	CHECK(!s31_runtime_detach(&f.r));
	init(&f);
	f.now = ~(__u64)0 - 1799;
	CHECK(s31_runtime_start(&f.r, S31_RUNTIME_PBUS_GROUP_DWELL_MS) == -EIO);
	CHECK(!f.arms);
	pinned(&f);
	puts("PASS: fixed PBUS group dwell, expiry and overflow");
}

static void sw_timing_dwell(void)
{
	struct fixture f;

	init(&f);
	CHECK(s31_runtime_start(&f.r, 2299) == -EINVAL);
	CHECK(s31_runtime_start(&f.r, 2301) == -EINVAL);
	CHECK(!f.writes && !f.moves && !f.arms);
	CHECK(!s31_runtime_start(&f.r, S31_RUNTIME_SW_TIMING_DWELL_MS));
	CHECK(f.due == 2450 && f.arms == 1 && f.writes == 18);
	CHECK(s31_runtime_start(&f.r, S31_RUNTIME_SW_TIMING_DWELL_MS) == -EBUSY);
	CHECK(s31_runtime_expire(&f.r, f.generation, f.due - 1) == -EAGAIN);
	CHECK(f.writes == 18 && f.arms == 1 && f.r.deadline_ms == f.due);
	CHECK(!s31_runtime_expire(&f.r, f.generation, f.due));
	CHECK(f.writes == 35 && !memcmp(f.actual, baseline, sizeof(baseline)));
	CHECK(!s31_runtime_detach(&f.r));
	init(&f);
	f.now = ~(__u64)0 - 2299;
	CHECK(s31_runtime_start(&f.r, S31_RUNTIME_SW_TIMING_DWELL_MS) == -EIO);
	CHECK(!f.arms);
	pinned(&f);
	puts("PASS: fixed REGI2C SW timing dwell, expiry and overflow");
}

int main(void)
{
	pbus_dwell();
	pbus_group_dwell();
	sw_timing_dwell();
	lifecycle();
	grant_boundaries();
	journal_faults();
	release_faults();
	puts("PASS: PREPARED runtime lifecycle, 28 grant boundaries, 70 journal faults");
	return 0;
}
