// SPDX-License-Identifier: GPL-2.0-only
/* Fault-injection test of the exact boot-prepared stage table. */
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BIT(n) (1U << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#include "../../../../drivers/soc/esp32s31-wifi-prepared.h"

#define CHECK(x) do {						\
	if (!(x)) {						\
		fprintf(stderr, "%s:%d: %s\n", __func__, __LINE__, #x); \
		exit(1);						\
	}							\
} while (0)

struct fixture {
	struct s31_prepared_journal j;
	struct s31_prepared_session session;
	__u32 actual[S31_PREP_WORDS];
	unsigned int writes, resets, fail_write, drift_write;
};

static const __u32 baseline[S31_PREP_WORDS] = {
	[S31_PREP_PLL] = 0x25, [S31_PREP_CLK0] = 0x00201002
};

static int check(struct s31_prepared_journal *j)
{
	struct fixture *f = (struct fixture *)j;

	return !memcmp(f->actual, j->expected, sizeof(f->actual));
}

static int write_word(struct s31_prepared_journal *j,
		      const struct s31_prepared_step *s, __u32 value)
{
	struct fixture *f = (struct fixture *)j;

	CHECK(j->attempted != j->verified);
	f->writes++;
	if (s->word == S31_PREP_RESET) {
		CHECK(value == S31_WIFI_BB_RESET);
		CHECK(f->actual[S31_PREP_RESET] == 0);
		CHECK(f->actual[S31_PREP_CLK1] == S31_WIFI_APB);
		f->resets++;
	} else {
		f->actual[s->word] = value;
	}
	if (f->writes == f->drift_write)
		f->actual[S31_PREP_CLK0] ^= BIT(31);
	return f->writes == f->fail_write ? -EIO : 0;
}

static void init(struct fixture *f)
{
	memset(f, 0, sizeof(*f));
	memcpy(f->actual, baseline, sizeof(baseline));
	memcpy(f->j.expected, baseline, sizeof(baseline));
	f->j.check = check;
	f->j.write = write_word;
}

static int take_all(struct fixture *f)
{
	unsigned int i;
	int ret;

	for (i = 0; i < S31_CAL_RESOURCE_COUNT; i++) {
		ret = s31_prepared_move(&f->j, i, true);
		if (ret)
			return ret;
	}
	return 0;
}

static int drop_all(struct fixture *f)
{
	unsigned int i;
	int ret;

	for (i = S31_CAL_RESOURCE_COUNT; i; i--) {
		ret = s31_prepared_move(&f->j, i - 1, false);
		if (ret)
			return ret;
	}
	return 0;
}

static int take(void *ctx, enum s31_cal_resource resource)
{
	struct fixture *f = ctx;

	return s31_prepared_move(&f->j, resource, true);
}

static int drop(void *ctx, enum s31_cal_resource resource)
{
	struct fixture *f = ctx;

	return s31_prepared_move(&f->j, resource, false);
}

static int verify(void *ctx)
{
	struct fixture *f = ctx;

	return f->j.verified == ARRAY_SIZE(s31_prepared_steps) &&
	       f->j.attempted == f->j.verified && check(&f->j);
}

static int start(struct fixture *f)
{
	const struct s31_cal_ops ops = {
		.ctx = f, .take = take, .drop = drop,
		.verify = verify, .quiet = verify,
	};

	return s31_prepared_session_start(&f->session, &ops);
}

static void session_fault(struct fixture *f)
{
	unsigned int writes = f->writes;

	CHECK(f->session.lease.phase == S31_CAL_QUARANTINED);
	CHECK(s31_prepared_session_busy(&f->session));
	CHECK(!s31_prepared_session_disposable(&f->session, &f->j, false));
	CHECK(start(f) == -EIO);
	CHECK(s31_prepared_session_verify(&f->session) == -EIO);
	CHECK(s31_prepared_session_stop(&f->session) == -EIO);
	CHECK(s31_prepared_session_owner_lost(&f->session) == -EIO);
	CHECK(f->writes == writes);
}

static void session_lifecycle(unsigned int total)
{
	struct fixture f;
	struct s31_cal_handle old;
	unsigned int i, writes;

	init(&f);
	CHECK(!s31_prepared_session_busy(&f.session));
	CHECK(s31_prepared_session_disposable(&f.session, &f.j, false));
	CHECK(!s31_prepared_session_disposable(&f.session, &f.j, true));
	f.j.attempted = 1;
	CHECK(!s31_prepared_session_disposable(&f.session, &f.j, false));
	f.j.attempted = 0;
	CHECK(s31_prepared_session_stop(&f.session) == -ESTALE);
	CHECK(!s31_prepared_session_owner_lost(&f.session));
	CHECK(!start(&f));
	old = f.session.handle;
	writes = f.writes;
	CHECK(s31_prepared_session_busy(&f.session));
	CHECK(!s31_prepared_session_disposable(&f.session, &f.j, true));
	CHECK(start(&f) == -EBUSY);
	/* Simulate two independent user observations, no owner transfer. */
	CHECK(!s31_prepared_session_verify(&f.session));
	CHECK(!s31_prepared_session_verify(&f.session));
	CHECK(f.session.handle.owner == &f.session && f.writes == writes);
	CHECK(f.actual[S31_PREP_CLK0] == 0x10201002);
	CHECK(f.actual[S31_PREP_CLK1] == 0x003be5ff);
	CHECK(!s31_prepared_session_stop(&f.session));
	CHECK(!s31_prepared_session_busy(&f.session));
	CHECK(s31_prepared_session_disposable(&f.session, &f.j, false));
	CHECK(!memcmp(f.actual, baseline, sizeof(baseline)));
	CHECK(f.resets == 1 && f.writes == total);
	CHECK(s31_prepared_session_stop(&f.session) == -ESTALE);
	CHECK(!start(&f));
	CHECK(s31_cal_check(&f.session.lease, old) == -ESTALE);
	CHECK(s31_prepared_session_owner_lost(&f.session) == -EIO);
	session_fault(&f);

	init(&f);
	CHECK(!start(&f));
	f.actual[S31_PREP_CLK0] ^= BIT(31);
	CHECK(s31_prepared_session_stop(&f.session) == -EIO);
	session_fault(&f);

	for (i = 1; i <= total; i++) {
		init(&f);
		f.fail_write = i;
		CHECK(start(&f) || s31_prepared_session_stop(&f.session));
		CHECK(f.writes == i && f.j.attempted != f.j.verified);
		session_fault(&f);

		init(&f);
		f.drift_write = i;
		CHECK(start(&f) || s31_prepared_session_stop(&f.session));
		CHECK(f.writes == i && f.j.attempted != f.j.verified);
		session_fault(&f);
	}
	printf("PASS: PREPARED-only session lifecycle + %u injected faults\n",
	       2 * total);
}

int main(void)
{
	struct fixture f;
	unsigned int i, writes, total;

	init(&f);
	CHECK(!take_all(&f));
	CHECK(f.j.verified == ARRAY_SIZE(s31_prepared_steps));
	CHECK(f.actual[S31_PREP_SYS] == 0x64646400);
	CHECK(f.actual[S31_PREP_LP] == 0x66660000);
	CHECK(f.actual[S31_PREP_SELECT] == 0x80000000);
	CHECK(f.actual[S31_PREP_PLL] == 0x3d);
	CHECK(f.actual[S31_PREP_CLK0] == 0x10201002);
	CHECK(f.actual[S31_PREP_CLK1] == 0x003be5ff);
	CHECK(f.resets == 1);
	CHECK(!drop_all(&f));
	CHECK(!memcmp(f.actual, baseline, sizeof(baseline)));
	CHECK(!f.j.verified && !f.j.attempted && f.resets == 1);
	total = f.writes;
	CHECK(total == 2 * ARRAY_SIZE(s31_prepared_steps) - 1);

	for (i = 1; i <= total; i++) {
		init(&f);
		f.fail_write = i;
		CHECK(take_all(&f) || drop_all(&f));
		CHECK(f.writes == i && f.j.attempted != f.j.verified);
		writes = f.writes;
		CHECK(take_all(&f) == -EIO && drop_all(&f) == -EIO);
		CHECK(f.writes == writes);

		init(&f);
		f.drift_write = i;
		CHECK(take_all(&f) || drop_all(&f));
		CHECK(f.writes == i && f.j.attempted != f.j.verified);
		writes = f.writes;
		CHECK(take_all(&f) == -EIO && drop_all(&f) == -EIO);
		CHECK(f.writes == writes);
	}
	printf("PASS: prepared journal %u write failures + %u drift failures\n",
	       total, total);
	session_lifecycle(total);
	return 0;
}
