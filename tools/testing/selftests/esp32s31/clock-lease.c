// SPDX-License-Identifier: GPL-2.0-only
/* Host-only fault injection. Register identities index ordinary RAM. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../../../drivers/soc/esp32s31-wifi-clock-lease.h"

#define CHECK(expr) do {							\
	if (!(expr)) {								\
		fprintf(stderr, "%s:%d: %s\n", __func__, __LINE__, #expr);	\
		exit(1);							\
	}									\
} while (0)

static const __u32 initial[] = { 0x4103a581, 0x18014321 };
static const struct s31_icg_request policy[] = {
	{ S31_ICG_SYSCON, S31_ICG_SYS_BITS },
	{ S31_ICG_LPCON, S31_ICG_LP_BITS },
};

struct bank {
	struct s31_icg_lease lease;
	struct s31_icg_io io;
	const void *grant;
	__u32 word[S31_ICG_COUNT];
	unsigned int trace[8];
	unsigned int reads, writes, bad_read, bad_write, drop, collateral;
};

static int owned(void *ctx, const void *owner)
{
	struct bank *b = ctx;

	return owner == b->grant;
}

static int read_word(void *ctx, unsigned int reg, __u32 *value)
{
	struct bank *b = ctx;

	CHECK(reg < S31_ICG_COUNT);
	if (++b->reads == b->bad_read)
		return -EIO;
	*value = b->word[reg];
	return 0;
}

static int update(void *ctx, unsigned int reg, __u32 mask, __u32 value)
{
	struct bank *b = ctx;
	const __u32 allowed[] = { 0x64646400, 0x66660000 };

	CHECK(reg < S31_ICG_COUNT && b->writes < 8);
	CHECK(mask && !(mask & ~allowed[reg]) && !(mask & ~b->lease.added[reg]));
	CHECK(!(mask & b->lease.baseline[reg]) && !(value & ~mask));
	b->trace[b->writes++] = reg;
	if (b->writes == b->bad_write) {
		/* Apply just the lowest requested bit before reporting failure. */
		mask &= 0U - mask;
		b->word[reg] = (b->word[reg] & ~mask) | (value & mask);
		return -EIO;
	}
	if (b->writes != b->drop)
		b->word[reg] = (b->word[reg] & ~mask) | value;
	if (b->writes == b->collateral)
		b->word[S31_ICG_SYSCON] ^= 1;
	return 0;
}

static void init(struct bank *b)
{
	memset(b, 0, sizeof(*b));
	memcpy(b->word, initial, sizeof(initial));
	b->grant = b;
	b->io = (struct s31_icg_io){ b, owned, read_word, update };
}

static int acquire(struct bank *b)
{
	return s31_icg_acquire(&b->lease, &b->io, b, initial, policy, 2);
}

static void restored(const struct bank *b)
{
	CHECK(b->lease.state == S31_ICG_IDLE && !b->lease.owner);
	CHECK(!memcmp(b->word, initial, sizeof(initial)));
}

static void reverse(const struct bank *b)
{
	const unsigned int order[] = { 0, 1, 1, 0 };

	CHECK(b->writes == 4 && !memcmp(order, b->trace, sizeof(order)));
}

static void success(void)
{
	struct bank b;

	init(&b);
	CHECK(!acquire(&b));
	CHECK(b.word[0] == (initial[0] | 0x64606000));
	CHECK(b.word[1] == (initial[1] | 0x66660000));
	CHECK(s31_icg_acquire(&b.lease, &b.io, initial, initial, policy, 2) == -EBUSY);
	CHECK(s31_icg_release(&b.lease, initial) == -EPERM && b.writes == 2);
	CHECK(!s31_icg_release(&b.lease, &b));
	restored(&b);
	reverse(&b);
	CHECK(!acquire(&b) && !s31_icg_release(&b.lease, &b));

	init(&b);
	b.word[0] |= S31_ICG_SYS_BITS;
	b.word[1] |= S31_ICG_LP_BITS;
	CHECK(!s31_icg_acquire(&b.lease, &b.io, &b, b.word, policy, 2));
	CHECK(!s31_icg_release(&b.lease, &b) && !b.writes);
}

static void calibration(void)
{
	const struct s31_icg_request cal[] = {
		{ S31_ICG_SYSCON, S31_ICG_SYS_BITS | S31_ICG_CAL_BITS },
		{ S31_ICG_LPCON, S31_ICG_LP_BITS },
	};
	struct bank b;

	init(&b);
	CHECK(!s31_icg_acquire(&b.lease, &b.io, &b, initial, cal, 2));
	CHECK(b.word[0] == (initial[0] | 0x64646400));
	CHECK(b.word[1] == (initial[1] | 0x66660000));
	CHECK(!s31_icg_release(&b.lease, &b));
	restored(&b);
	reverse(&b);

	init(&b);
	b.bad_write = 2;
	CHECK(s31_icg_acquire(&b.lease, &b.io, &b, initial, cal, 2) == -EIO);
	restored(&b);
	reverse(&b);
}

static void reject(void)
{
	struct bank b;
	struct s31_icg_request req[] = { policy[0], policy[0] };

	init(&b);
	CHECK(s31_icg_acquire(&b.lease, &b.io, &b, initial, req, 2) == -EINVAL);
	/* BT MODEM state is outside the calibration lease. */
	req[1] = (struct s31_icg_request){ S31_ICG_SYSCON, 1U << 17 };
	CHECK(s31_icg_acquire(&b.lease, &b.io, &b, initial, req, 2) == -EINVAL);
	req[1].reg = S31_ICG_COUNT;
	CHECK(s31_icg_acquire(&b.lease, &b.io, &b, initial, req, 2) == -EINVAL);
	CHECK(!b.reads && !b.writes);
	b.word[1] ^= 1;
	CHECK(acquire(&b) == -ESTALE && !b.writes && b.lease.state == S31_ICG_IDLE);
}

static void rollback(void)
{
	struct bank b;
	unsigned int i, reads;

	init(&b);
	CHECK(!acquire(&b));
	reads = b.reads;
	for (i = 1; i <= reads; i++) {
		init(&b);
		b.bad_read = i;
		CHECK(acquire(&b) == -EIO);
		restored(&b);
	}
	init(&b);
	b.bad_write = 2;
	CHECK(acquire(&b) == -EIO && b.lease.cause == -EIO);
	reverse(&b);
	restored(&b);
	init(&b);
	b.drop = 2;
	CHECK(acquire(&b) == -EIO);
	reverse(&b);
	restored(&b);
}

static void faults(void)
{
	struct bank b;

	init(&b);
	CHECK(!acquire(&b));
	b.grant = NULL;
	CHECK(s31_icg_release(&b.lease, &b) == -ESTALE && b.writes == 2);
	CHECK(b.lease.state == S31_ICG_FAULT && b.lease.added[0] && b.lease.added[1]);

	init(&b);
	b.drop = 2;
	b.bad_write = 3;
	CHECK(acquire(&b) == -EIO && b.lease.state == S31_ICG_FAULT);
	reverse(&b);
	CHECK(b.lease.owner == &b && b.lease.added[1] && !b.lease.added[0]);
	CHECK(acquire(&b) == -EIO && s31_icg_release(&b.lease, &b) == -EIO);

	init(&b);
	CHECK(!acquire(&b));
	b.drop = 3;
	CHECK(s31_icg_release(&b.lease, &b) == -EIO);
	CHECK(b.lease.state == S31_ICG_FAULT && b.lease.added[1]);
	CHECK(b.word[0] == initial[0] && b.word[1] != initial[1]);

	init(&b);
	b.collateral = 2;
	CHECK(acquire(&b) == -EIO);
	reverse(&b);
	CHECK(b.lease.state == S31_ICG_FAULT);
	CHECK(b.word[0] == (initial[0] ^ 1) && b.word[1] == initial[1]);

	init(&b);
	CHECK(!acquire(&b));
	b.word[1] ^= 1;
	CHECK(s31_icg_release(&b.lease, &b) == -EIO && b.writes == 3);
	CHECK(b.lease.state == S31_ICG_FAULT && b.lease.added[1]);
}

int main(void)
{
	success();
	calibration();
	reject();
	rollback();
	faults();
	puts("PASS: offline S31 ICG lease");
	return 0;
}
