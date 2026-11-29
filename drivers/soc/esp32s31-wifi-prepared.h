/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ESP32S31_WIFI_PREPARED_H
#define ESP32S31_WIFI_PREPARED_H

#include "esp32s31-wifi-cal-lease.h"
#include "esp32s31-wifi-clock-lease.h"

/* A private, synchronous journal. Only a completely checked step may drop. */
enum s31_prepared_word {
	S31_PREP_SYS, S31_PREP_LP, S31_PREP_SELECT, S31_PREP_PLL,
	S31_PREP_CLK1, S31_PREP_RESET, S31_PREP_CLK0, S31_PREP_WORDS
};

struct s31_prepared_step {
	enum s31_cal_resource resource;
	enum s31_prepared_word word;
	__u32 mask;
};

#define S31_PMU_CFG_ACTIVE	BIT(31)
#define S31_MODEM_PLL_MASK	(BIT(3) | BIT(4))
#define S31_WIFI_APB		BIT(10)
#define S31_WIFI_BB_MAIN	0x17b
#define S31_WIFI_BB44		BIT(2)
#define S31_WIFI_BB80X1		BIT(7)
#define S31_WIFI_BB_RESET	BIT(8)
#define S31_CAL_BT_BB		BIT(17)
#define S31_CAL_BT_APB		BIT(16)
#define S31_CAL_SEC_APB		BIT(28)

/* Each row is one qualified operation, in physical acquisition order. */
static const struct s31_prepared_step s31_prepared_steps[] = {
	{ S31_CAL_ICG_MAPS, S31_PREP_SYS, S31_ICG_SYS_BITS | S31_ICG_CAL_BITS },
	{ S31_CAL_ICG_MAPS, S31_PREP_LP, S31_ICG_LP_BITS },
	{ S31_CAL_ACTIVE_SELECTOR, S31_PREP_SELECT, S31_PMU_CFG_ACTIVE },
	{ S31_CAL_MODEM_PLL, S31_PREP_PLL, S31_MODEM_PLL_MASK },
	{ S31_CAL_WIFI_APB_BB, S31_PREP_CLK1, S31_WIFI_APB },
	{ S31_CAL_WIFI_APB_BB, S31_PREP_RESET, S31_WIFI_BB_RESET },
	{ S31_CAL_WIFI_APB_BB, S31_PREP_CLK1, S31_WIFI_BB_MAIN },
	{ S31_CAL_WIFI_APB_BB, S31_PREP_CLK1, S31_WIFI_BB44 },
	{ S31_CAL_WIFI_APB_BB, S31_PREP_CLK1, S31_WIFI_BB80X1 },
	{ S31_CAL_FE_GATES, S31_PREP_CLK1, BIT(15) },
	{ S31_CAL_FE_GATES, S31_PREP_CLK1, BIT(13) },
	{ S31_CAL_FE_GATES, S31_PREP_CLK1, BIT(14) },
	{ S31_CAL_FE_GATES, S31_PREP_CLK1, BIT(21) },
	{ S31_CAL_FE_GATES, S31_PREP_CLK1, BIT(19) },
	{ S31_CAL_FE_GATES, S31_PREP_CLK1, BIT(20) },
	{ S31_CAL_SHARED_CLOCKS, S31_PREP_CLK1, S31_CAL_BT_BB },
	{ S31_CAL_SHARED_CLOCKS, S31_PREP_CLK1, S31_CAL_BT_APB },
	{ S31_CAL_SHARED_CLOCKS, S31_PREP_CLK0, S31_CAL_SEC_APB },
};

struct s31_prepared_journal {
	unsigned int verified, attempted;
	__u32 expected[S31_PREP_WORDS];
	__u32 prior[ARRAY_SIZE(s31_prepared_steps)];
	int (*check)(struct s31_prepared_journal *j);
	int (*write)(struct s31_prepared_journal *j,
		     const struct s31_prepared_step *step, __u32 value);
};

static inline int s31_prepared_move(struct s31_prepared_journal *j,
				    enum s31_cal_resource resource, bool take)
{
	unsigned int i;
	const struct s31_prepared_step *s;
	__u32 value;

	if (!j->check(j) || j->attempted != j->verified)
		return -EIO;
	while (take ? j->verified < ARRAY_SIZE(s31_prepared_steps) : j->verified > 0) {
		i = take ? j->verified : j->verified - 1;
		s = &s31_prepared_steps[i];
		if (s->resource != resource)
			break;
		if (take) {
			j->prior[i] = j->expected[s->word];
			value = j->prior[i] | s->mask;
		} else {
			value = j->prior[i];
		}
		j->attempted = take ? i + 1 : i;
		/* The reset helper pulses and restores. Never replay it on drop. */
		if (s->word != S31_PREP_RESET)
			j->expected[s->word] = value;
		if ((take || s->word != S31_PREP_RESET) && j->write(j, s, value))
			return -EIO;
		if (!j->check(j))
			return -EIO;
		j->verified = j->attempted;
	}
	return 0;
}

/*
 * PREPARED-only session. The caller serializes access and must keep this
 * object, the ops context and all hardware claims alive through quarantine.
 * No userspace owner token, vendor activation or call ticket is exposed.
 * In particular, this wrapper is not itself a hardware ownership grant.
 */
struct s31_prepared_session {
	struct s31_cal_lease lease;
	struct s31_cal_handle handle;
};

static inline bool s31_prepared_session_busy(const struct s31_prepared_session *s)
{
	return s->lease.phase != S31_CAL_IDLE || s->lease.prefix;
}

/* No claim disposal after uncertain or incomplete restoration. */
static inline bool
s31_prepared_session_disposable(const struct s31_prepared_session *s,
				const struct s31_prepared_journal *j, bool granted)
{
	return !s31_prepared_session_busy(s) && !s->handle.owner &&
	       !j->attempted && !j->verified && !granted;
}

static inline int s31_prepared_session_verify(struct s31_prepared_session *s)
{
	struct s31_cal_lease *l = &s->lease;
	int ret = s31_cal_check(l, s->handle);

	if (ret)
		return ret;
	if (l->phase != S31_CAL_PREPARED ||
	    l->prefix != S31_CAL_RESOURCE_COUNT ||
	    l->last_call || l->in_flight || l->ops.verify(l->ops.ctx) != 1)
		return s31_cal_fault(l);
	return 0;
}

static inline int s31_prepared_session_start(struct s31_prepared_session *s,
					     const struct s31_cal_ops *ops)
{
	int ret;

	ret = s31_cal_acquire(&s->lease, ops, s, &s->handle);
	if (ret)
		return ret;
	return s31_prepared_session_verify(s);
}

static inline int s31_prepared_session_stop(struct s31_prepared_session *s)
{
	int ret = s31_prepared_session_verify(s);

	if (ret)
		return ret;
	ret = s31_cal_release(&s->lease, s->handle);
	if (!ret)
		s->handle = (struct s31_cal_handle){ 0 };
	return ret;
}

static inline int s31_prepared_session_owner_lost(struct s31_prepared_session *s)
{
	if (!s31_prepared_session_busy(s))
		return 0;
	return s31_cal_fault(&s->lease);
}

#endif
