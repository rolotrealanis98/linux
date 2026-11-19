/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* Copyright 2026 Ryan Murray */

#ifndef __APPLE_DCP_EDR_H__
#define __APPLE_DCP_EDR_H__

#include <linux/bits.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/types.h>

/*
 * EDR headroom on a desktop 26.x panel, x1000: 1000 is SDR white at the
 * panel level.  A swap asks for brightness SDR white x H and scales the
 * picture by 1 / H (see dcp_edr_prepare()).
 */
#define DCP_EDR_UNITY		1000U
#define DCP_EDR_STEP_UP		1047U	/* x1000 per swap */

/*
 * A firmware 27 panel's ramp, from a macOS 27 DCP trace on the M5 Pro: the
 * headroom moves by a constant factor per unit of time, both ways.  Up it
 * stepped x1.0555 with each frame of a 24 Hz clip (41.7 ms), down x0.9893
 * with one swap per 120 Hz refresh (8.3 ms): 1.2 to 16 in 2.0 s either way,
 * e^1.2951 per second.  The rate is (e^(1.2951 / 10^6) - 1) x 2^32 per
 * microsecond.  macOS presented for the ramp only with no frame in between:
 * the tick is one refresh, and a frame holds the next tick off for the
 * holdoff, longer than a 24 Hz frame.
 */
#define DCP_EDR_RAMP_RATE_Q32	5563ULL
#define DCP_EDR_TICK_US		8333U
#define DCP_EDR_HOLDOFF_US	50000U

/*
 * The panel's potential headroom, the ADT backlight node's
 * EDRPotentialHeadroom (16.16), as a ceiling x1000.  macOS never gives the
 * panel more.  0: the panel has no EDR headroom (a value missing or not
 * above 1.0), so it gets no peak and the EDR path never runs for it.
 */
static inline u32 dcp_edr_ceiling(u32 fixed)
{
	u64 hm = ((u64)fixed * DCP_EDR_UNITY) >> 16;

	return hm > DCP_EDR_UNITY && hm <= U32_MAX ? hm : 0;
}

/* The headroom the panel has above @sdr nits: peak / sdr, up to @ceiling. */
static inline u32 dcp_edr_target(u32 peak, u32 sdr, u32 ceiling)
{
	u32 target = DCP_EDR_UNITY;

	if (sdr && peak > sdr)
		target = div_u64((u64)peak * DCP_EDR_UNITY, sdr);
	if (ceiling)
		target = clamp(target, DCP_EDR_UNITY, ceiling);
	return target;
}

/*
 * The headroom for the next swap: up one step per swap, down at once.  A
 * swap that lowers SDR white from @prev_sdr to @sdr while the headroom is
 * below its target raises the headroom just enough to hold the panel level,
 * as far as the target allows, and no further: the firmware eases the panel
 * level over several frames but applies the scale at once, so a level that
 * moved against the fade would show as a dip and a recovery.  Held, only the
 * scale moves and SDR content dims in the frame that asks for it.  A ramp
 * cut short continues once SDR white settles.
 */
static inline u32 dcp_edr_next(u32 cur, u32 target, u32 prev_sdr, u32 sdr)
{
	if (target < cur)
		return target;
	if (target == cur)
		return cur;
	if (sdr && prev_sdr > sdr)
		return min_t(u64, div_u64((u64)cur * prev_sdr + sdr / 2, sdr), target);
	return min_t(u64, div_u64((u64)cur * DCP_EDR_STEP_UP, DCP_EDR_UNITY) + 1,
		     target);
}

/* e^(rate x @us) in 32.32 fixed point, for @us up to 100 ms. */
static inline u64 dcp_edr_ramp_factor(u32 us)
{
	u64 x = DCP_EDR_RAMP_RATE_Q32 * min(us, 100000U);
	u64 x2 = mul_u64_u64_shr(x, x, 32);

	return (1ULL << 32) + x + x2 / 2 + mul_u64_u64_shr(x2, x, 32) / 6;
}

/*
 * The firmware 27 panel's headroom @us after the swap that gave it @cur:
 * dcp_edr_next() with the ramp in time rather than per swap.  This is the
 * way up only; the way down is dcp_edr_step()'s.  @cap is the headroom the
 * panel's peak leaves at @sdr; above it the headroom drops at once.  Each
 * call moves the headroom up by at least 0.001.
 */
static inline u32 dcp_edr_next_timed(u32 cur, u32 target, u32 cap, u32 prev_sdr,
				     u32 sdr, u32 us)
{
	u64 f = dcp_edr_ramp_factor(us);

	if (cur > cap)
		return cap;
	if (target > cur && sdr && prev_sdr > sdr)
		return min_t(u64, div_u64((u64)cur * prev_sdr + sdr / 2, sdr), target);
	if (target > cur)
		return clamp_t(u64, mul_u64_u64_shr(cur, f, 32), cur + 1, target);
	return cur;
}

/*
 * The way down, from a macOS 27 corebrightnessd trace: whatever the
 * distance (2.667 to 1.2, 2.667 to 1.0, 1.2 to 1.0) the headroom takes
 * exactly 2.0 s, and it falls by a constant factor per unit of time (the
 * way down in the DCP trace is geometric), so the curve is the exponential
 * interpolation from the value the ramp started at.  It is a function of the
 * time since the ramp started, not a sum of steps: the cadence of the swaps
 * does not matter, and a still frame, a late one or an early one land on
 * the same curve.
 */
#define DCP_EDR_DOWN_US		2000000U

struct dcp_edr_down {
	bool active;
	u32 from;	/* x1000, where the ramp started */
	u32 to;		/* x1000, the target it runs to */
	u64 t0_us;	/* when it started */
};

/* 2^(2^-j) in 32.32, for j = 1..24 */
static const u64 dcp_edr_exp2_tab[24] = {
	6074001000ULL, 5107605667ULL, 4683695048ULL, 4485121744ULL,
	4389014833ULL, 4341736423ULL, 4318288544ULL, 4306612134ULL,
	4300785774ULL, 4297875550ULL, 4296421177ULL, 4295694175ULL,
	4295330720ULL, 4295149004ULL, 4295058149ULL, 4295012722ULL,
	4294990009ULL, 4294978653ULL, 4294972974ULL, 4294970135ULL,
	4294968716ULL, 4294968006ULL, 4294967651ULL, 4294967473ULL,
};

/* log2(@num / @den) in 32.32, for @num >= @den > 0. */
static inline u64 dcp_edr_log2_q32(u32 num, u32 den)
{
	u64 y = div_u64((u64)num << 32, den);
	u64 n = 0, frac = 0;

	while (y >= 2ULL << 32) {
		y >>= 1;
		n++;
	}
	for (unsigned int i = 0; i < 28; i++) {
		y = mul_u64_u64_shr(y, y, 32);
		frac <<= 1;
		if (y >= 2ULL << 32) {
			y >>= 1;
			frac |= 1;
		}
	}
	return n << 32 | frac << 4;
}

/* @to x 2^(@e / 2^32), up to U32_MAX, rounded up to a whole unit. */
static inline u32 dcp_edr_scale_exp2(u32 to, u64 e)
{
	u64 r = 1ULL << 32;

	for (unsigned int j = 1; j <= 24; j++)
		if (e & (1ULL << (32 - j)))
			r = mul_u64_u64_shr(r, dcp_edr_exp2_tab[j - 1], 32);
	if ((e >> 32) >= 32)
		return U32_MAX;
	/* rounded up: the ramp is above @to until it is done */
	return min_t(u64, ((mul_u64_u64_shr(to, r, 28) + 15) >> 4) << (e >> 32), U32_MAX);
}

/*
 * The headroom @elapsed_us into a down ramp from @from to @to: @from at
 * the start, @to at DCP_EDR_DOWN_US and after, (to / from)^(elapsed / 2 s)
 * in between.  Never below @to or above @from.
 */
static inline u32 dcp_edr_down_value(u32 from, u32 to, u64 elapsed_us)
{
	u64 left;

	if (from <= to || elapsed_us >= DCP_EDR_DOWN_US)
		return to;
	left = DCP_EDR_DOWN_US - elapsed_us;
	return clamp(dcp_edr_scale_exp2(to, div_u64(dcp_edr_log2_q32(from, to) * left,
						    DCP_EDR_DOWN_US)), to, from);
}

/*
 * The headroom for the next swap at @now_us: dcp_edr_next_timed() with the
 * way down taken from @down.  A target below @cur starts a ramp from @cur;
 * the same target on the next swap continues it; a different lower target
 * restarts it from where the headroom is now; a target at or above @cur
 * ends it.  @us is the time since the last swap, for the way up.
 */
static inline u32 dcp_edr_step(struct dcp_edr_down *down, u32 cur, u32 target,
			       u32 cap, u32 prev_sdr, u32 sdr, u32 us, u64 now_us)
{
	u32 next;

	if (cur > cap || target >= cur) {
		down->active = false;
		return dcp_edr_next_timed(cur, target, cap, prev_sdr, sdr, us);
	}
	if (!down->active || down->to != target || down->from < cur) {
		down->active = true;
		down->from = cur;
		down->to = target;
		down->t0_us = now_us;
	}
	next = min(dcp_edr_down_value(down->from, target, now_us - down->t0_us), cur);
	if (next <= target)
		down->active = false;
	return next;
}

/* The binary64 nearest @num / @den, for small positive integers. */
static inline u64 dcp_binary64_ratio(u64 num, u64 den)
{
	u64 mantissa = 0;
	int exponent = 0;

	while (num >= 2 * den) {
		den <<= 1;
		exponent++;
	}
	while (num < den) {
		num <<= 1;
		exponent--;
	}
	/* den <= num < 2 den: 53 quotient bits, then round to nearest */
	for (unsigned int i = 0; i < 53; i++) {
		mantissa <<= 1;
		if (num >= den) {
			mantissa |= 1;
			num -= den;
		}
		num <<= 1;
	}
	if (num >= den && ++mantissa == 1ULL << 53) {
		mantissa >>= 1;
		exponent++;
	}
	return (u64)(exponent + 1023) << 52 | (mantissa & GENMASK_ULL(51, 0));
}

#endif /* __APPLE_DCP_EDR_H__ */
