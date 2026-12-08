// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 lyra XE1POC
// Optional microphone tone shaping before D-STAR's existing gain limiter and encoder.
#ifndef DSTAR_TX_EQ_H
#define DSTAR_TX_EQ_H

#include <stdint.h>

enum { DSTAR_TX_EQ_NORMAL, DSTAR_TX_EQ_LOW_CUT, DSTAR_TX_EQ_BRIGHT, DSTAR_TX_EQ_COUNT };

typedef struct {
	int32_t low_q8;
	uint8_t mode;
} dstar_tx_eq_t;

static inline uint8_t dstar_tx_eq_mode(uint8_t mode)
{
	return mode < DSTAR_TX_EQ_COUNT ? mode : DSTAR_TX_EQ_NORMAL;
}

static inline void dstar_tx_eq_reset(dstar_tx_eq_t *eq, uint8_t mode)
{
	eq->low_q8 = 0;
	eq->mode = dstar_tx_eq_mode(mode);
}

// A first-order low shelf at 578 Hz on 8 kHz PCM: DC gain 1/2 or 1/4, high-band gain 1.
// Normal copies exactly. Other modes reserve a factor of two of headroom here; the caller
// restores it in the requested gain BEFORE peak limiting, never by clipping filtered PCM.
static inline void dstar_tx_eq_process(dstar_tx_eq_t *eq, const int16_t *in, int16_t *out, unsigned count)
{
	unsigned cut = eq->mode == DSTAR_TX_EQ_BRIGHT ? 3u : 2u;
	for (unsigned i = 0; i < count; i++) {
		if (eq->mode == DSTAR_TX_EQ_NORMAL) {
			out[i] = in[i];
			continue;
		}
		int32_t x = (int32_t)in[i] * 256;
		int32_t delta = (x - eq->low_q8) * 3 / 16;
		int32_t low = eq->low_q8 + delta;
		eq->low_q8 = low + delta;
		// The state is a convex average of input samples. The numerator is bounded by
		// 7 * 32768 * 256, so both int32 arithmetic and the halved int16 output are safe.
		out[i] = (int16_t)((4 * x - (int32_t)cut * low) / 2048);
	}
}

static inline uint16_t dstar_tx_eq_compensate_gain(uint16_t requested)
{
	uint32_t doubled = (uint32_t)requested * 2u;
	return (uint16_t)(doubled > UINT16_MAX ? UINT16_MAX : doubled);
}

#endif
