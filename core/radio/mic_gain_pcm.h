// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef RADIO_MIC_GAIN_PCM_H
#define RADIO_MIC_GAIN_PCM_H

#include "radio/mic_gain.h"

// Software AMBE gain in Q8. The top two steps add 12 and 16 dB for quiet microphones.
static inline uint16_t mic_gain_step_q8(uint8_t step)
{
	static const uint16_t q8[MIC_GAIN_STEPS + 1] = { 81, 102, 128, 161, 203, 256, 322, 406, 511, 1019, 1615 };
	return q8[step > MIC_GAIN_STEPS ? MIC_GAIN_STEPS : step];
}

// Reduce positive gain for the entire block when its peak would clip.
// A block that already reached full scale is passed through at unity.
static inline uint16_t mic_gain_limit_q8(const int16_t *pcm, unsigned count, uint16_t requested)
{
	if (requested <= 256u)
		return requested;
	uint32_t peak = 0;
	for (unsigned i = 0; i < count; i++) {
		int32_t sample = pcm[i];
		uint32_t magnitude = (uint32_t)(sample < 0 ? -sample : sample);
		if (magnitude > peak)
			peak = magnitude;
	}
	if (peak * requested <= 32767u * 256u)
		return requested;
	uint32_t limit = (32767u * 256u) / peak;
	return (uint16_t)(limit < 256u ? 256u : limit);
}

#endif
