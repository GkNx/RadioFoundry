// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 lyra XE1POC
#include "dv_stream.h"

#include <string.h>

#define SYNC_MASK UINT32_C(0xFFFFFF)
#define SYNC_INTERVAL (DSTAR_SUPERFRAME_FRAMES * DSTAR_FRAME_BITS)
#define TAIL_HIGH UINT32_C(0xAAAA)
#define TAIL_LOW UINT32_C(0xAAAA135E)
// Bit errors taken in a sync word where the frame count expects it, and in the 48-bit end pattern. Random data
// passes for the first once in 2^24 / 301 frames and for the second once in 2^48 / 18 473 bits.
#define SYNC_ERRS 2
#define TAIL_ERRS 3

enum { SEARCH, HEADER, STREAM, LATE_SYNC };

const uint8_t dstar_end[DSTAR_END_BITS / 8] = { 0x55, 0x55, 0x55, 0x55, 0xC8, 0x7A };

static void put(uint8_t *dst, unsigned pos, unsigned b)
{
	dst[pos / 8] |= b << (pos % 8);
}

void dstar_open_bits(const dstar_header_t *header, uint8_t out[DSTAR_OPEN_BYTES])
{
	uint8_t air[DSTAR_HEADER_AIR_BYTES];
	memset(out, 0, DSTAR_OPEN_BYTES);
	memset(out, 0x55, DSTAR_PREAMBLE_BITS / 8);
	dstar_header_encode(header, air);
	uint32_t sync = DSTAR_HEADER_SYNC_WORD & 0x7FFF;
	for (unsigned i = 0; i < DSTAR_FRAME_SYNC_BITS; i++)
		put(out, DSTAR_PREAMBLE_BITS + i, (sync >> (DSTAR_FRAME_SYNC_BITS - 1 - i)) & 1u);
	for (unsigned i = 0; i < DSTAR_HEADER_BITS; i++)
		put(out, DSTAR_PREAMBLE_BITS + DSTAR_FRAME_SYNC_BITS + i, (air[i / 8] >> (i % 8)) & 1u);
}

void dstar_stream_init(dstar_stream_t *r, const dstar_stream_ops_t *ops, void *ctx)
{
	memset(r, 0, sizeof(*r));
	r->ops = *ops;
	r->ctx = ctx;
}

void dstar_stream_reset(dstar_stream_t *r)
{
	if (r->state == STREAM && r->ops.end)
		r->ops.end(r->ctx);
	r->state = SEARCH;
	r->used = 0;
	r->pos = 0;
	r->since_sync = 0;
	r->early = r->recent = 0;
	r->data_used = 0;
	r->data_discard = false;
}

static void begin(dstar_stream_t *r, const dstar_header_t *h)
{
	r->state = STREAM;
	r->since_sync = 0;
	r->pos = 0;
	r->late = h == NULL;
	r->message_mask = 0;
	r->data_used = 0;
	r->data_discard = false;
	r->slow_first[0] = 0;
	memset(r->frame, 0, DSTAR_FRAME_BYTES);
	if (r->ops.start)
		r->ops.start(h, r->ctx);
}

static void receive_data(dstar_stream_t *r, const uint8_t *bytes, unsigned n)
{
	for (unsigned i = 0; i < n; i++) {
		uint8_t c = bytes[i];
		if (r->data_discard) {
			if (c == '\r' || c == '\n')
				r->data_discard = false;
			continue;
		}
		// NMEA can restart at '$'. GPS-A can contain it in a base-91 coordinate
		// or comment, so preserve that entire CRC-protected line until its end.
		bool gpsa = r->data_used >= 5 && memcmp(r->data, "$$CRC", 5) == 0;
		if (c == '$' && r->data_used != 1 && !gpsa)
			r->data_used = 0;
		if (!r->data_used && c != '$')
			continue;
		if (r->data_used == sizeof r->data || (c < ' ' && c != '\r' && c != '\n') || c > '~') {
			r->data_used = 0;
			r->data_discard = c != '\r' && c != '\n';
			continue;
		}
		r->data[r->data_used++] = c;
		if (c == '\r' || c == '\n') {
			if (r->ops.data)
				r->ops.data(r->data, r->data_used, r->ctx);
			r->data_used = 0;
		}
	}
}

static void receive_slow(dstar_stream_t *r)
{
	unsigned sequence = r->since_sync / DSTAR_FRAME_BITS;
	if ((!r->ops.message && !r->ops.data) || sequence == 0 || sequence >= DSTAR_SUPERFRAME_FRAMES)
		return;
	uint8_t slow[DSTAR_SLOW_DATA_BYTES], voice[DSTAR_VOICE_BYTES];
	if (dstar_frame_decode(r->frame, voice, slow)) {
		r->message_mask = 0;
		return;
	}
	if (sequence & 1u) {
		memcpy(r->slow_first, slow, sizeof slow);
		return;
	}
	uint8_t type = r->slow_first[0];
	r->slow_first[0] = 0;
	if ((type & 0xF0u) == 0x30u) {
		unsigned n = type & 15u;
		if (n < 1 || n > 5) {
			r->data_used = 0;
			r->data_discard = true;
			return;
		}
		receive_data(r, r->slow_first + 1, n < 2 ? n : 2);
		if (n > 2)
			receive_data(r, slow, n - 2);
		return;
	}
	if (!r->ops.message || type < 0x40 || type > 0x43)
		return;
	unsigned part = type - 0x40u;
	if (r->message_mask & (1u << part))
		r->message_mask = 0;
	char *out = r->message + part * 5u;
	memcpy(out, r->slow_first + 1, 2);
	memcpy(out + 2, slow, 3);
	for (unsigned i = 0; i < 5; i++)
		if (out[i] < ' ' || out[i] > '~')
			out[i] = ' ';
	r->message_mask |= 1u << part;
	if (r->message_mask == 0x0F) {
		unsigned n = DSTAR_MESSAGE_CHARS;
		while (n && r->message[n - 1] == ' ')
			n--;
		r->message[n] = '\0';
		r->ops.message(r->message, r->ctx);
	}
}

void dstar_stream_bit(dstar_stream_t *r, unsigned bit)
{
	bit &= 1u;
	r->early = (r->early << 1) | (r->recent >> 31);
	r->recent = (r->recent << 1) | bit;
	if (r->used < DSTAR_END_BITS)
		r->used++;
	uint32_t look = r->recent & SYNC_MASK;
	unsigned header_errs = r->used >= 24 ? __builtin_popcount(look ^ DSTAR_HEADER_SYNC_WORD) : 12;
	bool sync = look == DSTAR_STREAM_SYNC_WORD || (look ^ SYNC_MASK) == DSTAR_STREAM_SYNC_WORD;

	if ((r->state == SEARCH || r->state == LATE_SYNC) && (header_errs <= 1 || header_errs >= 23)) {
		r->invert = header_errs >= 23;
		r->state = HEADER;
		r->pos = 0;
		memset(r->frame, 0, DSTAR_HEADER_AIR_BYTES);
		return;
	}
	if (r->state == SEARCH) {
		if (r->used >= 24 && sync) {
			r->state = LATE_SYNC;
			r->invert = look != DSTAR_STREAM_SYNC_WORD;
			r->since_sync = 0;
		}
		return;
	}
	if (r->state == LATE_SYNC) {
		r->since_sync++;
		if (r->since_sync >= SYNC_INTERVAL - 2 &&
		    look == (DSTAR_STREAM_SYNC_WORD ^ (r->invert ? SYNC_MASK : 0))) {
			begin(r, NULL);
		} else if (r->since_sync >= SYNC_INTERVAL + 2) {
			r->state = SEARCH;
		}
		return;
	}
	if (r->state == HEADER) {
		put(r->frame, r->pos++, bit ^ r->invert);
		if (r->pos == DSTAR_HEADER_BITS) {
			dstar_header_t h;
			if (dstar_header_decode(r->frame, &h) && !(h.flags[0] & 0x80))
				begin(r, &h);
			else
				r->state = SEARCH;
		}
		return;
	}

	uint32_t polarity = r->invert ? UINT32_MAX : 0;
	// A weak signal's end pattern still ends the call: missed, three superframes of noise went to the vocoder.
	if (r->used >= DSTAR_END_BITS &&
	    __builtin_popcount(r->recent ^ polarity ^ TAIL_LOW) +
	    __builtin_popcount(((r->early ^ polarity) & 0xFFFFu) ^ TAIL_HIGH) <= TAIL_ERRS) {
		dstar_stream_reset(r);
		return;
	}
	// Three superframes without a sync: a receiver can coast over errors, then releases the channel.
	if (++r->since_sync > 3 * SYNC_INTERVAL) {
		dstar_stream_reset(r);
		return;
	}
	// At the end of a frame a sync word counts with a few bit errors, so a call survives a weak signal: an exact
	// match there failed once in five at 1 % BER and three misses in a row dropped the call. Off that position
	// it is a slipped clock and has to be exact.
	unsigned sync_errs = __builtin_popcount(look ^ (polarity & SYNC_MASK) ^ DSTAR_STREAM_SYNC_WORD);
	bool sync_boundary = r->pos >= DSTAR_VOICE_BYTES * 8 - 2 || r->pos <= 2;
	bool realign = false;
	if (sync_errs == 0) {
		// A larger slip can put sync anywhere in a frame. Accept it close to the
		// superframe boundary, or near the first sync following a decoded header.
		unsigned phase = r->since_sync % SYNC_INTERVAL;
		realign = phase <= DSTAR_FRAME_BITS || phase >= SYNC_INTERVAL - DSTAR_FRAME_BITS ||
			  r->since_sync <= 2 * DSTAR_FRAME_BITS;
	}
	if ((r->pos == DSTAR_FRAME_BITS - 1 && sync_errs <= SYNC_ERRS) ||
	    (sync_errs == 0 && (sync_boundary || realign))) {
		// If the clock slipped, discard this frame and align to the next one.
		if (r->pos != DSTAR_FRAME_BITS - 1) {
			r->data_discard |= r->data_used != 0;
			r->data_used = 0;
		}
		if (r->pos == DSTAR_FRAME_BITS - 1 && r->ops.voice)
			r->ops.voice(r->frame, r->ctx);
		r->since_sync = r->pos = 0;
		r->message_mask = r->slow_first[0] = 0;
		memset(r->frame, 0, DSTAR_FRAME_BYTES);
		return;
	}
	put(r->frame, r->pos++, bit ^ r->invert);
	if (r->pos == DSTAR_FRAME_BITS) {
		receive_slow(r);
		if (r->ops.voice)
			r->ops.voice(r->frame, r->ctx);
		r->pos = 0;
		memset(r->frame, 0, DSTAR_FRAME_BYTES);
	}
}
