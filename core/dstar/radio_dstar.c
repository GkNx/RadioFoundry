// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 lyra XE1POC
#include "config.h"
#if CONFIG_DSTAR
#include <string.h>
#include "board.h"
#include "hal_time.h"
#include "settings/settings.h"
#if CONFIG_APRS && CONFIG_POSITION
#include "aprs/aprs_fmt.h"
#include "position/position.h"
#endif
#include "codeplug/codeplug.h"
#include "radio/radio.h"
#include "radio/mic_gain_pcm.h"
#include "dsp/fxp.h"
#include "radio/beep.h"
#include "radio_dstar.h"
#include "dstar_codeplug.h"
#include "ambe_wire.h"
#include "dv_engine.h"
#include "dv_data.h"
#if CONFIG_DSTAR_TX_EQ
#include "tx_eq.h"
#endif

#define QUEUE 16u // retain mic frames during simplex acquisition and the protected header
#define SIMPLEX_ACQUIRE_MS 120u
#define PCM_PERIOD_US (AUDIO_BLOCK_MS * 1000u)
#define MAX_CODEC_DEBT_US (2u * PCM_PERIOD_US)
#define STACK_BYTES 8192u
#define LOAD(field) __atomic_load_n(&(field), __ATOMIC_ACQUIRE)
#define STORE(field, value) __atomic_store_n(&(field), (value), __ATOMIC_RELEASE)

// The modem task receives and transmits air frames. The audio task decodes
// and encodes PCM. Each queue has one producer and one consumer.
typedef struct {
	uint8_t payload[QUEUE][DSTAR_VOICE_BYTES];
	uint8_t generation[QUEUE];
	uint8_t head, tail;
} voice_queue_t;

typedef struct {
	dstar_engine_t engine;
	dstar_ambe_t codec;
	voice_queue_t rx, tx;
	uint32_t codec_debt_us;
	uint8_t call, ended, tx_gen, codec_gen;
	uint8_t lead;
	bool speaker, tx_slow, keyed;
	bool streaming, sending, rx_recovering;
	uint8_t source[8];
	uint32_t message_version;
	char message[DSTAR_MESSAGE_CHARS + 1];
	dstar_header_t header;
#if CONFIG_DSTAR_TX_EQ
	dstar_tx_eq_t tx_eq;
	uint8_t tx_eq_mode;
#endif
} dstar_radio_t;

static const hal_audio_t *audio;
static dstar_radio_t *radio;
#ifdef HAL_VOCODER_WINDOW
static void *stack_top;
#else
static dstar_radio_t own;
#endif

// This small snapshot outlives the lent vocoder window. The modem task is the
// sole writer; UI readers never block that task or observe a mixed caller/fix.
static uint32_t received_version;
static radio_dstar_received_t last_received;

bool radio_dstar_received(radio_dstar_received_t *out)
{
	if (!out)
		return false;
	uint8_t *to = (uint8_t *)out;
	const uint8_t *from = (const uint8_t *)&last_received;
	for (unsigned attempt = 0; attempt < 3; attempt++) {
		uint32_t version = LOAD(received_version);
		if (version & 1u)
			continue;
		for (unsigned i = 0; i < sizeof *out; i++)
			to[i] = LOAD(from[i]);
		if (version == LOAD(received_version))
			return out->source[0] != '\0';
	}
	memset(out, 0, sizeof *out);
	return false;
}

static void received_store(const radio_dstar_received_t *in)
{
	uint32_t version = LOAD(received_version);
	STORE(received_version, version + 1u);
	const uint8_t *from = (const uint8_t *)in;
	uint8_t *to = (uint8_t *)&last_received;
	for (unsigned i = 0; i < sizeof *in; i++)
		STORE(to[i], from[i]);
	STORE(received_version, version + 2u);
}

static bool received_source(dstar_radio_t *r, radio_dstar_received_t *out)
{
	char source[9] = {0};
	for (unsigned i = 0; i < 8; i++)
		source[i] = LOAD(r->source[i]);
	for (unsigned i = 8; i && source[i - 1u] == ' '; i--)
		source[i - 1u] = '\0';
	if (!dstar_source_valid(source))
		return false;
	radio_dstar_received(out);
	if (strcmp(source, out->source) != 0) {
		memset(out, 0, sizeof *out);
		memcpy(out->source, source, sizeof source);
	}
	return true;
}

static bool put(voice_queue_t *q, uint8_t gen, const uint8_t *frame)
{
	uint8_t h = LOAD(q->head);
	if ((uint8_t)(h - LOAD(q->tail)) >= QUEUE)
		return false;
	unsigned i = h % QUEUE;
	q->generation[i] = gen;
	memcpy(q->payload[i], frame, DSTAR_VOICE_BYTES);
	STORE(q->head, (uint8_t)(h + 1u));
	return true;
}

static bool get(voice_queue_t *q, uint8_t gen, uint8_t *frame)
{
	uint8_t t = LOAD(q->tail), h = LOAD(q->head);
	while (t != h) {
		unsigned i = t++ % QUEUE;
		if (q->generation[i] == gen) {
			memcpy(frame, q->payload[i], DSTAR_VOICE_BYTES);
			STORE(q->tail, t);
			return true;
		}
	}
	STORE(q->tail, t);
	return false;
}

static void receive_message(const char text[DSTAR_MESSAGE_CHARS + 1], void *ctx)
{
	dstar_radio_t *r = ctx;
	uint32_t version = LOAD(r->message_version);
	STORE(r->message_version, version + 1u);
	for (unsigned i = 0; i <= DSTAR_MESSAGE_CHARS; i++)
		STORE(r->message[i], text ? text[i] : 0);
	STORE(r->message_version, version + 2u);
	if (text && text[0]) {
		radio_dstar_received_t record;
		if (received_source(r, &record)) {
			memcpy(record.message, text, sizeof record.message);
			record.has_message = true;
			record.message_ms = hal_millis();
			received_store(&record);
		}
	}
}

static void receive_data(const uint8_t *line, unsigned length, void *ctx)
{
	radio_dstar_received_t record;
	if (!received_source(ctx, &record))
		return;
	int32_t lat = 0, lon = 0;
	dstar_position_result_t result = dstar_position_parse(line, length, record.source, &lat, &lon);
	if (result == DSTAR_POSITION_NONE)
		return;
	record.has_position = result == DSTAR_POSITION_FIX;
	record.lat_e7 = lat;
	record.lon_e7 = lon;
	record.position_ms = hal_millis();
	received_store(&record);
}

static void start(const dstar_header_t *header, void *ctx)
{
	dstar_radio_t *r = ctx;
	for (unsigned i = 0; i < 8; i++) {
		uint8_t ch = header ? header->my[i] : ' ';
		STORE(r->source[i], ch >= ' ' && ch <= '~' ? ch : ' ');
	}
	receive_message(NULL, r);
	STORE(r->call, (uint8_t)(LOAD(r->call) + 1u));
}

static void voice(const uint8_t frame[DSTAR_VOICE_BYTES], void *ctx)
{
	dstar_radio_t *r = ctx;
	put(&r->rx, LOAD(r->call), frame);
}

static void end(void *ctx)
{
	dstar_radio_t *r = ctx;
	STORE(r->ended, LOAD(r->call));
}

static bool tx_voice(uint8_t frame[DSTAR_VOICE_BYTES], void *ctx)
{
	dstar_radio_t *r = ctx;
	return get(&r->tx, LOAD(r->tx_gen), frame);
}

static void speaker(dstar_radio_t *r, bool on)
{
	if (LOAD(r->speaker) == on)
		return;
	if (audio->speaker_pcm)
		audio->speaker_pcm(on);
	STORE(r->speaker, on);
}

typedef struct {
	const int16_t *mic;
	int16_t *spk;
	dstar_radio_t *radio;
} audio_block_t;

static void encode_mic(dstar_radio_t *r, const int16_t *mic, int16_t *spk, uint8_t *raw)
{
	uint16_t requested = radio_mic_pcm_q8();	// the setting and the board's trim, as DMR gets it
	uint16_t preamp = board.radio->dstar_mic_preamp_q8;
	if (preamp != 0)
		requested = (uint16_t)(((uint32_t)requested * preamp + 128u) / 256u);
#if CONFIG_DSTAR_TX_EQ
	if (r->tx_eq.mode != DSTAR_TX_EQ_NORMAL) {
		dstar_tx_eq_process(&r->tx_eq, mic, spk, AUDIO_BLOCK_SAMPLES);
		mic = spk;
		requested = dstar_tx_eq_compensate_gain(requested);
	}
#endif
	uint16_t gain = mic_gain_limit_q8(mic, AUDIO_BLOCK_SAMPLES, requested);
	// The speaker is silent on TX. Borrow its block; the frame gain cannot clip PCM.
	if (gain != 256u) {
		for (unsigned i = 0; i < AUDIO_BLOCK_SAMPLES; i++)
			spk[i] = fxp_sat16(((int32_t)mic[i] * gain) / 256);
		mic = spk;
	}
	dstar_ambe_encode(&r->codec, mic, raw);
	if (mic == spk)
		memset(spk, 0, AUDIO_BLOCK_SAMPLES * sizeof(*spk));
}

static void codec_block(void *arg)
{
	audio_block_t *b = arg;
	dstar_radio_t *r = b->radio;
	bool sending = LOAD(r->keyed);
	uint8_t gen = sending ? LOAD(r->tx_gen) : LOAD(r->call);
	if (r->sending != sending || r->codec_gen != gen) {
		r->sending = sending;
		r->codec_gen = gen;
		r->codec_debt_us = 0;
		r->rx_recovering = false;
		dstar_ambe_reset(&r->codec);
#if CONFIG_DSTAR_TX_EQ
		dstar_tx_eq_reset(&r->tx_eq, sending ? LOAD(r->tx_eq_mode) : DSTAR_TX_EQ_NORMAL);
#endif
		r->lead = (audio->speaker_lead_ms + AUDIO_BLOCK_MS - 1u) / AUDIO_BLOCK_MS;
	}
	uint8_t raw[DSTAR_AMBE_BITS], frame[DSTAR_VOICE_BYTES];
	if (sending && LOAD(r->tx_slow))
		return;
	if (!sending && r->rx_recovering && r->codec_debt_us) {
		// Drop expired RX blocks while catching up, then retry during this call.
		get(&r->rx, gen, frame);
		r->codec_debt_us = r->codec_debt_us > PCM_PERIOD_US ? r->codec_debt_us - PCM_PERIOD_US : 0;
		return;
	}
	uint32_t now = board.air->now_us();
	if (sending) {
		if (!b->mic)
			return;
		encode_mic(r, b->mic, b->spk, raw);
		dstar_ambe_wire_encode(raw, frame);
		put(&r->tx, gen, frame);
	} else {
		if (LOAD(r->rx.head) == LOAD(r->rx.tail) && LOAD(r->ended) == gen)
			return;
		if (!r->rx_recovering)
			speaker(r, true);
		if (r->lead != 0) {
			r->lead--;
			return;
		}
		bool received = get(&r->rx, gen, frame);
		if (received || LOAD(r->ended) != gen)
			dstar_ambe_decode(&r->codec, received && dstar_ambe_wire_decode(frame, raw) ? raw : NULL, b->spk);
	}
	// An interrupt or a costly frame can run late once. Cut only when the codec falls
	// two blocks behind the 20 ms stream, counting time it recovers on faster blocks.
	uint32_t elapsed = board.air->now_us() - now;
	if (elapsed <= PCM_PERIOD_US) {
		uint32_t spare = PCM_PERIOD_US - elapsed;
		r->codec_debt_us = spare < r->codec_debt_us ? r->codec_debt_us - spare : 0;
		if (r->rx_recovering) {
			r->rx_recovering = false;
			speaker(r, true);
		}
	} else if (elapsed - PCM_PERIOD_US < MAX_CODEC_DEBT_US - r->codec_debt_us) {
		r->codec_debt_us += elapsed - PCM_PERIOD_US;
	} else {
		if (sending) {
			STORE(r->tx_slow, true);
		} else {
			r->codec_debt_us = MAX_CODEC_DEBT_US;
			r->rx_recovering = true;
			speaker(r, false);
		}
	}
}

static void pcm(const int16_t *mic, int16_t *spk, void *ctx)
{
	dstar_radio_t *r = ctx;
	memset(spk, 0, AUDIO_BLOCK_SAMPLES * sizeof(*spk));
	audio_block_t b = { mic, spk, r };
#ifdef HAL_VOCODER_WINDOW
	board.vocoder->call_on_stack(codec_block, &b, stack_top);
#else
	codec_block(&b);
#endif
#if CONFIG_BEEP
	beep_mix(spk);
#endif
}

static void pause(dstar_radio_t *r)
{
	if (r->streaming) {
		audio->stop();
		r->streaming = false;
	}
	speaker(r, false);
}

static bool callsign(uint8_t dst[8], const char *name)
{
	bool letter = false, digit = false;
	unsigned i = 0;
	memset(dst, ' ', 8);
	while (i < 8 && name[i] && name[i] != ' ') {
		unsigned ch = (unsigned char)name[i];
		if (ch >= 'a' && ch <= 'z')
			ch -= 'a' - 'A';
		if (ch >= 'A' && ch <= 'Z')
			letter = true;
		else if (ch >= '0' && ch <= '9')
			digit = true;
		else
			return false;
		dst[i++] = ch;
	}
	return letter && digit && (name[i] == '\0' || name[i] == ' ');
}

void radio_dstar_init(const hal_audio_t *a)
{
	audio = a;
}

bool radio_dstar_fits(void)
{
	return board.air && audio && board.air->now_us &&
		(air_session_fit(board.air, &dstar_air_mode) & AIR_FIT_RX) != 0;
}

bool radio_dstar_running(void)
{
	return radio != NULL;
}

bool radio_dstar_streaming(void)
{
	return radio && radio->streaming;
}

void radio_dstar_begin(void)
{
	static const dstar_engine_hooks_t hooks = {
		.rx = { .start = start, .voice = voice, .end = end, .message = receive_message, .data = receive_data },
		.tx_voice = tx_voice,
	};
	radio_dstar_end();
	if (!radio_dstar_fits())
		return;
#ifdef HAL_VOCODER_WINDOW
	if (!board.vocoder || !board.vocoder->lend_window || !board.vocoder->reclaim_window ||
	    !board.vocoder->call_on_stack)
		return;
	size_t size = 0;
	void *mem = board.vocoder->lend_window(&size);
	if (!mem || ((uintptr_t)mem & 7u) || size < sizeof(*radio) + STACK_BYTES) {
		board.vocoder->reclaim_window();
		return;
	}
	radio = mem;
	stack_top = (void *)(((uintptr_t)mem + size) & ~(uintptr_t)7u);
#else
	radio = &own;
#endif
	memset(radio, 0, sizeof(*radio));
	if (!dstar_engine_open(&radio->engine, board.air, &hooks, radio))
		radio_dstar_end();
}

void radio_dstar_end(void)
{
	if (!radio)
		return;
	dstar_engine_close(&radio->engine);
	pause(radio);
	radio = NULL;
#ifdef HAL_VOCODER_WINDOW
	board.vocoder->reclaim_window();
#endif
}

bool radio_dstar_set_tx_route(const channel_t *channel, uint16_t number)
{
	return radio && dstar_channel_route(number, channel, &radio->header);
}

bool radio_dstar_poll(radio_dstar_view_t *view)
{
	radio_dstar_view_t v = {0};
	dstar_radio_t *r = radio;
	if (r && air_session_tx_state(&r->engine.session) == AIR_TX_IDLE) {
		v.rx = LOAD(r->call) != LOAD(r->ended);
		bool queued = LOAD(r->rx.head) != LOAD(r->rx.tail);
		if (!r->streaming && (v.rx || queued))
			r->streaming = audio->start(pcm, r);
		if (r->streaming && !v.rx && !queued && (!audio->spk_pending || !audio->spk_pending()))
			pause(r);
		v.played = LOAD(r->speaker);
		if (v.rx || v.played) {
			uint32_t version = LOAD(r->message_version);
			for (unsigned i = 0; i <= DSTAR_MESSAGE_CHARS; i++)
				v.message[i] = LOAD(r->message[i]);
			if ((version & 1u) || version != LOAD(r->message_version))
				memset(v.message, 0, sizeof v.message);
		}
		for (unsigned i = 0; i < 8; i++)
			v.source[i] = LOAD(r->source[i]);
		for (unsigned i = 8; i != 0 && v.source[i - 1] == ' '; i--)
			v.source[i - 1] = '\0';
	}
	if (r && LOAD(r->keyed)) {
		const uint8_t *ur = r->header.ur;
		unsigned first = 0, end = sizeof r->header.ur;
		while (first < end && ur[first] == ' ')
			first++;
		while (end > first && ur[end - 1] == ' ')
			end--;
		memcpy(v.destination, ur + first, end - first);
	}
	bool changed = memcmp(view, &v, sizeof(v)) != 0;
	*view = v;
	return changed;
}

static bool no_tx(void)
{
	return radio && !(radio->engine.session.fit & AIR_FIT_TX);
}

static uint8_t tx_fault(void)
{
	if (radio && LOAD(radio->tx_slow))
		return TXDENY_CPU;
	if (radio && !LOAD(radio->keyed)) {
		char name[CODEPLUG_NAME_LEN + 1];
		uint8_t my[8];
		codeplug_radio_name(name);
		if (!callsign(my, name))
			return TXDENY_NO_CALLSIGN;
	}
	return TXDENY_NONE;
}

static void tx_data(dstar_radio_t *r)
{
#if CONFIG_DSTAR_TX_EQ || (CONFIG_APRS && CONFIG_POSITION)
	settings_t settings;
	settings_read(&settings);
#endif
#if CONFIG_DSTAR_TX_EQ
	// Snapshot before audio starts: changing the menu takes effect on the next PTT.
	STORE(r->tx_eq_mode, dstar_tx_eq_mode(settings.dstar_tx_eq));
#endif
	dstar_tx_data_t *data = &r->engine.tx_data;
	dstar_message_read(data->message);
	unsigned length = 0;
	for (; data->message[length]; length++) {
		char c = data->message[length];
		if (c < ' ' || c > '~')
			data->message[length] = ' ';
	}
	while (length && data->message[length - 1] == ' ')
		length--;
	if (length)
		memset(data->message + length, ' ', DSTAR_MESSAGE_CHARS - length);
	else
		data->message[0] = '\0';

	data->dprs_len = 0;
#if CONFIG_APRS && CONFIG_POSITION
	position_fix_t fix;
	if (settings.dstar_dprs == 1 && position_fix(&fix, hal_millis()) != POSITION_SRC_NONE) {
		aprs_report_t report = {
			.pos = { .lat = fix.lat, .lon = fix.lon, .course = APRS_COURSE_NONE,
				 .speed_kn = APRS_SPEED_NONE, .alt_m = APRS_ALT_NONE, .sym_table = '/', .sym_code = '[' },
			.ambiguity = position_ambiguity(),
		};
		char position[21];
		if (aprs_build_position(&report, position, sizeof position))
			data->dprs_len = dstar_dprs_packet(data->dprs, r->header.my, position);
	}
#endif
}

static bool tx_prepare(void)
{
	dstar_radio_t *r = radio;
	char name[CODEPLUG_NAME_LEN + 1];
	if (!r)
		return false;
	codeplug_radio_name(name);
	if (!callsign(r->header.my, name))
		return false;
	pause(r);
	STORE(r->rx.tail, LOAD(r->rx.head));
	STORE(r->tx_gen, (uint8_t)(LOAD(r->tx_gen) + 1u));
	if (!(r->header.flags[0] & DSTAR_FLAG_REPEATER))
		air_session_tx_preamble(&r->engine.session, DSTAR_IDLE_DIBITS, SIMPLEX_ACQUIRE_MS);
	tx_data(r);
	return dstar_engine_prime(&r->engine, &r->header);
}

static bool tx_go(void)
{
	dstar_radio_t *r = radio;
	if (!r || !air_session_tx_go(&r->engine.session))
		return false;
	STORE(r->keyed, true);
	r->streaming = audio->start(pcm, r);
	if (!r->streaming) {
		STORE(r->keyed, false);
		air_session_tx_abort(&r->engine.session);
	}
	return r->streaming;
}

static void tx_stop(void)
{
	if (!radio)
		return;
	pause(radio);
	dstar_engine_stop(&radio->engine);
}

static void tx_abort(void)
{
	if (radio) {
		pause(radio);
		air_session_tx_abort(&radio->engine.session);
	}
}

static uint8_t tx_state(void)
{
	return radio ? (uint8_t)air_session_tx_state(&radio->engine.session) : AIR_TX_IDLE;
}

static void tx_clear(void)
{
	if (!radio)
		return;
	pause(radio);
	STORE(radio->keyed, false);
	STORE(radio->tx_slow, false);
	air_session_tx_clear(&radio->engine.session);
}

const radio_air_ops_t radio_dstar_air = {
	.running = radio_dstar_running, .no_tx = no_tx, .tx_prepare = tx_prepare,
	.tx_go = tx_go, .tx_stop = tx_stop, .tx_abort = tx_abort,
	.tx_state = tx_state, .tx_clear = tx_clear, .tx_fault = tx_fault,
};
#endif
