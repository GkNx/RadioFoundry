// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 lyra XE1POC
// JARL D-STAR 7.0, sections 6.7-6.8: GPS / GPS-A over DV slow data.
#include "dv_data.h"
#include "dv_frame.h"
#include "aprs/aprs_fmt.h"
#include "position/nmea.h"

#include <string.h>

static bool letter(char c) { return c >= 'A' && c <= 'Z'; }
static bool digit(char c) { return c >= '0' && c <= '9'; }

static size_t source_base(const char *source)
{
	if (!source)
		return 0;
	bool alpha = false, number = false;
	size_t n = 0;
	while (n < 8 && source[n] && source[n] != ' ') {
		char c = source[n++];
		alpha |= letter(c);
		number |= digit(c);
		if (!letter(c) && !digit(c) && c != '/')
			return 0;
	}
	if (n < 3 || !alpha || !number)
		return 0;
	for (size_t i = n; i < 8 && source[i]; i++)
		if (source[i] != ' ' && !letter(source[i]) && !digit(source[i]))
			return 0;
	return n;
}

bool dstar_source_valid(const char *source)
{
	return source_base(source) != 0;
}

static bool same_source(const uint8_t *s, size_t n, const char *source)
{
	size_t base = source_base(source);
	if (n < base || memcmp(s, source, base) != 0)
		return false;
	if (n == base)
		return true;
	if (s[base] != '-' || n <= base + 1u || n > base + 3u)
		return false;
	if (n == base + 2u && letter((char)s[base + 1u]))
		return true; // a D-STAR module in the APRS source suffix
	unsigned ssid = 0;
	for (size_t i = base + 1u; i < n; i++) {
		if (!digit((char)s[i]))
			return false;
		ssid = ssid * 10u + (unsigned)(s[i] - '0');
	}
	return ssid <= 15u;
}

static int hex(char c)
{
	if (digit(c)) return c - '0';
	if (c >= 'A' && c <= 'F') return c - 'A' + 10;
	if (c >= 'a' && c <= 'f') return c - 'a' + 10;
	return -1;
}

dstar_position_result_t dstar_position_parse(const uint8_t *line, size_t length, const char *source,
	int32_t *lat_e7, int32_t *lon_e7)
{
	if (!line || !length || !source_base(source))
		return DSTAR_POSITION_NONE;
	if (length >= 5 && memcmp(line, "$$CRC", 5) == 0) {
		if (length < 12 || line[9] != ',' || line[length - 1u] != '\r')
			return DSTAR_POSITION_NONE;
		uint16_t expected = 0;
		for (unsigned i = 5; i < 9; i++) {
			int d = hex((char)line[i]);
			if (d < 0)
				return DSTAR_POSITION_NONE;
			expected = (uint16_t)((expected << 4) | (unsigned)d);
		}
		if (dstar_fcs(line + 10, (unsigned)(length - 10u)) != expected)
			return DSTAR_POSITION_NONE;
		size_t end_source = 10;
		while (end_source < length && line[end_source] != '>')
			end_source++;
		if (end_source == length || !same_source(line + 10, end_source - 10u, source))
			return DSTAR_POSITION_NONE;
		size_t info = end_source + 1u;
		while (info < length && line[info] != ':') {
			if (line[info] < '!' || line[info] > '~')
				return DSTAR_POSITION_NONE;
			info++;
		}
		if (info == end_source + 1u || info + 1u >= length)
			return DSTAR_POSITION_NONE;
		info++;
		// Objects, items and third-party reports are not the caller's own fix.
		if (line[info] != '!' && line[info] != '=' && line[info] != '/' && line[info] != '@')
			return DSTAR_POSITION_NONE;
		aprs_parsed_t parsed;
		const ax25_addr_t destination = {0};
		if (!aprs_parse(&destination, line + info, length - info - 1u, &parsed) || !parsed.has_pos)
			return DSTAR_POSITION_NONE;
		*lat_e7 = parsed.pos.lat;
		*lon_e7 = parsed.pos.lon;
		return DSTAR_POSITION_FIX;
	}
	nmea_fix_t fix;
	if (!nmea_parse((const char *)line, length, &fix))
		return DSTAR_POSITION_NONE;
	if (!fix.fix) {
		const char *fields[7];
		uint8_t sizes[7];
		unsigned at = fix.kind == NMEA_RMC ? 2u : 6u;
		char invalid = fix.kind == NMEA_RMC ? 'V' : '0';
		// Only an explicit loss of fix invalidates a retained coordinate. An
		// unknown status or missing quality field is malformed metadata.
		if (nmea_fields((const char *)line, length, fields, sizes, 7) <= at ||
		    sizes[at] != 1 || fields[at][0] != invalid)
			return DSTAR_POSITION_NONE;
		return DSTAR_POSITION_NO_FIX;
	}
	*lat_e7 = fix.lat;
	*lon_e7 = fix.lon;
	return DSTAR_POSITION_FIX;
}
