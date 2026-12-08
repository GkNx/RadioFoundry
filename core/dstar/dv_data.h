// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 lyra XE1POC
#ifndef DSTAR_DV_DATA_H
#define DSTAR_DV_DATA_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum { DSTAR_POSITION_NONE, DSTAR_POSITION_FIX, DSTAR_POSITION_NO_FIX } dstar_position_result_t;

// A received MY callsign, trimmed and NUL-terminated in a nine-byte field.
bool dstar_source_valid(const char *source);
// A complete GPS-A or NMEA line. GPS-A must identify the header's source; NMEA
// relies on that header. Bad checksums, truncated fields and unsupported reports
// leave the outputs unchanged. NO_FIX is a checked NMEA loss-of-fix report.
dstar_position_result_t dstar_position_parse(const uint8_t *line, size_t length, const char *source,
	int32_t *lat_e7, int32_t *lon_e7);

#endif
