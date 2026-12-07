#pragma once
#include "loc_types.h"

/* NDT grid k is shifted by these fractions of a cell (matches map_blob.NDT_SHIFTS). */
extern const float LOC_NDT_SHIFT[4][2];

/* Validate a map blob and point `out` into it. The blob must stay alive and be
 * 4-byte aligned. Returns LOC_OK or a loc_err_t. */
loc_err_t loc_map_load(const uint8_t *blob, size_t len, loc_map_kind_t expect, loc_map_t *out);

const char *loc_err_name(loc_err_t err);

uint32_t loc_crc32(const uint8_t *data, size_t len);
