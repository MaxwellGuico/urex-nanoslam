#include "map_loader.h"

#include <string.h>

const float LOC_NDT_SHIFT[4][2] = { {0.0f, 0.0f}, {0.5f, 0.0f}, {0.0f, 0.5f}, {0.5f, 0.5f} };

#define HEADER_SIZE 40

uint32_t loc_crc32(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static float rdf(const uint8_t *p) { uint32_t u = rd32(p); float f; memcpy(&f, &u, 4); return f; }

loc_err_t loc_map_load(const uint8_t *blob, size_t len, loc_map_kind_t expect, loc_map_t *out) {
    if (!blob || len < HEADER_SIZE) return LOC_ERR_SIZE;
    if (((uintptr_t)blob & 3u) != 0) return LOC_ERR_ALIGN;
    if (memcmp(blob, "LOCM", 4) != 0 || rd16(blob + 4) != 1) return LOC_ERR_MAGIC;
    loc_map_t m = {0};
    m.kind = (loc_map_kind_t)rd16(blob + 6);
    m.res = rdf(blob + 8);
    m.x0 = rdf(blob + 12);
    m.y0 = rdf(blob + 16);
    m.w = rd16(blob + 20);
    m.h = rd16(blob + 22);
    m.count = rd32(blob + 24);
    m.sigma = rdf(blob + 28);
    uint32_t payload_len = rd32(blob + 32), crc = rd32(blob + 36);
    if (m.kind != expect) return LOC_ERR_KIND;
    if (len - HEADER_SIZE != payload_len) return LOC_ERR_SIZE;
    const uint8_t *payload = blob + HEADER_SIZE;
    if (loc_crc32(payload, payload_len) != crc) return LOC_ERR_CRC;
    if (!(m.res > 0.0f) || m.w == 0 || m.h == 0) return LOC_ERR_CONTENT;
    size_t cells = (size_t)m.w * m.h;

    switch (m.kind) {
    case LOC_MAP_NDT:
        if (payload_len != m.count * 20u + 4u * cells * 2u) return LOC_ERR_SIZE;
        m.cells = (const float *)payload;
        m.grids = (const int16_t *)(payload + m.count * 20u);
        for (size_t i = 0; i < 4 * cells; i++)
            if (m.grids[i] < -1 || m.grids[i] >= (int32_t)m.count) return LOC_ERR_CONTENT;
        break;
    case LOC_MAP_ICP:
        if (payload_len != m.count * 16u + (cells + 1) * 4u) return LOC_ERR_SIZE;
        m.points = (const float *)payload;
        m.starts = (const uint32_t *)(payload + m.count * 16u);
        if (m.starts[0] != 0 || m.starts[cells] != m.count) return LOC_ERR_CONTENT;
        for (size_t i = 0; i < cells; i++)
            if (m.starts[i] > m.starts[i + 1]) return LOC_ERR_CONTENT;
        break;
    case LOC_MAP_FIELD:
        if (payload_len != cells) return LOC_ERR_SIZE;
        m.field = payload;
        break;
    default:
        return LOC_ERR_KIND;
    }
    *out = m;
    return LOC_OK;
}

const char *loc_err_name(loc_err_t err) {
    switch (err) {
    case LOC_OK: return "ok";
    case LOC_ERR_SIZE: return "size";
    case LOC_ERR_MAGIC: return "magic/version";
    case LOC_ERR_KIND: return "wrong map kind";
    case LOC_ERR_CRC: return "crc";
    case LOC_ERR_ALIGN: return "alignment";
    case LOC_ERR_CONTENT: return "content";
    }
    return "?";
}
