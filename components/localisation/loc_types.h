#pragma once
/* Shared types for onboard localisation. Every pose and point is in PX4 NED:
 * x = north, y = east (metres), yaw clockwise from north (radians); body
 * points are x forward, y right. */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <math.h>

typedef struct { float x, y, yaw; } loc_pose_t;
typedef struct { float x, y; } loc_pt_t;

typedef enum {
    LOC_MAP_NDT = 1,    /* 0.5 m Gaussian cells, four shifted grids */
    LOC_MAP_ICP = 2,    /* points + line normals, bucketed */
    LOC_MAP_FIELD = 3,  /* likelihood field, u8 */
} loc_map_kind_t;

typedef enum {
    LOC_OK = 0,
    LOC_ERR_SIZE = -1,    /* blob shorter than its header or payload */
    LOC_ERR_MAGIC = -2,   /* not a version-1 "LOCM" blob */
    LOC_ERR_KIND = -3,    /* map for another method */
    LOC_ERR_CRC = -4,
    LOC_ERR_ALIGN = -5,   /* blob not 4-byte aligned: copy it to the heap first */
    LOC_ERR_CONTENT = -6, /* index out of range / inconsistent counts */
} loc_err_t;

/* A loaded map: pointers into the blob (no copy). Layout: laptop/localisation/map_blob.py */
typedef struct {
    loc_map_kind_t kind;
    float res;              /* cell / bucket size, m */
    float x0, y0;           /* grid origin */
    uint16_t w, h;          /* index = j*w + i */
    uint32_t count;         /* NDT cells or ICP points */
    float sigma;            /* field sigma, m */
    const float *cells;     /* NDT: count x {mean_x, mean_y, info_xx, info_xy, info_yy} */
    const int16_t *grids;   /* NDT: 4 x w*h cell index, -1 empty; grid k shifted by NDT shift k */
    const float *points;    /* ICP: count x {px, py, nx, ny}; normal (0,0) = unusable */
    const uint32_t *starts; /* ICP: w*h+1 offsets into points per bucket */
    const uint8_t *field;   /* FIELD: w*h, 255 = on a map point */
} loc_map_t;

static inline float loc_wrap(float a) {
    const float pi = 3.14159265358979f;
    while (a > pi) a -= 2.0f * pi;
    while (a < -pi) a += 2.0f * pi;
    return a;
}

/* a (+) b: pose b expressed in a's frame, composed into the outer frame */
static inline loc_pose_t loc_compose(loc_pose_t a, loc_pose_t b) {
    float c = cosf(a.yaw), s = sinf(a.yaw);
    return (loc_pose_t){ a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, loc_wrap(a.yaw + b.yaw) };
}

static inline loc_pose_t loc_inverse(loc_pose_t a) {
    float c = cosf(a.yaw), s = sinf(a.yaw);
    return (loc_pose_t){ -(c * a.x + s * a.y), -(-s * a.x + c * a.y), loc_wrap(-a.yaw) };
}
