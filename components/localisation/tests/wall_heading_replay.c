/* Replay a flight through wall_heading.c, the way main/head_task.c runs it, for the
 * parity check against laptop/localisation/wall_heading.py (--export / --check-c).
 *
 *   wall_heading_replay <file.whin>  > out.csv     (stderr: "refs N: a b ...")
 *
 * WHIN (little-endian): char magic[4] = "WHIN"; uint32 n; float hover0, hover1, land;
 *   n x { double t_s; float psi_deg; uint8 sensor, pad[3]; int16 dist[64]; uint8 status[64]; }
 * psi_deg = odometry heading at the frame time. Output: one row per frame after the
 * hover (up to land) that gives a wall segment: t, corr_deg, rate_dps, matched. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "wall_heading.h"

/* nominal + measured offset, as main/tof_task.c (TOF_FRONT_SENSOR_IDX 1, TOF_RING_CAL) */
static const float CAL_DEG[8] = { 3.66f, 3.80f, 3.13f, 2.51f, 3.53f, 3.25f, 1.12f, 2.91f };
static float sensor_yaw_deg(int s) { return (float)(((1 - s) * 45 % 360 + 360) % 360) + CAL_DEG[s]; }

#pragma pack(push, 1)
typedef struct { double t_s; float psi_deg; uint8_t sensor, pad[3]; int16_t dist[64]; uint8_t status[64]; } rec_t;
#pragma pack(pop)

int main(int argc, char **argv) {
    if (argc != 2) { fprintf(stderr, "usage: wall_heading_replay <file.whin>\n"); return 2; }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 1; }
    char magic[4];
    uint32_t n;
    float hover0, hover1, land;
    if (fread(magic, 1, 4, f) != 4 || memcmp(magic, "WHIN", 4) || fread(&n, 4, 1, f) != 1 ||
        fread(&hover0, 4, 1, f) != 1 || fread(&hover1, 4, 1, f) != 1 || fread(&land, 4, 1, f) != 1) {
        fprintf(stderr, "not a WHIN file\n");
        return 1;
    }
    wh_cfg_t cfg = wh_default_cfg();
    wh_t w;
    wh_init(&w, &cfg);
    bool seeded = false;
    printf("t,corr_deg,rate_dps,matched\n");
    for (uint32_t i = 0; i < n; i++) {
        rec_t r;
        if (fread(&r, sizeof r, 1, f) != 1) { fprintf(stderr, "truncated at frame %u\n", i); return 1; }
        if (r.sensor > 7) continue;
        if (!seeded && r.t_s > hover1) {           /* the hover is over: references, filter starts */
            wh_seed_finish(&w);
            wh_advance(&w, hover1);
            seeded = true;
        }
        wh_segment_t s;
        if (!wh_segment(r.dist, r.status, sensor_yaw_deg(r.sensor), &s)) continue;
        if (!seeded) {
            if (r.t_s >= hover0 + 0.5 && r.t_s <= hover1) wh_seed_add(&w, s.dir_deg + r.psi_deg);
            continue;
        }
        if (r.t_s > land) continue;
        bool m = wh_observe(&w, r.t_s, s.dir_deg + r.psi_deg, NULL);
        printf("%.6f,%.6f,%.7f,%d\n", r.t_s, w.corr_deg, w.rate_dps, m ? 1 : 0);
    }
    fclose(f);
    fprintf(stderr, "refs %d:", w.nref);
    for (int k = 0; k < w.nref; k++) fprintf(stderr, " %.2f(%d)", w.ref_deg[k], w.ref_n[k]);
    fprintf(stderr, "  matched %u of %u\n", (unsigned)w.matched, (unsigned)w.seen);
    return 0;
}
