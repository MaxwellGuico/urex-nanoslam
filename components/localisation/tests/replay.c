/* Replay a flight log through the onboard localisation, as main/loc_task.c runs it.
 *
 *   loc_replay <method> <map.bin> <scans.bin>   > out.csv
 *
 * scans.bin is written by laptop/localisation/replay.py from a run's
 * records.csv + scans.npz. Same code as onboard: scan -> body points
 * (nanoslam scan.c), init in the first settled hover (loc_init), gate
 * (loc_gate), matcher (localise). Odometry is the one logged onboard. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "loc_gate.h"
#include "loc_init.h"
#include "loc_odom.h"
#include "localise.h"
#include "map_loader.h"
#include "scan.h"

#define PHASE_DWELL 5
#define REC_INIT_STACK 0x20   /* main/loc_upload.h LOC_REC_INIT_STACK */

#pragma pack(push, 1)
typedef struct {
    char magic[4];          /* "LRPL" */
    uint32_t count;
    uint32_t columns;
    float sensor_yaw[SCAN_NUM_DIRS];
    float sensor_offset;
    float start[3];
    uint32_t has_stack_flags;   /* log marks the stacked scans; else use the end of the corner-0 hover */
} replay_header_t;

typedef struct {
    uint64_t t_us;
    float odom[3], ekf[3], first[3];
    uint8_t phase, corner, flags, pad;
    float motion[SCAN_NUM_FRAMES][3];
    int16_t dists[SCAN_NUM_FRAMES][SCAN_NUM_DIRS][SCAN_NUM_COLS];
} replay_record_t;
#pragma pack(pop)

static uint8_t *read_all(const char *path, size_t *len) {
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "cannot open %s\n", path); exit(1); }
    fseek(f, 0, SEEK_END);
    *len = (size_t)ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *b = malloc(*len);
    if (fread(b, 1, *len, f) != *len) { fprintf(stderr, "short read %s\n", path); exit(1); }
    fclose(f);
    return b;
}

static int body_points(const replay_record_t *r, loc_pt_t *out) {
    static scan_t scan;
    static uint8_t buf[POINTS_SIZEOF(POINTS_IN_SCAN)];
    icp_points_t *pts = (icp_points_t *)buf;
    for (int f = 0; f < SCAN_NUM_FRAMES; f++) {
        scan.frames[f].dx = r->motion[f][0];
        scan.frames[f].dy = r->motion[f][1];
        scan.frames[f].dyaw = r->motion[f][2];
        memcpy(scan.frames[f].dists, r->dists[f], sizeof scan.frames[f].dists);
    }
    scan_extract_points(&scan, r->first[0], r->first[1], r->first[2], pts);
    const scan_frame_t *last = &scan.frames[SCAN_NUM_FRAMES - 1];
    loc_pose_t ref = { r->first[0] + last->dx, r->first[1] + last->dy, r->first[2] + last->dyaw };
    loc_pose_t inv = loc_inverse(ref);
    int n = 0;
    for (size_t k = 0; k < pts->num && n < LOC_MAX_POINTS; k++) {
        loc_pose_t p = loc_compose(inv, (loc_pose_t){ pts->items[k].x, pts->items[k].y, 0 });
        out[n++] = (loc_pt_t){ p.x, p.y };
    }
    return n;
}

int main(int argc, char **argv) {
    if (argc != 4 && argc != 5) {
        fprintf(stderr, "usage: loc_replay ndt|icp|mcl|amcl map.bin scans.bin [indep.bin]\n"
                        "  indep.bin: independent odometry per scan (count x {x, y, yaw, path} float32),\n"
                        "  from replay.py --ulog; turns on loc_gate's independent-odometry check\n");
        return 2;
    }
    loc_method_t method; loc_map_kind_t kind;
    if (!strcmp(argv[1], "ndt")) { method = LOC_METHOD_NDT; kind = LOC_MAP_NDT; }
    else if (!strcmp(argv[1], "icp")) { method = LOC_METHOD_ICP; kind = LOC_MAP_ICP; }
    else if (!strcmp(argv[1], "mcl")) { method = LOC_METHOD_MCL; kind = LOC_MAP_FIELD; }
    else if (!strcmp(argv[1], "amcl")) { method = LOC_METHOD_AMCL; kind = LOC_MAP_FIELD; }
    else { fprintf(stderr, "unknown method %s\n", argv[1]); return 2; }

    size_t map_len, log_len;
    uint8_t *map_blob = read_all(argv[2], &map_len);
    loc_map_t map;
    loc_err_t err = loc_map_load(map_blob, map_len, kind, &map);
    if (err == LOC_OK) err = loc_init(method, &map);
    if (err != LOC_OK) { fprintf(stderr, "map %s: error %d\n", argv[2], err); return 1; }

    uint8_t *log = read_all(argv[3], &log_len);
    const replay_header_t *h = (const replay_header_t *)log;
    if (log_len < sizeof *h || memcmp(h->magic, "LRPL", 4) ||
        log_len != sizeof *h + (size_t)h->count * sizeof(replay_record_t)) {
        fprintf(stderr, "bad scans file %s\n", argv[3]);
        return 1;
    }
    const replay_record_t *recs = (const replay_record_t *)(log + sizeof *h);
    loc_indep_t *indep = NULL;
    bool indep_ok = false;
    if (argc == 5) {
        size_t ilen;
        float *iv = (float *)read_all(argv[4], &ilen);
        if (ilen != (size_t)h->count * 4 * sizeof(float)) { fprintf(stderr, "bad indep file %s\n", argv[4]); return 1; }
        indep = calloc(h->count, sizeof *indep);
        for (uint32_t i = 0; i < h->count; i++)
            indep[i] = (loc_indep_t){ { iv[4 * i], iv[4 * i + 1], iv[4 * i + 2] }, iv[4 * i + 3] };
        indep_ok = true;
    }
    scan_set_geometry(h->sensor_yaw, h->sensor_offset);
    scan_set_columns((int)h->columns);
    loc_pose_t start = { h->start[0], h->start[1], h->start[2] };

    /* Old logs: stack the last LOC_INIT_SCANS scans of the corner-0 hover */
    int hover_end = -1;
    for (uint32_t i = 0; i < h->count; i++)
        if (recs[i].phase == PHASE_DWELL && recs[i].corner == 0) hover_end = (int)i;

    loc_gate_t gate;
    loc_gate_cfg_t cfg = loc_gate_default();
    static loc_init_stack_t stack;
    loc_init_stack_reset(&stack);
    bool init_ok = false;
    loc_pose_t odom_at_arm = { recs[0].odom[0], recs[0].odom[1], recs[0].odom[2] };
    loc_pose_t prev = odom_at_arm;
    static loc_pt_t body[LOC_MAX_POINTS];

    printf("i,t,phase,corner,ekf_x,ekf_y,ekf_yaw,odom_x,odom_y,odom_yaw,guess_x,guess_y,guess_yaw,"
           "x,y,yaw,status,score,n,accept,sent,init\n");
    for (uint32_t i = 0; i < h->count; i++) {
        const replay_record_t *r = &recs[i];
        loc_pose_t odom = { r->odom[0], r->odom[1], r->odom[2] };
        loc_pose_t delta = i ? loc_odom_delta(prev, odom) : (loc_pose_t){0};
        prev = odom;
        int n = body_points(r, body);
        loc_result_t res;
        memset(&res, 0, sizeof res);
        loc_pose_t guess = {0};
        bool sent = false;
        int init_flag = 0;
        double t = (double)(r->t_us - recs[0].t_us) / 1e6;

        if (!init_ok) {
            bool stacking = h->has_stack_flags ? (r->flags & REC_INIT_STACK) != 0
                                               : ((int)i > hover_end - LOC_INIT_SCANS && (int)i <= hover_end);
            res.status = LOC_ST_WAIT_INIT;
            if (stacking) {
                loc_init_stack_add(&stack, body, n, odom);
                init_flag = 1;
                if (loc_init_stack_full(&stack)) {
                    loc_pose_t prior = loc_compose(start, loc_odom_delta(odom_at_arm, stack.last_odom));
                    loc_init_result_t ir;
                    loc_init_search(&stack, prior, 12345u, &ir);
                    fprintf(stderr, "%s init at t=%.1f: %s, %u/%u candidates accepted, prior (%.3f, %.3f, %.1f) "
                            "-> (%.3f, %.3f, %.1f) score %.2f, %d points\n",
                            argv[1], t, ir.ok ? "ok" : "FAILED", ir.accepted, ir.candidates,
                            prior.x, prior.y, prior.yaw * 57.29578f, ir.pose.x, ir.pose.y,
                            ir.pose.yaw * 57.29578f, ir.score, stack.n);
                    init_flag = 2;
                    if (ir.ok) {
                        init_ok = true;
                        loc_gate_init(&gate, loc_compose(ir.pose, loc_inverse(stack.last_odom)), r->t_us, true);
                        res.pose = ir.pose; res.score = ir.score; res.status = LOC_ST_OK; res.accept = true;
                    }
                    loc_init_stack_reset(&stack);
                }
            }
        } else {
            guess = loc_gate_guess(&gate, odom);
            loc_localise(body, n, guess, delta, &res);
            sent = loc_gate_update(&gate, &cfg, odom, indep_ok ? &indep[i] : NULL, &res, r->t_us);
            if ((method == LOC_METHOD_MCL || method == LOC_METHOD_AMCL) && loc_gate_should_reseed(&gate))
                loc_reset(guess, LOC_GATE_RESEED_XY_M, LOC_GATE_RESEED_YAW_RAD, 777u + i);
        }
        printf("%u,%.3f,%u,%u,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%s,%.3f,%d,%d,%d,%d\n",
               i, t, r->phase, r->corner, r->ekf[0], r->ekf[1], r->ekf[2], odom.x, odom.y, odom.yaw,
               guess.x, guess.y, guess.yaw, res.pose.x, res.pose.y, res.pose.yaw,
               loc_status_name(res.status),
               res.score, n, res.accept, sent, init_flag);
    }
    if (!init_ok) fprintf(stderr, "%s: init never succeeded\n", argv[1]);
    return 0;
}
