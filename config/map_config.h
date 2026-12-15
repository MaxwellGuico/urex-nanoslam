/*
 * Map settings: the one file to edit to change the map resolution.
 *
 * To go from 5 cm to 50 cm cells, change MAP_RES_M below from 0.05f to 0.50f
 * and rebuild. Nothing else needs editing; everything below is either in
 * metres (so it does not depend on the cell size) or computed from MAP_RES_M.
 *
 * Who reads this file
 *   - Onboard merged map (components/teammerge/tm_map.c). Memory is one byte
 *     per cell: MAP_CELLS_N * MAP_CELLS_E bytes, allocated at start-up in
 *     PSRAM. 22 x 22 m: 5 cm = 194 KB, 10 cm = 48 KB, 50 cm = 2 KB.
 *   - Laptop maps: laptop/nanoslam_receive.py and laptop/make_occupancy_grid.py
 *     take their --resolution default from MAP_RES_M (parsed by
 *     laptop/map_config.py). --resolution on the command line still wins.
 *   - Simulator glue (sim/teammerge_sim.py) through the compiled library.
 *
 * Resolution only changes how finely the recorded map is drawn. Scan matching
 * and the drone-to-drone alignment use the raw ToF points, so a coarser map
 * does not make the merge less accurate; walls just become thicker blocks.
 *
 * Cell sizes that are NOT the map resolution (leave them when changing it):
 *   - ICP point thinning, 3 cm: VOXEL_M in components/nanoslam/icp/icp_line.c
 *     and voxel_points() in laptop/offline_slam.py. Matching accuracy depends
 *     on it; at 50 cm almost every wall would collapse to one point.
 *   - Exploration breadcrumbs, 10 cm: cell_size in laptop/crumb_store.py
 *     (where drones have already flown, used to pick new goals).
 *
 * Only #define lines of the form "#define NAME number" are read by Python:
 * keep values as plain numbers (an optional f suffix is fine).
 */

#ifndef MAP_CONFIG_H
#define MAP_CONFIG_H

/* ---- Resolution --------------------------------------------------------- */

/* Cell size in metres (0.05 = 5 cm, 0.10 = 10 cm, 0.50 = 50 cm) */
#define MAP_RES_M               0.50f

/* ---- Area covered by the onboard merged map (metres, NED) --------------- */

/* South-west corner of the map in the shared start frame, and its size.
 * The SAFMC field is 18 x 18 m; 2 m of margin on each side. */
#define MAP_ORIGIN_N_M          (-2.0f)
#define MAP_ORIGIN_E_M          (-2.0f)
#define MAP_SIZE_N_M            22.0f
#define MAP_SIZE_E_M            22.0f

/* ---- How evidence accumulates (per cell, independent of resolution) ---- */

/* Log-odds added when a beam ends in a cell / passes through it. Stored as
 * int8 in tenths, so 0.85 -> 8 and the clamp of 5.0 -> 50. */
#define MAP_HIT_LOGODDS         0.85f
#define MAP_MISS_LOGODDS        (-0.40f)
#define MAP_CLAMP_LOGODDS       5.0f
/* Cell states when exported: wall above p = 0.65, free below p = 0.196 (as
 * laptop/make_occupancy_grid.py) */
#define MAP_OCCUPIED_P          0.65f
#define MAP_FREE_P              0.196f
/* A "no target" beam (nothing within 2.5 m) clears free space this far */
#define MAP_CLEAR_RANGE_M       2.5f

/* ---- Derived (do not edit) ---------------------------------------------- */

#define MAP_CELLS_N             ((int)(MAP_SIZE_N_M / MAP_RES_M + 0.5f))
#define MAP_CELLS_E             ((int)(MAP_SIZE_E_M / MAP_RES_M + 0.5f))

#endif /* MAP_CONFIG_H */
