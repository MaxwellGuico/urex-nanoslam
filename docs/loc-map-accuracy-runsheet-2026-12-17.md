# Map accuracy test: run sheet (drone 6, Vicon room, 17 Dec 2026)

**Question:** does an inaccurate map still get the drone to the victim, and which localisation method copes best?
Same targets for every block. Blocks are ordered to minimise PX4 parameter changes; each row is one firmware flash.

| Block | PX4 | ESP build (`build-experiments/…`) | Map | Why |
|---|---|---|---|---|
| 1 Flow only | `EKF2_EV_CTRL` 0 | `rectangle-8x8_15-loc-mcl-viconroom-start-d6` | logged only | baseline: no correction |
| 2 Wall heading | `EKF2_EV_CTRL` 8, `EKF2_EVA_NOISE` 0.05 | `rectangle-8x8_15-head-d6` | none | heading fixed from walls, no map: is a map needed at all? |
| 3 MCL, accurate map | `urex-drone-loc-ev-on-v116.params` (EV_CTRL 9, EVA_NOISE 0.32) | `rectangle-8x8_15-loc-mcl-viconroom-start-d6` | Vicon-room tape map | best case |
| 4 MCL, inaccurate map | same as 3 | `rectangle-8x8_15-loc-mcl-vicon10run2-startmap-d6b` | 10 Dec SLAM map | the main question |
| 5 AMCL, inaccurate map | same as 3 | `rectangle-8x8_15-loc-amcl-vicon10run2-startmap-d6b` | 10 Dec SLAM map | particle count adapts, recovers when lost |
| 6 ICP, inaccurate map | same as 3 | `rectangle-8x8_15-loc-icp-vicon10run2-startmap-d6b` | 10 Dec SLAM map | Max's request; weakest in replay (30 cm), never flown fused: fly last, pilot ready |
| (optional) AMCL / ICP, accurate map | same as 3 | `…-loc-amcl-viconroom-start-d6`, `…-loc-icp-viconroom-start-d6` | tape map | only if time is left |

NDT is left out: it matched 23 % of scans on 8 Dec and was as weak as ICP in replay (31 cm).
Every fused flight's onboard log also holds its raw scans: `laptop/localisation/replay.py` can afterwards run all four
methods on any flight (no extra flying) and score them against Vicon.

One round = 6 blocks × 3 targets = 18 flights. Do a second round (order of targets swapped) if time allows.

## Targets (measured with Vicon, 17 Dec 14:55)

Start box: 1.5 m from both walls; Vicon (−2.621, +3.718) for drone 6 (`safmc_drone2`).
Positions below are the crosses as Vicon measured them (not the tape distances: T1 is 3.99 m forward, not 4.5).
SLAM-map numbers: where the 10 Dec map would place each cross, estimated from the mapping flight's error nearby.
`results/mapping/8x8_15hz_run2_20261210_165524_axial/loc_targets_vicon_20261217.json`.

| Target | Vicon (x, y) | `--target FWD RIGHT` blocks 1–2 | `--target-map` block 3 (accurate map) | `--target-map` blocks 4–6 (SLAM map) | SLAM map error | Mapping path nearest |
|---|---|---|---|---|---|---|
| T1 | (+1.369, +2.668) | 3.990 1.050 | 4.498 1.077 | 4.663 0.961 | 0.18 m | 1.01 m |
| T2 | (−2.600, +0.723) | 0.021 2.995 | 0.529 3.022 | 0.887 3.076 | 0.34 m | 0.85 m |
| T3 | (−1.159, +2.177) | 1.462 1.541 | 1.970 1.568 | 2.521 1.591 | 0.54 m (uncertain) | 1.80 m |

- Blocks 1–2 use `--target` (relative to the takeoff spot), no `--sdkconfig`.
- Blocks 3–6 use `--target-map` with that block's `--sdkconfig`.
- T3: the mapping flight never came within 1.8 m, so its SLAM-map number is an estimate; no wall within 2.5 m of it.
- T1: 2.5 m from the far wall and the left wall, at the edge of ToF range.

## Before flying

1. **Laptop:** on hotspot `AR`, address 10.25.87.42 (`ipconfig getifaddr en0`). UDP 5005–5009 allowed.
2. **QGC (drone 6):**
   - Parameters → Tools → Save to file: `px4-backup/drone6-20261217.params`.
   - Firmware is `…20261215b`. `MAV_SYS_ID` = **1** (the ESP only talks to system 1).
   - Check that the sensor #1 TOUT is gone or understood.
   - Block 1: `EKF2_EV_CTRL` 0, reboot.
3. **Build and flash** (Mac terminal):
   ```
   cd ~/cde1302/urex-nanoslam
   . ~/.espressif/tools/activate_idf_v6.0.2.sh
   idf.py -B build-experiments/rectangle-8x8_15-loc-mcl-viconroom-start-d6 -D SDKCONFIG=build-experiments/rectangle-8x8_15-loc-mcl-viconroom-start-d6/sdkconfig -p PORT flash monitor
   ```
4. **Vicon:** `safmc_drone2` tracked. Start the logger for the session: `python3 laptop/vicon/vicon_logger.py`.
5. **Start box:** 1.5 m from the wall behind the nose and 1.5 m from the bottom wall, nose along the bottom wall towards the left wall (Max's `start_box_1p5m`). Put drone 6 there: Vicon should read about (−2.63, +3.75). If it is more than ~10 cm off, the Vicon frame has moved: tape the crosses from the start box (fwd, right column) instead.
6. **Crosses:** done, measured with Vicon (table above). Live check: `python3 laptop/vicon/vicon_where.py --start -2.621 3.718`.
7. **Bench check, props off, in the start box:** the monitor shows `loc: mcl ready: map viconroom_field5.bin …`. Real init only happens in the first hover, so on the bench just check that the ToF sensors are all fresh and nothing is rejected.

## Each flight

1. Drone in the start box, nose aligned (straight edge along the bottom wall). Power on.
2. Preview, then fly (example: block 3, T1):
   ```
   python3 laptop/run_experiment.py --mode goto --target-map 4.498 1.077 --sdkconfig build-experiments/rectangle-8x8_15-loc-mcl-viconroom-start-d6/sdkconfig --drone-id 6
   python3 laptop/run_experiment.py --mode goto --target-map 4.498 1.077 --sdkconfig build-experiments/rectangle-8x8_15-loc-mcl-viconroom-start-d6/sdkconfig --drone-id 6 --execute
   ```
   - Blocks 1–2: `--target FWD RIGHT` (column "blocks 1–2"), no `--sdkconfig`.
   - Block 3: the "accurate map" `--target-map` numbers with the `loc-mcl-viconroom-start-d6` `--sdkconfig`.
   - Blocks 4–6: the "SLAM map" `--target-map` numbers with that block's own `--sdkconfig`.
3. The drone hovers 6 s (localisation init), flies straight to the target, hovers 5 s, lands.
   **Pilot ready to take over** in blocks 2–6: a wrong fix moves EKF2 and the drone follows.
4. After landing: measure the drone centre against the cross, forward and sideways (cm). Note any skid.
   The localisation log arrives in `results/localisation/mcl/…` by itself.
5. Write a row: block, target, run folder, offset (fwd, right), skid, notes.

Order: T1, T2, T3, then again (2 per target per block, 18 flights). Swap the order in the second round.

## Pass and scoring
- Scored as in the competition: the landed drone must lie fully inside a 2 × 2 m zone centred on the cross, i.e. its centre within ~0.87 m.
- Report median and worst landed error per block, and the share under 0.5 m.
- The claim holds if block 4 ≈ block 3 and both are well inside 0.87 m. If block 4's error grows with the map error (T1 → T2 → T3), map accuracy does matter.
- If block 2 (wall heading, no map) is already inside 0.87 m, the map adds little for reaching a target in a room this size.
- Methods: compare blocks 4–6 (same map) and the offline replays.

## After the session
Restore `EKF2_EV_CTRL` 8 / `EKF2_EVA_NOISE` 0.05 if wall heading is next. Then replay every flight through all four methods: `laptop/localisation/replay.py`.
