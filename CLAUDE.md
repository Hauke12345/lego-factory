# Instructions for an AI picking up this project

Read this first if the original workspace is gone. Everything (robots, stations, lines, previews) is generated from the
Python in `src/`; nothing important lives outside this repo except the public LDraw library.

## 1. Rebuild the environment
1. Run `./setup.sh` (Linux). It installs `bpy==5.2.3` (Blender as a Python module), numpy, scipy, Pillow, matplotlib,
   OpenCV, imageio, ffmpeg; downloads the LDraw `complete.zip` to `/home/claude/ldraw/lib/complete/ldraw`; copies
   `ldcad-shadow/` to `/home/claude/ldraw/shadow`; links `src/` to `/home/claude/scripts`.
2. Paths are hard-coded (`ldr.py`: ROOT, SHADOW, CACHE; preview scripts insert `/home/claude/scripts`). Keep that
   layout rather than refactoring, or change the constants in `ldr.py` first.
3. Smoke test (takes ~3 min, builds ~8300 parts):
   ```
   cd /home/claude/scripts && python3 -c "import line3, lcheck; lcheck.run(line3.build(line3.cycle(14/41, 'builder')))"
   ```
   Expected: `CLASHES 0`, `BAD FITS 0`. The only acceptable "unconnected" lines are bodies of loose parts held by
   tooling (`spart*`, `part*`, `unit*` falling apart into separate pieces) and `frame falls apart` (ground stacks).
4. If the LDraw library version differs and a part is missing, look for the renamed part number in the library
   (e.g. `3794b` vs `3794`) — do not substitute a different-shaped part.

## 2. What the project is (user's rules — keep them)
- Video of a self-replicating LEGO world: robots build the factory, the factory builds robots. No humans.
- Real LDraw parts only, physically correct interactions, every motor/sensor powered by a hub (Boost/Move Hub 26910,
  Boost motor 26913), cables plugged by the machines.
- ALWAYS check for intersecting parts and broken connections (`lcheck.py`) at many time points before showing anything.
- All inputs arrive by transport (rail or belt). Guess interaction values; don't ask the user for them.
- Previews in Blender Workbench (fast); final film in Cycles.
- Never put the user's private email in anything public; commit as `Hauke12345 <Hauke12345@users.noreply.github.com>`.
- Work step by step, build stations rather than theorise, show results as preview videos + still sheets.

## 3. Conventions
- Units: LDraw LDU, y points DOWN (-y is up). Blender coords = (x, -z, -y) * 0.0004 (`lblend.M_bl`).
- Baseplates 3811 at y 0; 640-LDU cells, centres x ≡ 320, z ≡ 330 (mod 640) → world studs at x ≡ 10, z ≡ 0 (mod 20).
  Check stud parity for every ground-standing part (this bit us: off-by-10 columns clash with baseplate studs).
- Technic hole heights above the baseplate: ≡ 2 (mod 8) (-14 - 8n); from a wagon deck top (-92): ≡ 6 (mod 8).
- Part frames: bricks/plates origin at the top face, extend +y; axles/pins along local x, centred; gears/bushes axis local z;
  liftarms: length local z, holes along local y.
- Robot frame (worker2): x right, y down, z back. `asm2.core_M0(px)` maps robot → lane-canonical
  (x_c = px - 211 - y_r, y_c = -250 + z_r, z_c = -x_r).
- Lanes/carts: `rails.py`. A cart is built in its canonical frame (x along the lane) and placed with
  `rails.cart(lane, s, build, sx0, body, tag)`; `tline.cart_G(lane, s, zc)` gives canonical → world.
- Side B of every line is the mirror of side A: build A in canonical, conjugate with `tline.MIR` (z → -z), place with
  `cart_G(..., zc * sg)` (sg = -1 on side B — using A's zc on B was a real bug). Parts lopsided along local z
  (tread links, motors, hubs) need an extra `R('y', 180)` after conjugation (`tline._bflip`).
- Bodies: every part has a `body`; moving groups get their own body and an entry in `lcheck.RESTING` saying why they
  may be unattached (resting, sliding, hanging).

## 4. Code map (`src/`)
- `ldr.py` part loader + LDCad snaps · `lcheck.py` clash/fit/gear checker (`run(P)`) · `lsweep.py` sweeps a cycle.
- Robots: `worker2.py` (core, track units trackL/trackR, head; `track_path()` gives the 34-link chain loop),
  `mods.py`, `lowmods.py`, `periph.py`, `tug.py`.
- Final assembly line: `line3.py` (`PHASES`, `cycle(t, cfg)`, `build(st)`; configs `builder` and `tug`), `asm2.py`
  (track-unit cell, crank pusher `asm2.pusher`), `cell.py`, `shoulder.py`, `rails.py`.
- Track-unit line: `tline.py` (build wagon visits S0..S4, supply train S0..S5 + loco, timeline `state()`, refill table
  `REF`), `tunit.py` (build/supply wagons and their tooling).
- Chain station: `chainst.py` (tilting table in robot frame; idler z -80 and drive stub driven together 1:1 by 16T gears at x 28 and a
  25-link 3711 chain over three bush rollers `CC_ID`; guide posts `GUIDES`, the three in `LOW` are shorter so they clear the finished
  chain while tilting; `chain_links(n, adv)`, `head_bends/head_links` replay the recorded closing motion `fork_motion.npz`),
  `closer.py` (ground tools: closing fork = finger + jaw on one swinging lever, tile ledge + hook rail bridging belt and table,
  crank-driven link feeder with a hanging flag as one-way pawl), `cstation.py` (hinge, tilt hub, link belt, queue, `state(u)`,
  `build_canon()`); placed from `tline.build_side`. Tread links run clips-first (`worker2.link_flip`).
- Kit press: `kitst.py` (motor and sensor kits stacked top part first by a rack-driven ram, parts train on lane N, transfer onto the kit
  wagon's fork; `state(kind, w)`, `station(side, st)`). In the line it sits at the kit wagons' stop on the K lead-in (`S_STOP`); the
  loaded wagon waits at `S_WAITK`. K lead-in shifted to x 2720 so that ground parts there meet the stud grid.
- `sweep_chain.py CFG t ...`: clash check of only the station region of the full line (~7 s per time point instead of ~4 min).
- Film: `filmS.py SHOT OUT.blend` writes a Cycles scene per shot, rendered with github.com/Hauke12345/WarpKernel.
- Physics checks (`sim/closing/fork_sim.py`: closing fork, writes `fork_motion.npz`; `sim/closing/straight.py`: link 34 on the real meshes; MuJoCo 4, `pip install mujoco`, render with `MUJOCO_GL=egl`): `sim/sync_sim.py MODE OUT.npz` (drive
  test, MODE sync|single; results `sim/s_sync.png`, `sim/s_single.png`), `sim/close_sim*.py` (closing-step tests).
- Robot BOM: `bom.py` (hierarchical BOM of builder and tug down to single parts, checked against the 3D models; works without
  the LDraw library), `bom_sheet.py` (workbook `bom/robot_bom.xlsx`), `sim/robot_joints.py` (which part holds which).
- Previews: `prev3.py` (final line), `prevT.py` (unit line), `prevC.py` (chain station) + `*_post.py` (captions, ffmpeg).
  Example: `python3 prevC.py OUT 246 0 123 & python3 prevC.py OUT 246 123 246; python3 prevC_post.py OUT out.mp4 6`.
- Other files (`bridge*`, `bscene.py`, `sfm.py`, `film*.py`, `fem*.py`, …) belong to the user's earlier bridge/film
  projects and to older factory iterations (`line1/line2`, `worker.py`); not needed for the current line.

## 5. Status (2026-12-23)
Chain station finished: builds sprockets + 34 links into a CLOSED chain and hands it to wagon S4; swept over the cycle on both sides,
0 clashes / 0 bad fits. Closing: a fork bends the free head's joints to their ~12 deg stops, link 34 goes straight in like every other
link, the fork's jaw presses the head's hooks over its pins (physics-tested: friction 0.1-0.4, joint friction 0-2 N mm, stop 10-14 deg).
Drive: two driven sprockets are enough (sync_sim modes sync/two/twob/single; an earlier model had a far too heavy dummy inertia on
free sprockets, so "5 links behind" for one sprocket is wrong: it is about 2).
Kit press (new): both shoulder kits stacked from device + plates + brick, in the line for the builder, 82 time points, 0 clashes.
NOT physics-tested: press forces, clutch grip (4 studs at the head against 8+ elsewhere), links crossing the ledge, the flag pawl.
Sampling lesson: 0.5 s steps missed two collisions during the fast table tilt; use <= 0.08 s there.
Still delivered ready-made: brick with its three pins, device with folded and clamped cable, floor-sensor and hook modules (their joints
need redesign first, see below), restocking of all parts trains.
LDraw 2303 (Ubuntu package) lacks 38340: no clash geometry for the bogie wheels, `filmS.py` draws a stand-in.

### Robots from single parts (2026-12-23)
Goal set by the user: the line builds the robots from individual parts. 118 parts per robot, 14 modules. Track units (88 of
118 parts) and the stacking of the two shoulder kits happen on the line; floor-sensor and hook modules arrive ready-made.
Joint problems found (geometry only, not physics-tested), to fix before designing stations: builder has no tool on its motor;
hook arm axles sit in ROUND holes of the 32278 beam, so the hook is not driven; floor sensor hangs on one frictionless 3749
pin; hook motor held by a four-pin parallelogram; foot beam on ONE pin, so the body can rock on its tracks; idler axles have
no stop. `lcheck.py` accepts an axle in a round hole as a valid fit: it does not prove that a drive is transmitted.

### Earlier status (2026-11-21)
Done and clash-checked over the cycle (both sides): final assembly line (builder + tug), track-unit line with five
stations and handover, chain station building the drive set from 3 sprockets + 34 single 3873 links and handing it
to supply wagon S4; S5 brings loose sprockets. Previews in `previews/`.
Open: parts warehouse restocking the supply wagons, link belt and S5; cable from the tilt hub to the chain-station
motors; eye-bracket station for the tug's B unit; final Cycles film.

## 6. Working method that worked
1. Design a station in its own frame, test it alone with a small script (build parts list → `lcheck.run`), at several
   motion states. 2. Place it in the line, then sweep ~20 time points of the 41 s cycle in parallel (2 processes).
3. Fix every clash/bad fit (never hide them by renaming bodies). 4. Render a Workbench preview with captions,
   send the video + a still sheet, summarise in plain words.
