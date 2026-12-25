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
- Final assembly line: `line3.py` (`PHASES`, `cycle(t, cfg)`, `build(st)`; configs `builder`, `tug`, `placer`, `lifter`), `asm2.py`
  (track-unit cell, crank pusher `asm2.pusher`), `cell.py`, `shoulder.py`, `rails.py`.
- Track-unit line: `tline.py` (build wagon visits S0..S7, supply train S0..S7 + a wagon with loose sprockets ('X') + loco, timeline `state()`, refill table
  `REF`), `tunit.py` (build/supply wagons and their tooling).
- Chain station: `chainst.py` (tilting table in robot frame; idler z -80 and drive stub driven together 1:1 by 16T gears at x 28 and a
  25-link 3711 chain over three bush rollers `CC_ID`; guide posts `GUIDES`, the three in `LOW` are shorter so they clear the finished
  chain while tilting; `chain_links(n, adv)`, `head_bends/head_links` replay the recorded closing motion `fork_motion.npz`),
  `closer.py` (ground tools: closing fork = finger + jaw on one swinging lever, tile ledge + hook rail bridging belt and table,
  crank-driven link feeder with a hanging flag as one-way pawl), `cstation.py` (hinge, tilt hub, link belt, queue, `state(u)`,
  `build_canon()`); placed from `tline.build_side`. Tread links run clips-first (`worker2.link_flip`).
- Kit press: `kitst.py` (motor and sensor kits stacked top part first by a rack-driven ram, parts train on lane N with stud-free nests (`FOOTP`, fences), transfer
  onto the kit wagon's fork with fixed stripper posts (`POSTS`); `state(kind, w)`, `station(side, st)`). Kit wagons run on an oval (`rails.LOOP`): stop at the port station, round to the
  press, wait ahead of it, back in, take the kit. `pinst.py`: pin press, a small wagon beside the resting parts train pushes the three
  pins into the shoulder brick.
- Docking: `dock.py` (index arm + posts, buffers, rubber bands, spacer; `ldr._DYN` holds parts shaped by code, `filmS.band_object` stretches them in a film), `sim/index_sim.py`.
- `closure.py` (how much of the factory can be built by what), `layer.py` (the bricklayer, robots build the factory).
- Tools: `tools.py` (hook, gripper = two pegs 6553 on the cross axle; every joint along the motor's output axis), `toolst.py` (tool press on lane UA with supply train on
  lane E: beam, motor axle, cross axle, head), `shoulder.py` (tool station: the tool wagon pushes the finished tool into the kit motor).
- Arm press: `armst.py` (configs `placer`, `lifter` of `line3.CFG`: one supply wagon and one push per part group, 12 / 11 steps in `steps(kind)`,
  U-shaped siding lane G instead of lane E, own tool wagon `carrier()`; the arm is built level, `arms.FIT`). Test one step alone like
  `/work/t_arm.py`: module parts so far + `supply(step, e, ...)` at e = 98, 40, 14, 4, 0.
- Robot family: `arms.py` (level parallel-link arm: `arm(add, 'place'|'fork', a)`, `angle_for(y)`), `variants.py` (robots builder, tug, placer,
  lifter on one chassis + a working scene of the lifter), `site_wagon.py` (brick press: the lifter's fork brings 1x16 bricks from a train to a guide
  slot over a new supply wagon of the track-unit line, a ram with a centring cap presses each course home: first step of robots building the factory). Run each file for its check.
- Checks: `sweep_box.py CFG x0 x1 z0 z1 t ...` (one plan box of the full line, ~2 s per time point), `nightly.sh OUT OFFSET [region ...]` (all
  regions every 0.2 s on a frozen copy of src/), `sim/rigid.py builder|tug|placer|lifter` (is anything loose? is the drive real?),
  `sim/forces.py` (press forces, tipping, back stops), `sim/grip.py` (grips and releases), `sim/drop_sim.py N [scale]` (MuJoCo: bricks dropped into the brick press with random robot errors), `sim/balance.py` (tipping margins, assumed weights for hub/motor/sensor).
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

## 5. Status (2026-12-23, evening)
Both robots of the line (builder, tug) are now the same machine with a different tool: hub, two track units, motor kit (left shoulder),
sensor kit (right shoulder), tool pressed onto the kit motor's output. `sim/rigid.py` finds nothing loose, `bom.py` matches the models.
Made on the line from single parts, pins included: track units on the unit line, 8 stations S0..S7 (hub pin into the build wagon's holder,
upright beam + drive axle, 2 long pins, T-beam, 2 pins, foot beam, idler axles, sprockets + 34-link chain from the chain station); both
shoulder kits (pin press for the 1x8 bricks, kit press for clamps, plates, bricks, device); both tools (tool press).
Boundary agreed with the user's rules: trains with single parts in their nests, and pallets with the hub (batteries, program), come from outside.
Not made: the fold of the 25 cm cables. Device, tray, folded cable, clamp feet and covers lie loose on top of each other in the nest when the train
arrives; the first push of the kit press closes all these joints. Laying the cable itself is not solved.
Placer and lifter are built by the line too (arm press).
NOT physics-tested: axles staying put in round holes, links crossing the ledge,
the flag pawl. Physics-tested (MuJoCo): closing the chain, link 34, driving with two sprockets.
Timing traps: the empty kit wagon passes the press at ta 13-14 (the parts train must be away then, `T_STACK`); the pin wagon may only pass
the parts train's loco while empty (`T_ON`/`T_OFF`); new parts appear on the supply train only after the build wagon has gone past.
Lessons: 0.5 s steps miss collisions (table tilt, wagons passing parked tools): use 0.2 s or less for a final check. An axle in a round hole
counts as a valid fit in `lcheck.py`; only `rigid.py` tells whether a drive is transmitted. The unit grows outwards while it moves along the
supply train, so every parked tool must stand clear of what is already on the unit (that is why the drive axle goes on with the upright beam and the axles are short: ends at |x| 143/147, chain waiting at 149).

### Earlier status (2026-11-21)
Done and clash-checked over the cycle (both sides): final assembly line (builder + tug), track-unit line with five
stations and handover, chain station building the drive set from 3 sprockets + 34 single 3873 links and handing it
to supply wagon S4; S5 brings loose sprockets. Previews in `previews/`.
Open: parts warehouse restocking the supply wagons, link belt and S5; cable from the tilt hub to the chain-station
motors; eye-bracket station for the tug's B unit; final Cycles film.

### Forces (2026-12-24)
`sim/forces.py` compares, per station, need / crank force / tipping / what the brick towers hold. Findings and what was changed:
- One directly driven crank gives 4-9 N, too little for pins. `asm2.pusher` now uses both hub motors, one crank per side, 8T:40T = 5:1, with a crosswise bar
  carrying the outer bearings of the pusher axles; half load 36 N at first contact. Half width 162 LDU: neighbouring pushers need 330+ between centres.
  The crank must go over the top while pushing (`_cell_pusher` flips theta): the rod then presses the pusher onto its ledge and the gears press the hub down.
  Motor speed: 0.65 s back strokes need 230 rpm on average (no-load 350), do not make them shorter.
- The robots' pins are now smooth ones (3673, 32556) instead of friction pins: less force. The thin beams of the tools hold them only by their fit, so the build
  wagon's holder is a thin beam too (32017), else the pin would click in there.
- A wagon tips at 0.2-0.8 N, the standing robot at 0.7 N. Back stops: `tline.guide_wall` (unit line), `stops.py` (tool/arm press, robot at the tool station, pin
  press), all with 2 LDU of air (pin stop 4). `stops.reserve` keeps the track tiles out of their footprints; `line3.ground()` adds missing baseplates.
- No counterweight any more (nothing on the line can fit it): the lifter's load limit is 11 g, 8 mm tipping margin (`sim/balance.py`).
- Assumed, not measured: 3-8 N per smooth pin, 2-6 N per axle in a cross hole, 1 N per stud (StableLego). A push test with a kitchen scale would settle the first two.

### Grips (2026-12-24, `sim/grip.py`)
Rule: never pull a part off studs unless something fixed holds the other side. One stud takes 1-3 N, a wagon weighs 0.5-1 N, a robot 3.2 N, the arm motor gives < 1 N.
- Robot arms carry by gravity only: fork, or two pegs (6553) in the holes of Technic bricks. Hence the walls of the supply wagons are Technic 1x16 (`tunit.WALLB`).
- Nests on trains have fences, no studs. The kit press grips by 5-6 studs and is stripped by posts whose ends stand half a stud off (jumper at the top).
- `site_wall.py` and the placer's old demo are gone: they pressed bricks with the arm.

### Docking (2026-12-24, `sim/drop_sim.py`)
Rule: never ask a robot for better than a few mm. The placer's pegs need +-0.5 mm (Technic hole), so `site_wagon.py` uses the lifter's fork instead; the placer is still
built by the line but has no job yet. How the brick press forgives errors:
- pick up: the brick lies on two supports, the fork has 200 LDU of room between them and 9 LDU above and below.
- slot: the robot drives `OVER` too far, the back guide stops and squares the brick; the fork lowers it to just above the wall and backs out, the front lips hold the brick.
- cap on the ram: slanted lips (3665) on four sides and both ends centre the brick, pads half a stud off press it. The new wagon stands against a buffer (`buffer()`).
- Result: 300/300 drops seated with +-4 mm sideways, +-2 mm forward and in height, +-2 deg; 160/180 with errors 1.5 times as large. First versions jammed: too high in the slot,
  guides ending above the first course, no overdrive. The assumed errors are guesses; the stud joint itself is not simulated.

### Wagons finding their place (2026-12-24, `src/dock.py`, `sim/index_sim.py`)
A loco's wheel sensor stops a wagon to a few mm (assumed 3-5); LEGO holes catch about 0.8 mm. How the unit line gets there:
- build wagon: the second motor of its loco's hub (was idle) swings an arm with a small wheel into the notch between two round posts beside the track, small nudges of
  the drive settle it. Simulation: 24/24 exact from up to 5 mm off, 22/24 from 6 mm; without nudges only 14/24 from 5 mm. The posts sit on an axle with bushes, so they can
  stand anywhere (the train's pitch of 368 is not on the stud grid). They are low enough for the arm's own axle to pass over them while driving.
- supply train: too heavy for the arm (8/24 from 5 mm); it stands against a buffer at its home. Its two stops at the chain station have nothing yet.
- handover: build wagon and track wagon both stand against buffers; a wall (`tline.HWALL`) behind the track wagon takes the unit's friction.
- Tried and dropped: a nose slide on every tool running into a funnel on the build wagon. It worked in simulation, but the train backs out past all pushers, and nothing
  below y -215 may stick out behind the wagons further than z 405.
- Not done for the other lines (kit, tool, arm press): same arm or buffers should do.

### What pulls the tools back (2026-12-24, `src/dock.py`)
The pushers only press. On the unit line a rubber band brings each tool back (`ret_band`: 85545 / 85546, estimated 3-4 N stretched, at least a few % stretch at rest).
The band also pulls the light wagon over, so two axle tails of every supply wagon run 2 LDU under a beam beside the track (`hold_downs`): about 7 N upwards per wagon
against 32 studs. At the handover the wagons' axle ends butt against each other. Rubber stiffness is an assumption.
OPEN: the wagons of the tool press, arm press, tool station and the kit fork have no return yet: same bands and beams should do.
Tails of parked tools: everything that sticks out behind a supply wagon passes all pushers further out when the train backs off (rest front of a pusher: ZM - 70). Two tools
did brush them; now ZM 590 (S0-S3) and 610 (S4-S7) with contact axles. Check the back-off phase in 0.25 s steps after any change there.

### Continuous operation (2026-12-25, `src/flow.py`, `src/gate.py`, `src/works.py`, `sim/trains.py`)
User's rule: every station works without a break, with construction parts coming in. No part may appear, vanish or jump in sight.
- **Boundary**: the gates (`gate.GATES`, brick portals). Behind them lies the parts store. A train changes from empty to full while it is completely out of sight (`gate.hidden`), i.e. trains arrive
  with single parts already in their nests or on their tools. Who loads them in the store is NOT modelled; loading the tools of a supply train inside the factory is the next open problem.
- `python3 flow.py SCENE dt [t0 t1]` compares neighbouring time points and lists every part that appears, vanishes or moves faster than 68 cm/s, over the seam of the cycle too. All scenes give 0 / 0:
  `builder tug placer lifter` (robot line), `works` (wagon works), `press` (brick press). Run it after every change of a timeline.
- **Robot line**: cycle `line3.TOT` = 55 s. Its last phase `swap` (14 s): the finished robot backs off the tool station, turns a quarter on the spot on a tiled floor and leaves through gate R
  (`robot_out.py`); the empty pallet has gone back over the same belts (they reverse) and out through gate P, the next pallet with its body comes in.
  Supply train of the unit line: out after the chain station's work, a full one in (`tline.REF`); link belt lengthened through the same gate; kit parts train and pin wagon through N; tool parts through E.
  Arm parts (placer, lifter): twelve wagons, 3 kg, in on one leg of the U (gate G), out on the other (H); pressing starts 9 s before the robot's own cycle.
- **Wagon works** (`works.py`): bench + 6 waiting chassis + wheel station, 135 s a wagon. Bench parts come on trains of three wagons, the bricklayer waits while they change. The row is pushed by a geared
  car (the bricklayer's side car, pinion on a rack): 0.54 kg on smooth tiles is about all a loco's tyres can push.
- **Brick press** (`site_wagon.py`): 48 s a wall; the walled wagon leaves, an empty one and the next bricks come in.
- `sim/trains.py [cfg]`: masses from the model, accelerations from the timeline, against tyre grip and coupling magnets (assumed 0.45 and 2 N). It showed that the unit line's train (1.9 kg) would have
  slipped at the 50 s cycle and that one loco cannot move the arm train properly; hence 55 s and the second loco.
- **Next: loading the tools inside the factory.** Idea: a loading cell is the same thing as a wheel station, with a train of nests in the middle lane instead of the chassis. The nest holds each part
  loosely where it would sit at the end of the push; the pusher drives the tool onto it and the tool goes back with the part. That works where the tool grips by friction: pins in a thin beam, parts on
  an axle in a cross hole (all three tools of the wheel station, S0, S2, S4 of the unit line). Beams that only hang on round rods (S1, S3, S5) and the idler axles (S6) need a nest that is open along the
  lane, so that it can drive away from under the part while the tool still holds it sideways. Resting heights: an axle or pin on a tile lies 6 above it, which fits the tools' hole rows.
  Pins (3673), worked out on paper only: the nest must hold less than the tool's thin beam, the tool less than the brick. So no hole in the nest, the pin has to lie loose. Tile tops at -156 give
  the right height (-162), but the pin's collar (radius 8) needs a gap, its centre of mass is at the collar (support on both sides needed), and the thin beam sweeps the outer 10 LDU. Fits: push the tool
  10 LDU less deep than on the chassis, tile under the inner end, wall of a panel 4865 (4 thick, top on the grid) just outside the collar. Sideways guides at +-6: bars of radius 4 standing 10 beside
  the pin; no good place for them found yet. Grooves between studs centre the pin, but 1.5-2.5 LDU off in height. Axle pins (tools 1, 2) are easier: their axle half is loose in a round hole.
- **One world** (`factory.py`, 2026-12-25). User's rule: materials come into the world on ONE side only and stay in it. So the gates above are no longer the edge of the world but only the places
  where the station films used to swap trains; `factory.py` puts robot line, wagon works, brick press and bricklayer into one plan (8.8 x 12.9 m), all goods-in portals on the east edge, a loading
  yard behind them, products leave to the west and south (building site). `python3 factory_snap.py` (snapshots of all stations, 20 s), `python3 factory.py sum | clear | clash` (tracks, clearance of
  passing trains, clash check of everything new: 0 on 2026-12-25, one moment only), `factory_view.py top|persp OUT.png`, `factory_label.py TOP OUT` (labels).
  - double lines with points at both ends; a leaving train takes the branch, a returning one trails through, so points need no motor (assumes LEGO points can be trailed). Trains with tools
    are up to 25 studs wide, hence two sets of points in a row (tracks 32 studs apart) on lines S, E, G; 16 studs are enough for N and the bench.
  - points 53404 / 53407 (32 studs, with a return curve parallel 16 studs beside) are NOT in LDraw 2303: orange stand-ins `~PT`.
  - only sketched: the joint of the tool-parts track (E) and the arm-parts siding (G/H) at x -5700: the siding is 100 LDU out of step with real points, and one set there needs a motor.
- **The world running** (`world.py`, 2026-12-25): `build(t)` gives every part of the whole factory at world time t, any t. One beat = 55 s = one robot and one wagon; stations with a shorter cycle wait.
  - every station runs unchanged in a process of its own (`Scene`). While its train is away (`serve(... t0, t1 ...)`) the station's own train is taken out and the real one runs along `factory.LINES`: out = the empty
    train as it left, in = the full one as it will arrive. `Way` = polyline, `trap` = speed profile, `Train.places` keeps the couplings' length in curves. `python3 world.py info` lists trips: 2 trains for S, N, W,
    3 for the arm parts (G), 1 for pins, wheel tools and links.
  - `HALLS`: dark boxes, stand-ins for what does not exist yet: loading in the yard (parts come in at the far, east end), links onto the link belts, couplers under the new wagons, covered belt with the robots' bodies.
  - new wagons: works (now WITHOUT walls, `wheelst.WALLS = False`, 49 s) -> row down the ramp -> coupler hall -> `shunt`: two locos with a spacer wagon take turns: brick press -> site -> hall. The points at the
    stub's west end (`Vb`) and the one at the tool / arm press need a motor, all others don't. How a loco lets go of a wagon (magnets hold 2 N) is open.
  - robots walk from the line to the site (`itinerary`, `walk`), over `bridge.py`. Centre of gravity 110 mm up, 14 mm behind the front end of the flat track, 50 mm before the rear end: nose down they tip at 12 %.
    So the 13 % ramps are climbed nose first and descended tail first, with a half turn on the deck (H 360 LDU, 312 free under it, for wagons with walls up to 264). Too low for the arm-parts train (up to 612).
    Tunnels are no use: a robot is 560 high, the trains would have to climb 600 LDU at 2.5 %, 9.6 m of ramp. The lowest crossing would be level, between two trains (not built).
  - checks: `world.py audit dt t0 t1` (flow.py's test on the whole world, only the halls hide anything): 0 appear, 0 vanish over 200 s. `world.py clash t ...` (one process per time point, lcheck keeps memory: 6 GB
    after four): about 45 time points between 0 and 132 s; left: touches of about 1 mm between wagon ends in the points, whose stand-in branch curves more tightly than R40 (S, G, V trains).
    Found and fixed on the way: the kit train's motor passed through the pin press's stop (nest raised by three plates, `kitst.DEV`).
  - film: `world_shots.py` (shots), `world_view.py SHOT DIR f0 f1 step` (Workbench, 3-9 s a frame), `world_post.py OUT DIR shot ...` (captions, sky). `world_view.py top OUT.png t` = plan view.
  - **the film in one take** (user's wish, 2026-12-25): `one_take.py` = clock (film time -> world time) and camera: labelled plan (camera straight above), dive, along with ONE track unit of side A (build wagon t 30-83,
    handover, wait on the track wagon, pressed on at 125-128), the robot body with its kits meanwhile, upright, arm, off the line (t 151-174); the robot before it crosses the bridge in the background (robots walk
    260 LDU/s so that this fits). `world_view.py take DIR f0 f1 step [skip]` renders (4-12 s a frame, every camera position culls its own parts), `one_take_post.py OUT DIR [4]` adds plan labels (projected with the
    same camera), the followed way, captions, sky; 4 = draft from every 4th frame. `one_take_tracks.npz` = where wagon and hub are; delete it when the robot line's timing changes.
  - every area has its own baseplate colour (`factory.zone`, `ZCOL`). Whether 3811 was sold in all of them has not been checked.
  - `layer.py`'s train now has a loco and couplers here; its empty wagons go ahead onto line `se`, long enough for about 200 s.
- `sweep_box.py` skipped track pieces; `pads()` had put some plates into neighbouring track. Fixed (`rails.pad_free`); check tracks with frame parts whenever a lane moves.

### Self-replication: where we stand (2026-12-25, `src/closure.py`)
`python3 closure.py` sorts every part of the line by how it could be put in place. 16857 parts (with gates and the longer tracks): 11295 can be put down from above, 3137 are pushed on along an axis,
1428 chain links, 504 hang, 171 bands / cables, 143 bought pieces (hub, motor, magnets), 179 baseplates. Factory -> robots: all four robots are made from single parts (see Status). Robots -> factory, today:
1. **Bricklayer** (`layer.py`, below): 7891 parts (everything on the ground, with studs, up to ten bricks high).
2. **Wagon undercarriages** (below): 962 parts, 37 wagons.
3. **Wagon bench** (`layer_wagon.py`): 353 parts of the walls on those wagons, up to 84 LDU above the deck. With 1 and 2: 55 % of all parts.
4. **Brick press** for higher wagon walls (`site_wagon.py`): shown for one wall.
Missing, by size: parts pushed on sideways in the tools on the wagons and in the pushers (about 2300: the pattern of the wheel station, tools on trains and two pushers, should do for
them), stacked parts on machines, brick structures above ten bricks (995, up to 720 LDU), tiles (298, no stud to grip), baseplates, couplers under the wagons (pressed on from below?),
filling the nests of the parts trains, cables.
`python3 layer_all.py` runs the bricklayer's planner over all brick structures on the ground (13 hours for one machine, 7 s a part, moving house not included; the gantry needs free ground
of 1100 LDU across, so it has to come before the line's own tracks).

**Track** (`rails.py`): the R40 curve has a centre radius of exactly 800 (an earlier fit said 802.26 and put everything behind a curve off the grid). Straights click onto four jumper
plates (`jumpers`), curves lie on six 1x1 plates whose studs find room in the hollow underside (`pads`, spots found with the clash checker and kept in `pads.json`; delete it after changing a lane).
No floor tiles any more.

### New wagons (2026-12-25, `layer_wagon.py`, `wheelst.py`)
`rails.wheel_parts` is the one undercarriage all wagons have: plate 4x6, four Technic bricks 1x4, plate 6x16 on top (laid from above); per corner two smooth pins, an L-beam, an axle pin
and a train wheel (pushed on from the side). The wheel is u9241 = 55423 without its rubber ring. This replaced the bogie wheel 38340, which LDraw 2303 does not have.
- `layer_wagon.py`: nothing on a smooth rail would hold a part when the bricklayer's foot goes up. So the first plate is put down in front of two lips and pushed under them; they hold it by
  its outer studs, the rest is pressed onto it. A loco with a long nose then pushes the chassis out, and the row of waiting ones on. 
  With `WALLS` the same bench also lays the two brick walls of the wheel station's own tool wagon (the lips hold the wagon down for that too): 16 parts, 128 s, 300 time points clean. The
  bricklayer there has a foot one brick shorter (`layer.SHORT`), so it carries over 264 LDU instead of 240, but no longer reaches the ground.
  `sim/bench_forces.py` (linear program over all press points and foot releases): the lips carry up to 4.3 N; as 4x4 plates on two stud rows that is 0.3 N a stud. As 2x4 plates it was 1 N, too close.
- `wheelst.py`: platform of two old undercarriages with the smooth rail, supply trains with three tools on each side (0 pins, 1 L-beams, 2 wheels on their axle pins), one pusher per side (the
  usual one without the 56 LDU under it, with a longer nose). Both sides push at once. The next chassis pushes the finished one onto an elevated track (88 LDU). 14.4 s a wagon, clean.
  `ramp()` brings the wagons down to the ground track, one plate a straight (11 straights); a wagon passes all kinks without a clash.
- heights: a wagon deck is 4 LDU off the ground's plate grid. Whatever meets tools on wagons must itself stand on a wagon: hence the platform.
- assumed: smooth pins 3-8 N, so 4 pins a side need up to 32 N (pusher: 36 N). The row of chassis adds up the plates' undersize (0.2 mm each): the loco's stop has to be set once.
  Not made: the pairs wheel + axle pin (one push), the couplers.
- idea for the couplers (2607 + magnet hang under the deck, stud at x +-150, z 10; they need a push from below): after the wheels, because with couplers the chassis can't touch each other.
  No window between the sleepers of a straight is wide enough. But the flanges end 88 + 24 = 112 above the ground, on the plate grid: strips of tiles at z +-40 can carry a wagon on its
  flanges through a gap in the elevated track, and a ram can work between them. The deck needs a bar over it (1-3 N per stud, the wagon weighs 1 N). Open: how the couplers get onto the ram.

### Next: the tools on the wagons (design notes, nothing built)
A tool is four 16L rods through both walls, with bushes, thin beams in front and a yoke behind. Thought through so far:
- the rods are 320 long, a pusher's stroke is 120: they need a rack (`kitst.drive`) or a loco on a track at right angles to the wagon; the carrier must guide them in two walls (sag).
- a loose rod comes back out with the tool that pushed it in unless something holds its front end; anything pushed onto its front needs a stop behind its rear end (up to 16-48 N for four rods).
- thin beam + bush go on in one stroke if the tool holds them on floating pins that the rods push back.
- same machine as the wheel station: the wagon in the middle lane, trains with tools on both sides, two pushers (`wheelst.pusher`, contact at -162).

### Bricklayer (`src/layer.py`, `sim/layer_check.py`)
Gantry on two tracks (centres z +-400), parts train on a third lane inside (z 240), site z -290 .. 130. Three hubs, no cable: side cars drive a pinion on a ground rack
(3743 on 32 LDU) through 40:24, the upright hub on the carriage drives across (8T on the rack of the rear beam) and the ram (24T on 18942). Racks: 8 LDU a tooth.
- grip: 1x1 foot on ONE stud of a loose part; the studs below hold it better, so the foot comes off. Never use it on tiles. press: foot half a stud off, two studs at a time.
- weight 10 N, at least 6.5 N press everywhere (two studs: 2-4 N assumed); position error about +-0.3 mm (assumed 3 deg play in the hub's output, approach from one side).
- the ram must run without play (2 LDU at the guide = 8 at the foot): two fixed pins, opposite them a wheel on a lever pulled by a rubber band.
- `plan(parts)` turns any upright structure of the model into picks, places and presses, `timeline` into motion. Demo: 55 parts of `tline.guide_wall` in 6 minutes, 420 time points
  without a clash. `sim/stud_find.py` (MuJoCo, 2x2 brick, sharp edges): straight down the brick
  finds its studs only within 0.2 mm (6 of 20), with a 0.8 mm spiral 20 of 20 from up to 0.6 mm off, in about a second. NOT simulated: the clamping force of the studs.

## 6. Working method that worked
1. Design a station in its own frame, test it alone with a small script (build parts list → `lcheck.run`), at several
   motion states. 2. Place it in the line, then sweep ~20 time points of the 55 s cycle in parallel (2 processes).
3. Fix every clash/bad fit (never hide them by renaming bodies). 4. Render a Workbench preview with captions,
   send the video + a still sheet, summarise in plain words.
