# TODO

Outstanding items found while bringing this workspace up in simulation.
Each one names the repo it applies to, because some belong to upstream
`xarm_ros2` rather than here.

**Dated measurements.** The sections marked *(dated 2026-09-27)* were
measured with the masses before 2026-11 (simulated robot 102.2 kg) and
before three changes to the 4WIS controller: the Ranger's steering modes
(2026-09-28), rest straight ahead with speed-error integration
(2026-09-30), and integration over the measured tick (2026-10-30). They
were not re-measured and no longer describe `main`, whatever the masses:
`main` at `ad0d807`, still with the old masses, gives 0.24 % wheel-odometry
error on `empty_ground` (not 0.13 %) and 80 % of the commanded yaw rate in
the flat arc (not 100 %). The figures before and after the masses
changed are in "Measured: before and after the mass correction". Since
2026-12-04 the simulated base turns an arc at the commanded radius by
default (`arc_steering_inner_angle`): the arc and sweep rows of that table
were measured with the old arcs, and today's arc figures are in "Measured:
the arc setting in simulation".

---

## Open: the simulated springs act softer than their stated stiffness

**Repo:** this one · **Files:** `urdf/ranger_wheels.xacro`,
`config/mass_properties.yaml` (`ranger_xarm_description`)

The suspension is described at 20,000 N/m per corner. Two measurements of
this simulation, made by different methods, find it softer:

- the base's rest state in gz (four corners, least squares over the
  suspension positions, with the masses gz reports loading) fits
  17,154 N/m, 0.86 of the stated value;
- a downstream measurement of the same simulation, by another method,
  gave 0.87 of the stated stiffness.

The cause is not established. The stiffness is unchanged; the per-axle
rest settings (`suspension_rest` in `mass_properties.yaml`) were trimmed
from measured positions in gz, so they absorb whatever the cause is there.
Isaac builds its springs from the same values and may not share the
cause, so its base may rest a few millimetres off.

## Open: the real base rests level under a rear-heavy load

**Repo:** this one · **File:** `config/mass_properties.yaml`
(`ranger_xarm_description`)

On the robot, with everything on board, the chassis top face measures
level front to rear within the reading error (steel rule, four corners,
one measurement). The load is rear-heavy: the sprung corner loads are
about 20-23 kg at the front and 35-38 kg at the rear. Equal springs at
the described 20,000 N/m with equal preload would put the rear about
7 mm lower. Either the real springs, their preload or the real load
differ from the description. The simulation is set level by giving the
rear a larger rest preload (20.4 mm against 12.3 mm), not by changing
the stiffness. To settle: measure spring rate and preload per corner on
the base. Not yet done.

**Height and lean, measured 2026-11-28** (the loaded robot): the
top face of the chassis is 325 mm above the floor, against 330.0 mm in the
description; it rests level front to rear; and it sits 5 mm lower on its
left, the same after turning the robot round on the spot, so not the
floor. The lean is in the suspension: the body sits 5 mm higher over the
right-hand knuckles. The spring units have not been inspected. Calibration
(`ground_z_nom`, any lean) is not changed.

## Open: `move_group` crashes in `getOctomapMsg` with the obstacle map on

**Repo:** upstream MoveIt (2.12.4 from the distribution), seen through
`tools/smoke_test/obstacle_map.sh`

With the obstacle map on, `move_group` has died with a segmentation fault
(exit -11) inside `PlanningScene::getOctomapMsg`, while serving
`/get_planning_scene`. The check's next scene request then returns
nothing, and `octomap_cells.py` stops with "no planning scene". Seen
**2 times in 5 runs** of the check (2026-11-27/28: once with the old
masses, once with the corrected ones; each repeat passed). Separately,
`move_group` exits -11 at shutdown in most runs, after the check has
finished.

Likely cause, from reading MoveIt 2.12.4's source at its tag (not shown
with a debugger): the callback behind `/get_planning_scene`
(`PlanningSceneMonitor::getPlanningSceneServiceCallback`,
`planning_scene_monitor.cpp` line 668) takes the scene mutex (line 678)
but not the octree's read lock. The point-cloud updater writes the octree
under the octree's write lock alone (`pointcloud_octomap_updater.cpp`
lines 362-383), and `PlanningScene::getOctomapMsg` serialises the tree
with no lock of its own (`planning_scene.cpp` from line 916). The
scene-publishing thread does take the read lock (lines 473, 502, 534). So
a request for the whole scene while the map is updating can crash
`move_group`. Upstream `main` (5399d29) and `jazzy` (daf89d3) still have
it. To fix upstream, not here.

**The check no longer calls the service.** Since 2026-11-28 the obstacle-map
check reads the map from the scene `move_group` publishes on
`/monitored_planning_scene` (that thread takes the read lock) and never
calls `/get_planning_scene`. In simulation on 2026-11-28, six runs of the
check as it was gave one crash during operation, in the service callback
in `getOctomapMsg`; six runs of the changed check gave none, each passing
with the welded control failing as it must. Six clean runs would also
come by chance about one time in twenty at the earlier rate (2 in 5),
and about one time in three at that day's (1 in 6), so the reason to
expect no more of these crashes from the check is that it no longer
makes the request. The segmentation fault at shutdown is unchanged: it
came in most runs of both sets, and every complete stack trace of it
runs through the destructors as `move_group` shuts down (`MoveItCpp`
down to `rclcpp::CallbackGroup`), never through `getOctomapMsg`; two
traces were cut off when the launch was stopped.

**It remains for every other client of the service.** RViz's planning
display and MoveIt Servo's start-up both request the whole scene. On a
robot with `moveit_ros_perception` installed the map builds whenever the 3D
lidar runs beside `move_group`. A full bring-up on a robot (2026-11-28,
about seven and a half minutes, 3D lidar on) did not crash; whether any
client requested the whole scene during it is not recorded. The README's
rule until it is fixed: do not run the 3D lidar together with a client
that requests the whole scene; the simplest form is `enable_ouster:=false`
for sessions with arm motion, which means no obstacle map.

## Open: what the first full bring-up on a robot left (2026-11-28)

**Repo:** this one, and the drivers named · **Seen:** the logs of
`robot.launch.py` with arm, base, both lidars and both cameras, about seven
and a half minutes, ended by Ctrl-C (this workspace at `ad0d807`).

- **The RPLIDAR node logged `Can not start scan: 80008002` once** (a
  timeout from the device). Whether it published scans afterwards, or at
  all in the full bring-up, is not known. The robot's driver carries an
  uncommitted change in its `stop_motor` service, the routine a recovery
  would use (`patches/sllidar_ros2_stop_scan.patch`); why it was made is
  not recorded. To settle: `ros2 topic hz` on its scan topic in a full
  bring-up. **On 2026-12-03 it did not answer at all** (next section).
- **Exits at shutdown, none during operation:** `move_group` and the
  Ouster driver end with a segmentation fault; the base driver,
  `cmd_vel_deadman.py` and `gripper_action_proxy.py` end with code 1.
  The last two are this repository's own scripts: proposed, not made, a
  clean exit on interrupt for both. The base driver's exit is the driver
  repository's matter.
- **Not done on a robot:** the items listed under "Fixed in simulation, to
  confirm on the robot" below.

## Open: the RPLIDAR did not answer (2026-12-03)

**Repo:** the robot (hardware or the 2D lidar's driver), recorded here ·
**Seen:** on a robot on 2026-12-03, this workspace at `6e81431`.

The 2D lidar's driver ended with an operation time-out at its first request
to the device in every start: in the bring-up, started alone, and after its
cable was plugged in again. Its local change was checked and equals
`patches/sllidar_ros2_stop_scan.patch`. Cause not found; not worked on
here. Until it is settled the robot has no `/scan`.

## Open: the obstacle map held cells on the arm itself (seen once)

**Repo:** this one · **Seen:** once, in simulation on 2026-11-28, in one of
the obstacle-map check's runs (mobile variant, before the box was placed).

The check's first plan to J*, with no box present, failed: the start state
was in contact with the map, which held cells on the arm's own links 2
to 4 (`<octomap>` against `xarm_link2`, `xarm_link3`, `xarm_link4`). The
second attempt planned, and the run passed. In the other 24 variant runs
that day, the first attempt planned each time. Not explained: MoveIt's
point-cloud updater is meant to filter the robot's own links out of the
map. It matters for any later use of the map with arm motion, since a
map holding the arm makes the start state invalid and planning fails
until those cells clear.

## Open: the simulated description changes text on every start

**Repo:** this one · **Found by:** the teleop stack, whose model fingerprint
therefore cannot show "same model" across starts. Not fixed here: changing
it changes a launch file.

`sim.launch.py` builds the controller parameters with
`generate_ros2_control_params_temp_file` (from `uf_ros_lib`), which writes
them to a new temporary file on each start, and passes that file's path into
the description as `xarm_ros2_control_params`. The path, and with it the
description's text and any hash of it, differs on every start even when
nothing else does. The Isaac launch builds the same temporary file but does
not pass it into the description.

## Measured on the real base: arcs and wheel odometry (2026-11-28)

**Repo:** the base driver (arc curvature); this one records the figures.
From the base driver's hardware recordings (both spin directions, arcs,
sideways):

- **Arcs** came out at 73-77 % of the commanded yaw rate: 88-92 % of the
  commanded speed and 83-84 % of the commanded curvature. **Superseded on
  2026-12-03** (next section): with the driver's `arc_steering_inner_angle`
  on, arcs hold the commanded curvature, and the launch files here now
  pass it on by default.
- **Wheel odometry** follows each single move in position and heading
  to within about a degree. Each spin leaves up to about half a degree it
  does not see; driving sideways the base really yaws 1.2-2.5 degrees per
  metre, which a wheel model cannot see either. Heading over several moves
  must come from a gyroscope; the filter (`ekf_odom_imu`) has not been run
  on a robot. Hence the README's advice to plan in `base_footprint` on the
  real robot.

## Measured on the real base: arcs at the commanded radius (2026-12-03)

**Repo:** the base driver (its parameter `arc_steering_inner_angle`); this
one passes it and records the figures · **On:** this workspace at
`6e81431`, the driver at `479a18c`, started by hand with the parameter on.

- **1 m arcs** at 0.05 and 0.10 m/s, forward and backward, to either side:
  inner wheels 0.292-0.293 rad, outer 0.205-0.206; 0.97-1.03 of the
  commanded curvature depending on the window and path method; steady yaw
  rate 0.90-0.94 of the command. With the parameter off the same day:
  0.84-0.85 of the curvature, yaw rate 0.76.
- **Arcs commanded at 0.5 m:** the clamp acts (inner 0.600-0.601 rad, outer
  0.328) and the base drives about 0.54 m, as the arithmetic gives (0.542).
- **Speed:** at 0.05 m/s the wheels deliver 0.94-0.95 of the commanded
  speed, straight and in arcs alike; late in a 3 s hold at 0.20 m/s the
  speed is 0.99 of the target; a step to 0.20 m/s overshoots to 1.28 times
  the target, the same command ramped at 0.2 m/s² to 1.07.
- **Odometry in an arc:** the driver's twist reads 3 % (at 1 m) to 10 % (at
  0.542 m) more speed than its own pose advances by.
- **Parked base, arm moved briskly for two minutes:** the base's odometry
  stayed at rest (never above 0.002 m/s, turn rate zero).

The launch files now pass `arc_steering_inner_angle` (default true) to the
driver, and the simulated controller has the same setting, also on by
default ("Measured: the arc setting in simulation" below). The driver's
commit that makes the parameter true by default has not run on a robot.

## Measured: before and after the mass correction

Both sets ran back to back on one machine, 2026-11-27 23:13 to
2026-11-28 01:53, with the same scripts. The `main` side ran from its own
worktree and install.

- **Before.** Masses of `main` `ad0d807` (simulated robot 102.2 kg).
- **After.** Masses of this change (132.4 kg; base 75 kg, structure
  44.5 kg; rest settings 12.3 mm front, 20.4 mm rear).

Each side: rest ×3, stop ×9, crab ×3 per surface, arc ×3 per surface,
sweeps 5 trials (`empty_ground`, `low_friction`) or 10
(`mixed_surface`, `rough_ground`), both smoke tests and the obstacle-map
check. Real-time factor: 0.997-1.00 in the sessions without sensors;
0.61-0.75 in the sweeps, varying by run on either side. The `low_friction`
sweep and the first `mixed_surface` half were each rerun as a before/after
pair, because their speed differed by more than 0.05; the pairs are used.

| result | before (102.2 kg) | after (132.4 kg) | verdict |
| --- | --- | --- | --- |
| rest: `base_link` height against 0.327 m | +0.36 mm | 0.00 mm | target met |
| rest: pitch / roll | 0.40 deg rear down / 0.04 deg left down | 0.01 deg rear down / 0.27 deg right down | target met (roll reported) |
| stop from 0.2 m/s: distance / time | 0.020 m / 0.208 s | 0.019 m / 0.211 s | unchanged |
| stop from 0.2 m/s: peak pitch change | 0.76 deg | **1.05 deg** | worse |
| arc, flat / rough: yaw rate of command | 80 / 78 % | 80 / 78 % | unchanged |
| arc, flat / rough: heading over the arc | 110.8 / 108.8 deg | 110.8 / 107.8 deg | unchanged (rough: -0.97 against a ±1.0 deg band) |
| crab, `crab_timeline.py`, flat and `low_friction` | sweep 0.35 s, errors <= 0.01 deg | sweep 0.35 s, errors <= 0.02 deg | unchanged |
| crab, `crab_probe`, odometry yaw error | +0.02 / +0.03 deg | **+0.09 deg** | worse |
| sweep `empty_ground`: wheel odometry | 0.24 %, +0.33 deg | 0.17 %, +0.26 deg | better |
| sweep `empty_ground`: EKF | 0.06 %, +0.04 deg | 0.05 %, **+0.09 deg** | yaw worse |
| sweep `low_friction`: wheel odometry | 0.15 %, +0.21 deg | 0.13 %, +0.19 deg | unchanged |
| sweep `low_friction`: EKF | 0.06 %, +0.02 deg | 0.08 %, **+0.15 deg** | yaw worse |
| sweep `mixed_surface`: wheel odometry, median of trials >= 0.35 % | 0.43 % (10 of 10) | **1.02 %** (4 of 10) | worse * |
| sweep `mixed_surface`: wheel odometry, median of trials below 0.60 % (not pre-specified) | 0.415 % (8 of 10) | 0.33 % (7 of 10) | not judged |
| sweep `mixed_surface`: divergent trials (wheel > 0.60 %) | 2 of 10 (0.72, 2.06 %) | **3 of 10** (0.84, 1.20, 1.45 %) | worse (limit 3) |
| sweep `mixed_surface`: EKF, trials <= 0.10 % (median) | 0.03 % | 0.03 % | unchanged |
| sweep `rough_ground`: wheel odometry, tracked trials (median) | 1.97 % (8 of 10) | 2.14 % (8 of 10) | unchanged |
| sweep `rough_ground`: EKF, all trials | 0.63 %, +0.08 deg | 0.69 %, +0.55 deg | unchanged (bands ±0.34 %, ±0.68 deg) |
| smoke tests (arm, base) | PASS, PASS | PASS, PASS | unchanged |
| obstacle-map check | PASS | PASS (second attempt; the first crashed, see above) | unchanged |

\* The trials that follow the usual path scored 0.40 - 0.46 % before and
0.31 - 0.34 % after, below the 0.35 % cut, so after the change the
">= 0.35 %" group holds only the three divergent trials and one at
0.55 %. The two medians therefore describe different sets of trials. The
row is shown as the comparison judges it.

The heavier robot pitches more when it stops, and the EKF and
crab odometry headings drift by about 0.05-0.13 deg more. None of these
was retuned: the controller, its limits, the springs and the worlds are
unchanged. `mixed_surface` and `rough_ground` contain trials that leave
the usual path from identical starts, on `main` too, so their means are
not compared.

**Reviewer's reading** (the results above are recorded as judged; this is
an interpretation):
- The stop pitch and the heading shifts are deterministic effects of the
  true mass on unchanged springs.
- `mixed_surface`, over every run of this measurement: `main` diverged in
  3 of 25 trials, the corrected masses in 5 of 15. That is not
  established as a difference (one-sided p 0.11). The limit of three was
  set on an assumed rate of 1 in 20, which `main`'s own runs
  contradicted.
- The cluster-median row stays as judged, with its footnote. The median
  of the trials below 0.60 % beside it was not pre-specified.

## Measured: the arc setting in simulation

Gazebo only, on one laptop, 2026-12-04 16:40 to 18:10, back to back with
the same scripts and the same masses (132.4 kg):

- **Before:** `main` `6e81431`, whose controller has no setting (its arcs
  turn about the radius plus half the track).
- **After:** the controller with `arc_steering_inner_angle` at its
  default, true.

Each side ran rest ×3, stops ×9, `crab_timeline.py 3` and `crab_probe` ×3
per surface, arcs ×3 per surface, three sessions with the spin before
anything arc-dependent, the base smoke test, and five sweep trials on
`empty_ground` and `low_friction`. Real-time factor: 0.995-1.022 in the
sessions; in the sweeps 0.69-0.76 after, 0.35-0.73 before (the laptop's
speed varied). Within each side the rest and the arcs' yaw rates, steering
and wheel speeds repeat to the printed digit; arc headings vary by up to
0.4 deg between runs.

| result | before | after | verdict |
| --- | --- | --- | --- |
| arc, flat (0.30 m/s, 0.40 rad/s: 0.75 m): ground-truth yaw rate | 80 % | **100 %** | as expected (band 100 ±3 %) |
| arc, flat: heading over the 6 s arc (commanded 137.5 deg) | 110.6-111.0 deg | 138.0-138.1 deg | |
| arc, flat: steering, front left / right | 18.3 / 12.5 deg | 23.6 / 14.8 deg | the inner and outer angles for 0.75 m |
| arc, flat: wheel speed against the geometric target / fit residual | +3 / -5 % / 0.0000 m/s | 0 / 0 % / 0.0000 m/s | |
| arc, rough | 78 %, 107.5-107.8 deg | **98 %**, 136.2-136.6 deg | |
| arc commanded at 0.5 m (0.20 m/s, 0.40 rad/s), flat | 73 %, 100.6-100.7 deg | **92 %**, 126.6-126.9 deg | the clamp: 0.5 / 0.542 m, as on the robot |
| the same with `arc_steering_inner_angle:=false` (after side, ×1) | | flat arc equal to a `main` run line for line (111.0 deg) | the old arcs |
| `crab_timeline.py 3` with `:=false` (×1) | crab at +53.8 deg; sweep 0.34 s, crab 3.66 s | +53.8 deg; sweep 0.36 s, crab 3.64 s | heading identical; the times not identical to the printed digit, as was fixed beforehand (`main` gave 0.34-0.36 s on 2026-11-27) |
| rest: height, pitch, roll, suspension | 0.00 mm, 0.01 deg, 0.27 deg | identical | unchanged |
| stop from 0.2 m/s: distance / time / peak pitch (9) | 0.0196 m / 0.208 s / 1.052 deg | 0.0197 m / 0.209 s / 1.051 deg | unchanged (bands ±0.002 m, ±0.02 s, ±0.05 deg) |
| spin 0.5 rad/s, first after rest and stops | 100 %; 170.9-171.4 deg | 100 %; 170.9-171.0 deg | rate, steering and wheel speeds identical; the heading not identical to the printed digit, as was fixed beforehand, but within the spread `main` showed in the same runs |
| `crab_probe`, flat, both starts: odometry yaw error | +0.02 deg | +0.02 deg | unchanged |
| `crab_timeline.py 3`: crab at heading (after a 3 s arc) | +53.8 to +54.1 deg | +66.4 to +66.7 deg | follows the arc |
| `crab_timeline.py 3`: sweep time / yaw errors | 0.34 s / <= 0.02 deg | 0.34-0.36 s / <= 0.01 deg | within ±0.04 s / ±0.05 deg |
| `crab_probe`, `low_friction`: odometry yaw error | +0.09 deg | +0.03 deg | follows the arc (below) |
| smoke test, base: forward / crab / spin | PASS; 93 / 90 / 95 % | PASS; 93 / 89 / 94 % | PASS; within a point |
| sweep `empty_ground`: net heading; wheel odometry | 109 deg; 0.17-0.18 %, +0.26 deg | 135.7 deg; 0.17-0.19 %, -0.22 deg | the path changed: reported, not judged |
| sweep `low_friction`: net heading; wheel odometry | 109 deg; 0.12-0.14 %, +0.19 deg | 135.7 deg; 0.15-0.16 %, -0.17 deg | the path changed: reported, not judged |

**The simulated base now turns at the commanded radius; the real base
turns at its curvature but slower.** On the robot (2026-12-03) the
curvature was 0.97-1.03 of the command and the steady yaw rate 0.90-0.94.
The simulated base models none of the three speed effects measured there
(0.94-0.95 of the commanded speed at 0.05 m/s, 0.99 late in a hold at 0.20
m/s, overshoot to 1.28 after a step), so it reaches 100 %. Nothing was
tuned for the gap.

**`crab_probe` on `low_friction` starts where the preceding probe left the
base.** In that session `crab_probe` runs straight after
`crab_timeline.py`, with no pose reset between them, so after the arc it
starts at about +66.5 deg instead of +53.8. Run on the branch with
`arc_steering_inner_angle:=false`, the same session gives +0.09 deg as on
`main` (crab heading +54.0 deg; recorded on `main` earlier, +53.7 to
+54.1). On `empty_ground` the spin probe resets the pose before it, and
the result is unchanged.

**Not re-measured:** the `mixed_surface` and `rough_ground` sweeps of
"Measured: before and after the mass correction", which were measured with
the old arcs. **Isaac: NOT RUN** for arcs; `arc_probe.py` is gz-only.
Isaac's smoke test drives forward, crab and spin.

## Fixed: a reverse arc turned against the command in simulation (2026-12-04)

**Repo:** this one (`ranger_4wis_controller.py`) · **Found:** in review,
2026-12-04 · **Fixed:** 2026-12-04.

From the steering modes (2026-09-28) to this fix, with either arc setting,
the simulated controller (Gazebo and Isaac use the same one) turned a
reverse arc the wrong way: `linear.x` < 0, `linear.y` = 0, and a radius
|vx| / |wz| of at least 0.4764 m (below it the base spins in place). It
returned the turn rate as
|vx| / r times the sign of wz · vx. The base driver signs its steering by
wz · vx, so the real base turns with the sign of `angular.z` forward and
backward. On the robot on 2026-12-03 it turned with the sign of wz in both
backward arcs. The turn rate now takes the sign of wz, and its magnitude is
unchanged.

Gazebo, `empty_ground`, one reverse arc from rest (`arc_probe.py rev 0
-0.30 0 0.40`: 0.75 m backward, commanded to yaw counter-clockwise):

| | yaw rate, ground truth | heading over 6 s (commanded +137.5 deg) |
| --- | --- | --- |
| before the fix | -0.400 rad/s (-100 % of the command) | -135.7 deg |
| after the fix | +0.400 rad/s (100 %) | +135.8 deg |

No recorded simulation result in this file or a README used a reverse arc
(the robot's backward arcs of 2026-12-03 are not simulation). The arcs
of `arc_probe.py`, `crab_timeline.py` and the sweeps' scored drive
(`ekf_score.py`) are forward; the smoke and obstacle-map probes send no arc.

---

## Revert the xarm_ros2 pin once #180 merges

**Repo:** this one · **File:** `ranger_xarm.repos`
**Upstream PR:** [xArm-Developer/xarm_ros2#180](https://github.com/xArm-Developer/xarm_ros2/pull/180)

`ranger_xarm.repos` points at `S-abk/xarm_ros2` @ `8d01a1b`, which is the
upstream jazzy commit `3dc2b5e` plus one commit declaring the gripper's five
follower joints to ros2_control with `mimic="true"`.

That is needed because the sim runs on dartsim, which has no mimic constraint
support (gazebosim/gz-physics#432), so without it the gripper linkage comes
apart. The fork exists only so a clean clone works today instead of whenever
the PR lands.

When #180 merges: set the url back to `xArm-Developer/xarm_ros2` and pin the
merged commit. Nothing else changes.

**Do not verify the gripper from TF.** `robot_state_publisher` derives mimic
joints kinematically from the URDF, so `/tf` reports a correct, symmetric
gripper whether or not physics is enforcing the linkage. Measure what gz
publishes instead:

```bash
gz topic -e -t /world/empty_ground/dynamic_pose/info -n 1 | grep -A6 xarm_left_finger
```

Closed and working, the fingers sit at y = -0.0269 / +0.0269, symmetric about
the centreline, 0.0538 m apart. Broken, they sit at -0.0269 / +0.0444 and
0.0713 m apart while TF still insists on 0.0540.

---

## Measure the loaded rolling radius on hardware

`wheel_radius` is 0.100036 m, measured off the tyre in
`ranger_mini_v3_cad.stl` and corroborated by AgileX's own `wheel_v3.dae`
(node matrix 0.1003675). That is the **unloaded** radius: CAD does not
sag. On the real platform each tyre carries about 33 kg of the robot's
~132 kg (estimated, not weighed: about 39-42 kg on each rear tyre and
24-27 kg on each front one, since the centre of mass is about 6 cm aft of
the middle) and deflects, so the rolling radius under load is smaller by
an amount nobody has measured.

Both simulators inherit the same optimism, because the tyre is a rigid
collision sphere in each, so neither will ever reveal it.

It matters in one direction. The kinematics use `omega = v / r`, so a
radius larger than the true rolling radius makes the platform run **slow**
by that ratio, and odometry built the same way over-reports distance.
That is opposite in sign to the 0.1026 error already corrected, so the
two partly cancelled.

Measuring it needs no instrumentation:

1. Mark a wheel and the floor, drive a straight line over a measured
   distance at the payload the robot actually carries.
2. Count wheel revolutions, or integrate `/dynamic_joint_states` position
   with unwrapping.
3. `r_eff = distance / total_radians`.

Deliberately a ratio of two measured quantities with no clock in it,
which is what makes it immune to the sim-time trap in
`ranger_xarm_isaac`'s README, and it is the same quantity that showed
0.1026 was wrong. Then set `wheel_radius` (and the `ranger_4wis_controller`
default) from the loaded figure, or expose it as a parameter if the
payload varies enough to matter.

## Fixed in simulation, to confirm on the robot: `base_footprint` under `world` and `odom`

- **The fault.** The description welds `world -> base_footprint` by default (`fix_base_to_world`). Until this change, no real-robot launch file overrode that. With the base driver or the filter publishing `odom -> base_footprint`, the frame had two parents.
- **What it did.** The moving parent wins in every listener, `world` drops out of the tree, and MoveIt's planning frame (`world`) was cut off. Its lidar obstacle map never built, and MoveIt planned through obstacles as if the space were free. Reproduced without hardware: every arrival order, a late listener, and after the odometry stopped.
- **The fix.** The bring-up launch files weld the base only when nothing publishes its pose. With the base running, MoveIt plans in `odom` through a planar virtual joint (README, "Frames"). The two static `base_footprint -> base_link` publishers that duplicated the description's joint are gone.
- **How it is checked.** `tools/frames/check_frames.py` checks every bring-up combination for one parent per frame. `tools/smoke_test/obstacle_map.sh` checks the obstacle map with the base driven in simulation.
- **What it judges.** It checks the map at rest only, 2 s after the base stops, because arm motion is planned and executed only with the base at rest. While the base moves the map was not shown to be right: the worst count per run of stray cells off the obstacle ranged from 18 to 136 over six runs, all with `planning_frame:=odom`, far ground returns included. They are reported, not judged.
- **Open, cause not established (1).** Ground returns 3 m or more away recorded 0.105–0.135 m high, piling up at rest (up to 117 cells). Not pitch: the measured pitch and roll explain 3–16 % of them.
- **Open, cause not established (2).** While the base moved, stray cells other than those ground returns appeared in 5 of 16 legs and exceeded 50 in 2 (53 and 58); at rest they were 0 in every leg. Measured with `planning_frame:=odom`, in the last four of those six runs, four legs each: only those four recorded the far ground returns separately while driving. The 53 were a displaced copy of the obstacle (0.15–0.2 m off) in one snapshot, gone by the next; the others were not examined.
- **On a robot, 2026-11-28** (this workspace at `ad0d807`): `robot.launch.py planning_frame:=base_footprint` with arm, base, both lidars and both cameras gave one frame tree rooted at `odom` (`odom -> base_footprint` at 50 Hz, then `base_link`), the description served with no `world` link, and a lookup from `world` failing because the frame does not exist; `tools/frames/check_frames.py` passed there. Nothing was planned, executed or driven. Still not done on a robot: any MoveIt motion with the base running, looking at the obstacle map, the map's rebuild time after a clear, the filter (`ekf_odom_imu`), anything with `planning_frame:=odom`.

This is not the fault in the next entry. That one had `base_footprint` under `base_link`. Both show the same silence: tf2 replaces a parent without a warning.

## Backlog: small faults in the checks' own output

- **Smoke test readiness** (`tools/smoke_test/gazebo.sh`, `scenario`): `grep -q "$ready .*active"` also matches `inactive`. On 2026-12-04 a base run whose simulation never stepped printed "controllers active after 18 s" while no controller had been switched on. Match the state as a word (`" active"`).
- **`tools/smoke_test/probe.py`** stops with `KeyError: 'js'` (line 242) when no joint state arrived at all, after printing its failures. The run still fails, with a traceback in place of a line.
- **Obstacle-map check, T5 label** (`tools/smoke_test/obstacle_probe.py`). With no map at all (the welded control), T5 fails because there was no first map, but its line prints only the ratios, `[0.0, 0.0] (<= 0.1)`, beside FAIL. The line should say "no map".
- **NumPy warning in the obstacle-map check** (`tools/smoke_test/octomap_cells.py`, `apply`): `RuntimeWarning: invalid value encountered in matmul`, in every run. It most likely comes from non-finite cloud points: the cloud is read with `skip_nans=True`, which does not drop infinities. Not confirmed. Drop non-finite points before transforming.
- **`ranger_xarm_sensors` test `test_robot_includes_this_packages_camera_launch`** fails unless the workspace is built with `--symlink-install`. It compares the resolved camera launch path with the source tree, and a plain install copies the file. Also fails on `main`. Compare against the installed share directory instead, or skip without a symlink install.

## Resolved: the EKF heading fault was a two-parent TF tree

*(Dated 2026-09-27: not re-measured, no longer describes `main`; see the
note at the top.)*

Kept because the failure mode is worth recognising, not because the bug
is still open. (A different two-parent fault, `world` and `odom` over
`base_footprint`, is the entry above.)

`base_footprint` was enabled as a CHILD of `base_link`, while the EKF is
configured with `base_link_frame: base_footprint` and `publish_tf: true`
and therefore publishes `odom -> base_footprint`. The frame then had two
parents. tf2 allows exactly one, so the estimator's edge orphaned
robot_state_publisher's, and every lookup that had to cross the break
failed.

The IMU sits in `os_imu`, under `base_link`, on the far side of it.
`odom0` was unaffected because its `child_frame_id` is already
`base_footprint`, so it needs no lookup at all. The filter therefore
fused wheel velocity perfectly and never rotated:

```
                  pos err   % path    yaw err
wheel odometry     0.007 m   0.11%    +0.17 deg
EKF  (broken)      6.219 m  91.97%  -147.39 deg
EKF  (fixed)       0.093 m   1.39%    -0.01 deg
```

Fix: `base_footprint` is the ROOT, with `base_link` as its child, which
is the conventional layout for a mobile base and the one the EKF config
already assumed. The world weld moved to the root for the same reason.

What made this expensive to find:

- Nothing reports it. The filter runs, publishes at its configured rate,
  and its diagnostics say "functioning properly". The discard is visible
  only with `debug: true`, as "Could not transform measurement into
  base_footprint. Ignoring...".
- The transform resolves perfectly from any OTHER process, because the
  second parent only exists while the estimator is publishing. Every
  external check said the TF was fine.
- Half the inputs keep working, so the output looks plausible rather than
  absent.

The discriminator that found it, and the one to reach for next time: set
`base_link_frame` to the frame the sensor already hangs off. If the
measurement starts being fused, the target frame is the problem, not the
sensor, the data or the filter.

## Resolved: what the EKF buys across the four gz surfaces

*(Dated 2026-09-27: not re-measured, no longer describes `main`; see the
note at the top.)*

**Measured after the clock fix below**, all four worlds, five trials each
from a teleported fixed start, `sensors:=true odom_tf:=false`, 0
"jump back in time" warnings on any world (160 on rough ground before).
Reproduce with `run_surface_sweep.sh <world> 5`.

| surface | wheel odom pos | wheel odom yaw | EKF pos | EKF yaw |
| --- | --- | --- | --- | --- |
| `empty_ground` | 0.10 - 0.11 % | +0.16 - +0.18 deg | 0.09 - 0.14 % | <= 0.01 deg |
| `low_friction` (mu 0.25) | 0.42 - 0.45 % | +0.62 - +0.65 deg | 0.08 - 0.09 % | <= 0.05 deg |
| `mixed_surface` (31 mu 0.15 patches) | 2.2 - 3.9 % * | -4.6 - +0.4 deg * | 1.9 - 3.2 % * | <= 0.28 deg |
| `rough_ground` (101 bumps, 24 mm) | 22.9 - 47.0 % | +20.6 - +68.5 deg | 12.2 - 27.8 % | <= 0.87 deg |

\* `mixed_surface` trial 4 is excluded from the ranges and reported
separately: the base did not turn at all (net ground-truth heading
+0.0 deg against ~+138 deg in every other trial) while wheel odometry
believed it had turned +133 deg, giving 73.6 % wheel-odometry and 30.9 %
EKF error. The gyro was right (EKF yaw error -0.00 deg). Something
physical stopped the base following the arc -- likely a wheel caught on a
patch edge -- and it happened once in five.

**The EKF is now at least as good as wheel odometry on every surface.** The
earlier table put the flat-ground EKF at 1.39 % against wheel odometry's
0.10 %, and this file concluded that on a surface where dead reckoning is
already near-perfect the filter "can only add process noise". **That
conclusion is withdrawn**: it was the lagging clock, which inflated the
wheel twist that `odom0` fuses. With the clock fixed, flat ground is
0.09-0.14 % for the EKF, parity with wheel odometry, and low friction is
0.08-0.09 % against 0.42-0.45 %.

Heading is still where the filter earns its keep: sub-degree on every
surface, against wheel-odometry heading errors that reach 68 deg on the
bumps.

**These numbers are not directly comparable with the pre-fix ones.** The
clock fix changed how the robot drives, not only how it is measured:
`ranger_4wis_controller.py`'s PI wheel-speed loop ticks on a 10 ms ROS
timer with a fixed dt, so while the clock lagged it ran 2-4x less often
per simulated second. On rough
ground the base now consistently turns about 66 deg over a drive that
turns 138 deg on the flat, where before the net heading varied widely
between trials.

The EKF's residual position error on the bumps is translational. The gyro
observes rotation and corrects it, which is why yaw holds to a fraction
of a degree; nothing in this filter observes translation other than the
wheel twist, because `odom0_config` contributes vx and vy only and there
is no absolute position measurement anywhere in the graph. When the base
scrubs through an arc (see "gz under-rotates in arcs" below), the wheels
report motion the base did not make and the filter has no way to reject
it. Closing that gap needs lidar or visual odometry, not a better tuning
of this EKF.

An earlier per-segment probe here reported the arc and crab slide in
body-frame velocities. Those figures used the old inflated wheel twist
and an unverified world-frame assumption about ground-truth twist, and
have been removed.

### Harness bug found while measuring this

The first four trials scored the EKF at 22 - 109 %, including a straight
segment where wheel and ground-truth velocity agreed to three decimal places
yet the score claimed 2.06 m of error. That was the scorer, not the filter.
Each estimator lives in its own world frame; teleporting the base to a fixed
start zeroes ground truth but leaves the filter integrating from the heading
it already held, so the two frames sit at an angle and a raw displacement
difference scores that angle as error. `ekf_score.py` and `segprobe.py` now
rotate the estimator displacement by the initial heading difference first.
*(`segprobe.py` is not in this repository any more.)* The
flat-ground numbers were taken without a teleport, so they were never affected.

### `Detected jump back in time` on rough ground was not benign

This file once called these warnings harmless. They were the symptom of
the lagging clock described below: 160 of them on rough ground before
the fix, none on any world after it.

## Resolved: the gz clock lagged simulation under load

*(Dated 2026-09-27: not re-measured, no longer describes `main`; see the
note at the top.)*

**Repos:** both. **Fix:** `gz_clock_relay.py` replaces the stock clock
bridge in `sim.launch.py`; `wheel_odometry.py` computes twist from wheel
velocities.

### The fault

gz publishes `/clock` once per 1 ms physics step. The stock
`ros_gz_bridge` clock bridge relayed every tick, in order, never dropping
one, to every use_sim_time node -- 42 subscribers with the full stack up,
so ~42,000 deliveries a second. It sustained roughly a quarter of that
with a whole core pegged, and the shortfall accumulated as a backlog: ROS
time ran 2-4x slower than simulation on the rough-ground worlds (3.9 s
against 8.2 s of sim per 10 s wall on boxes, 2.2 s against 8.9 s on
domes). Everything stamped with ROS time inherited the lag; ground truth
and the bridged sensors, stamped by gz, did not.

Switching the bridge to the built-in `CLOCK` QoS profile (best-effort,
keep-last-1) did not help -- 0.57 against 0.74 -- because the cost was
the fan-out, not reliability.

### The fix, and the measurement

`gz_clock_relay.py` subscribes to gz `/clock` through gz-transport with a
250 Hz throttle, so excess ticks are dropped at the source and the ROS
clock always carries a current sim time. 250 Hz stays above the 150 Hz
controller_manager rate. Driving across the domes, the worst case:

| clock source | ROS clock rate / sim rate |
| --- | --- |
| stock bridge | 0.25 - 0.74 (load-dependent) |
| stock bridge, `CLOCK` QoS | 0.57 |
| `gz_clock_relay.py`, 250 Hz | 0.98 - 1.00 |

That alone was not enough for `wheel_odometry.py`. With 150 Hz joint
states stamped from a 250 Hz clock, each ~7 ms interval is recorded as
4 or 8 ms, and averaging travel/dt over that jitter still read 23-35 %
high -- the mean of the ratios exceeds the ratio of the means. The twist
now comes from the wheel *velocity* interface through the same least
squares as the pose, which needs no dt and so no clock: 0.350 m/s
against 0.350 m/s ground truth. Differencing stays as the fallback when
no velocity interface is present. Pose was never affected and is still
integrated from wheel travel.

The same change fixes the latent bug noted earlier: a repeated stamp
used to discard that step's wheel travel, because the position was
consumed before the `dt <= 0` early return. Pose now integrates
unconditionally and the fallback twist carries such travel into the next
interval.

### Earlier findings that stand

The "+178 % gz slip" was this artifact, and the edge hypothesis with it:
measured dt-free, gz does not slip on straights over boxes (0.2 %) or
domes (0.4 %). `rough_rounded.sdf` stays in the tree as a same-grid,
edgeless variant. Eliminated as causes of the gz/Isaac gap: geometry and
collider, Isaac wheel friction, Isaac timestep, PhysX contact offset.

## Diagnosed and fixed on rough ground: gz under-rotated in arcs because its wheel speed loop was too soft

*(Dated 2026-09-27: not re-measured, no longer describes `main`; see the
note at the top. The flat arc's 100 % below is 80 % on `main` today.)*

**Probe:** `arc_probe.py` drives 6 s straight onto the terrain, then holds
the scored arc (vx 0.30 m/s, wz 0.40 rad/s) and logs, per corner, target
against actual wheel speed and steer angle, wheel effort against the
30 N m clamp, a rigid-body fit of the four wheel velocities, and
ground-truth yaw rate -- which is frame-independent, unlike planar twist.

Flat ground is the control and is exact: every wheel on target, efforts
about 0.2 N m, fit residual 0.0000 m/s, yaw rate 100 % of command, 137.6
deg over a 137.5 deg arc.

On `rough_ground`, three runs, all within a degree of each other:

| | result |
| --- | --- |
| steer angles | exactly on target at every corner |
| wheel efforts | 0.6 - 8.5 N m mean, at the 30 N m clamp 0 % of the time |
| wheel speeds | -27 % to +4 % against target |
| wheel rigid-body fit residual | 0.085 - 0.095 m/s (four wheels disagree) |
| yaw rate implied by the wheels | 0.356 - 0.371 rad/s |
| ground-truth yaw rate | **0.236 - 0.237 rad/s, 59 % of command** |
| heading over the arc | 82 - 84 deg against 137.5 |

So the knuckles are not being knocked off angle, and the drive is not
torque-limited -- it has 20+ N m of headroom it never uses. The wheels
simply miss their speeds under bump loads, stop agreeing on one body
motion, fight, and the base scrubs.

Whether that is cause or symptom was settled by stiffening only the
speed loop (`wheel_kp`, `wheel_ki` scaled together) on the live sim:

| gains | ground-truth yaw rate | heading over the arc | efforts at clamp |
| --- | --- | --- | --- |
| 1x (stock: kp 1.5, ki 4.0) | 59 % | 83 deg | 0 % |
| 3x | 91 % | 123 deg | 32 - 44 % |
| 5x | 98 % | 132 deg | 32 - 46 % |
| 10x | 101 - 105 % | 132 - 141 deg | 42 - 56 % |

Rotation tracks drive stiffness monotonically and reaches the full turn,
so **the cause is the drive, not the contact**: the bumps deliver the arc
once the wheels hold their speeds. This is the gz/Isaac rough-ground gap.
Isaac's velocity drive (damping 1e3) is effectively a stiff speed source
and never had the problem.

### The stiffened loops are not a fix

From 3x upwards the loop chatters: efforts sit at the clamp a third to
half the time with means near zero, and the fit residual rises to
0.43 - 0.53 m/s. The wheels reach their target speeds only on average.
The loop closes over DDS -- speed feedback from `/dynamic_joint_states`,
effort out through a topic, a 10 ms timer -- and the latency that adds
limits how stiff it can be. Whether the chatter is inherent to that
latency or excited by the bumps has not been tested (it would show up on
flat ground at 5x if inherent).

### The velocity drive: tried, and it closes the gap

`sim.launch.py wheel_drive:=velocity` (now the default) sends wheel
speeds to dartsim's own joint velocity drive, capped by the 60 N m joint
effort limit, instead of closing a PI loop over DDS. The controller and
xacro pieces now match on both branches: `command_mode` in
`ranger_4wis_controller.py`, `wheels_command_interface` in the xacro,
both defaulting to effort, and the expanded default URDF is byte-identical
to before.

**The rigid-constraint failure does not occur on dartsim.** A commanded
spin in place yields 100 % of its yaw rate (170 deg against 172; the gap
is the ramp-up), where bullet-featherstone gave under 10 %.

Arc on rough ground, `arc_probe.py`:

| | effort, stock | effort, 5x gains | velocity drive |
| --- | --- | --- | --- |
| wheel speed error | -27 to +4 % | -4 to +9 % (chattering) | 0 % |
| wheel fit residual | 0.09 m/s | 0.49 m/s | 0.0005 - 0.001 m/s |
| yaw rate vs command | 59 % | 98 % | 98 % |
| heading over the arc | 83 deg | 132 deg | 134 - 135 deg of 137.5 |

Four-surface sweep, five trials each, 0 clock warnings, velocity
controller and velocity mode confirmed on every world:

| surface | effort: wheel odom / EKF | velocity: wheel odom / EKF |
| --- | --- | --- |
| `empty_ground` | 0.10 - 0.11 % / 0.09 - 0.14 % | 1.04 - 1.10 % / 0.14 - 0.20 % |
| `low_friction` | 0.42 - 0.45 % / 0.08 - 0.09 % | 0.38 - 0.40 % / 0.43 - 0.45 % |
| `mixed_surface` | 2.2 - 3.9 % / 1.9 - 3.2 %, 1 of 5 failed | 1.2 - 2.7 % / 0.11 - 0.64 %, **3 of 5 failed** |
| `rough_ground` | 22.9 - 47.0 % / 12.2 - 27.8 % | **3.5 - 8.4 % / 0.77 - 1.84 %** |

Rough ground is now comparable to Isaac (0.43 - 4.47 % / 0.54 - 2.89 %),
with net heading 125 - 136 deg instead of about 66. **The gz/Isaac
rough-ground gap was the drive.**

### Why the default stays effort: transition scrub

*(Superseded: `sim.launch.py`'s `wheel_drive` now defaults to `velocity`.)*

The velocity drive regresses elsewhere. On flat ground wheel odometry
carries a constant +1.33 deg heading error in every trial. Per segment,
heading being frame-free:

| segment | truth | wheel odom | error |
| --- | --- | --- | --- |
| straight | -0.00 | -0.00 | +0.00 |
| arc | +137.24 | +136.63 | -0.61 |
| crab | -0.28 | +1.75 | **+2.03** |
| straight | +0.17 | +0.07 | -0.09 |

It comes from the transitions, mostly into the crab, where the knuckles
sweep 0 -> 90 deg. A stiff velocity servo spins the wheels at full speed
throughout, so they push the base while still pointing the wrong way; the
base yaws slightly and the wheel kinematics, read from the measured steer
angles, stop agreeing. The effort loop's soft ramp-up had masked this.

The `mixed_surface` failures look related but are not diagnosed: three
of five trials came out deterministically identical (5.73 m path, +48 deg
net heading against +134, wheel odometry 49 %, EKF 24.6 %), a bimodal
outcome depending on small differences in how the base meets the 8 mm
low-grip patches. The effort drive had one such failure in five.

The `low_friction` EKF moving from 0.08 % to 0.44 %, now slightly worse
than wheel odometry, is also unexplained.

### The steering convergence gate: flat fixed, rough held, two regressions left

In velocity mode `ranger_4wis_controller.py` now scales each wheel's
speed by max(0, cos(steer error)) ** `steer_gate_power`, using the
measured knuckle angle from `/dynamic_joint_states`. Flat-ground heading
error per segment:

| gate | arc | crab | total |
| --- | --- | --- | --- |
| none | -0.61 | +2.03 | +1.33 |
| power 1 (plain cosine) | -0.60 | +0.79 | +0.14 |
| power 3 (default then; now 10) | -0.59 | +0.11 | -0.53 |

The gate removes the crab scrub. Power 1's small total is partly
cancellation between the arc and the crab; per segment, power 3 is
better. The arc's -0.6 deg is unchanged at every power, so it is not a
steering transition. The steady arc is exact (wheels and truth both
0.400 rad/s), which points at the abrupt stop at its end: a stiff drive
halts the wheels while the base's inertia carries it on. Not pursued.

Four-surface sweep with the gated velocity drive, five trials each, all
healthy:

| surface | effort drive | velocity, ungated | velocity, gated |
| --- | --- | --- | --- |
| `empty_ground` wheel / EKF | 0.10 / 0.09 - 0.14 % | 1.04 - 1.10 / 0.14 - 0.20 % | 0.06 - 0.18 / 0.16 - 0.19 % |
| `low_friction` | 0.42 - 0.45 / 0.08 - 0.09 % | 0.38 - 0.40 / 0.43 - 0.45 % | 0.44 - 0.46 / 0.68 - 0.69 % |
| `mixed_surface` | 1 of 5 failed | 3 of 5 failed | 2 of 5 failed |
| `rough_ground` | 22.9 - 47.0 / 12.2 - 27.8 % | 3.5 - 8.4 / 0.77 - 1.84 % | 0.72 - 9.19 / 0.85 - 1.87 % |

Resolved: the flat-ground regression. Held: rough ground, still
comparable to Isaac.

Still open:

- **`low_friction` EKF, 0.08 % under effort, 0.68-0.69 % gated.** Wheel
  odometry is unchanged (0.44-0.46 %) and EKF heading is within
  0.05 deg, so the filter is adding position error on top of an input
  that is already good. Remarkably consistent across trials. The gate
  made it worse than ungated (0.43-0.45 %). Unexplained; a candidate is
  the EKF's velocity model smoothing through the stiff drive's abrupt
  stops.
- **`mixed_surface` failures, 2 of 5.** Same signature as before: the
  base turns 46-53 deg of a 134 deg drive while wheel odometry believes
  it turned the full amount, and the EKF heading stays within 0.2 deg.
  The failing trials repeat almost exactly, so this is a bimodal outcome
  in how the base meets the 8 mm low-grip patches, and five trials per
  drive is too few to say the drives differ. It may also simply be
  realistic: a stiff drive on mu 0.15 patches under some wheels.

**`velocity` is now the gz default** (`sim.launch.py wheel_drive`,
`run_surface_sweep.sh WHEEL_DRIVE`, and the controller's own
`command_mode`, so a node restarted by hand does not send PI torques to a
velocity controller). The velocity drive is far better on rough ground
and matches both Isaac and how a real motor controller behaves; the
effort drive remains available with `wheel_drive:=effort` and is better
by centimetres on `low_friction` and possibly on `mixed_surface`. The
xacro's `wheels_command_interface` still defaults to effort, because it
is a description default other consumers read and the gz launch always
passes it explicitly.

Smoke-tested with no arguments: the launch loads
`JointGroupVelocityController` with the controller in velocity mode at
gate power 3, and scores match the gated sweep (rough ground
2.72 % / 0.90 % and 8.73 % / 1.99 %; flat 0.11 % / 0.17 %).

**Isaac keeps the gate off** (`steer_gate_power: 0.0` in
`ranger_xarm_isaac/launch/control.launch.py`), now on measurement rather
than caution; see the next section. *(Superseded: `control.launch.py` no
longer passes `steer_gate_power`, so Isaac uses the controller's default,
10.)*

### The gate in Isaac: better motion, worse scores, and why

Tested on the regenerated USD (committed defaults: mu 1.2, contact
offsets unset). Isaac provides the measured steer positions the gate
needs on `/dynamic_joint_states`.

Physically the gate does its job. Through the crab the base should not
turn at all; ungated it yaws +2.42 and +2.57 deg, gated +0.40 and +0.36.

The scores go the other way on flat ground, and the reason is in wheel
odometry, not the gate:

| Isaac flat | wheel odom | EKF |
| --- | --- | --- |
| gate off | 0.15 - 0.32 % (heading +/-0.15 deg) | 0.20 - 0.51 % |
| gate on | 1.24 - 1.35 % (heading ~+2.0 deg) | 0.32 - 0.62 % |

Rough ground, paired from identical starts in fresh sessions: gate off
3.98 % / 1.94 % and 1.00 % / 0.65 % (wheel / EKF), gate on 3.73 % /
0.94 % and 0.70 % / 0.63 %. Neutral to slightly better, within what two
pairs can resolve.

## Found: the crab yaw is wheel slip during the knuckle sweep, caused by the 4WIS controller

*(Dated 2026-09-27: not re-measured, no longer describes `main`; see the
note at the top. The power-10 sweep's 0.13 % on `empty_ground` below is
0.24 % on `main` today.)*

It is not an odometry-model error. Driving the steer and wheel
controllers directly (`crab_probe.py`), wheel odometry is exact: a
knuckle sweep with the wheels held produces 0.00 deg, a steady crab at a
held 90 deg +0.02 deg against truth, and the stop -0.02 deg. The knuckle
geometry rules out steering-induced rolling too: the steer axis is
vertical through the wheel centre and the tyre sphere is centred there,
so the contact point sits on the steer axis.

The error appears only when `ranger_4wis_controller.py` runs the
transition. `crab_timeline.py` reproduces the scored drive's arc -> stop
-> crab and splits the crab at the moment all four knuckles are within
1 deg of 90:

| configuration | sweep: odom / truth / error | steady crab error | stop error |
| --- | --- | --- | --- |
| gz, gate on | +1.86 / +1.84 / +0.03 | -0.01 | -0.06 |
| gz, gate off | +1.85 / +0.36 / **+1.49** | -0.00 | -0.06 |
| Isaac, gate on | +1.35 / +0.22 / **+1.13** | +0.08 | -0.03 |

Every bit of the error arises in the ~0.4 s sweep. Before the crab the
knuckles still hold the arc's angles, and every wheel then targets +90
deg, so the front knuckles swing 66-75 deg and the rear ones 105-114.
During that swing the wheels are driven in mutually inconsistent
directions: ungated, all four run at full speed from the first instant
at whatever angle they happen to be at; with the per-wheel gate, each
wheel waits only for its OWN knuckle, so the fronts are driving
(0.13-0.22 m/s) while the rears are still near zero. Either way the
wheels' motion implies 1.4-1.9 deg of yaw, which is what wheel odometry
integrates. How much of that the base actually does depends on how each
engine resolves the conflicting tyre forces -- from 0.2 deg (Isaac, gated)
to 1.8 deg (gz, gated). The rest is slip, which wheel odometry cannot
observe.

That explains every row of the earlier cross-simulator table, including
why the gate "made Isaac worse": it reduced Isaac's real scrub but left
the wheels' implied yaw in place.

### Fixed: gate all four wheels on the worst knuckle

`steer_gate_mode: common` (the default; `per_wheel` stays selectable)
scales every wheel by the same factor, taken from the knuckle furthest
from its target, so none drives until all have nearly converged and
they ramp together. The sweep into the crab, `crab_timeline.py`:

| | sweep: odom / truth / error |
| --- | --- |
| gz, gate off | +1.85 / +0.36 / +1.49 deg |
| gz, per-wheel gate | +1.86 / +1.84 / +0.03 |
| gz, common gate | **+0.07 / +0.25 - +0.31 / -0.17 - -0.24** |
| Isaac, per-wheel gate | +1.35 / +0.22 / +1.13 |
| Isaac, common gate | **+0.00 - -0.01 / -0.00 - -0.01 / +0.01** |

The implied yaw is gone in both simulators, and so is almost all of the
real unwanted yaw: the base now stays straight through the transition
instead of turning up to 1.8 deg.

gz four-surface sweep, velocity drive, five trials each, all healthy:

| surface | effort | per-wheel gate | common gate |
| --- | --- | --- | --- |
| `empty_ground` wheel / EKF | 0.10 / 0.09 - 0.14 % | 0.06 - 0.18 / 0.16 - 0.19 % | 0.14 - 0.15 / 0.23 - 0.24 % |
| `low_friction` | 0.42 - 0.45 / 0.08 - 0.09 % | 0.44 - 0.46 / 0.68 - 0.69 % | 0.75 - 0.79 / 0.75 - 0.79 % |
| `mixed_surface` | 1 of 5 failed | 2 of 5 failed | 1 of 5 failed; the rest 1.8 / 0.8 % |
| `rough_ground` | 22.9 - 47.0 / 12.2 - 27.8 % | 0.72 - 9.19 / 0.85 - 1.87 % | 2.0 - 5.3 / 1.3 - 2.1 % |

Isaac, same USD and starts as the earlier gate tests:

| | gate off | per-wheel gate | common gate |
| --- | --- | --- | --- |
| flat, wheel / EKF | 0.20 - 0.40 / 0.22 - 0.30 % | 1.24 - 1.35 / 0.32 - 0.62 % | 0.17 - 0.25 / 0.23 - 0.29 % |
| rough trial 1 (origin) | 3.98 / 1.94 % | 3.73 / 0.94 % | 2.57 / 1.49 % |
| rough trial 2 | 1.00 / 0.65 % | 0.70 / 0.63 % | 0.82 / 0.72 % |

(The gate-off rough pair is from the earlier session: at power 0 the
gate returns the speeds untouched, and the USD, world and start are the
same.)

**Isaac now runs the gate too.** It is at least as good as off on every
Isaac check and removes the real crab scrub, which was the only reason
it was pinned off; both simulators now run the same controller
configuration.

### Fixed: `low_friction`, by limiting wheel acceleration

The candidate was right. A velocity drive is stiff, so it started and
stopped the wheels instantly and the base's inertia skidded the tyres at
every segment boundary, worst on low grip. Per-segment heading on
`low_friction`:

| | arc (incl. its stop) | crab | total |
| --- | --- | --- | --- |
| no limit | -1.15 deg | +0.23 | -0.92 |
| limit 1.0 m/s^2 | **+0.07** | +0.24 | +0.30 |

`max_wheel_accel` (m/s at the tyre per second; default 1.0, 0
disables) limits how fast the commanded wheel speeds may change. It is
applied to the four wheels as a set, by one common factor, so a ramp
keeps the inner/outer speed ratio and stays consistent with one body
twist -- the same lesson as the common gate. The default sits below the
skid threshold mu*g of every world: 2.45 m/s^2 at mu 0.25, 1.47 on the
mu 0.15 patches.

`low_friction`, five trials, gz:

| | wheel odom | EKF |
| --- | --- | --- |
| effort drive | 0.42 - 0.45 % | 0.08 - 0.09 % |
| velocity, common gate | 0.75 - 0.79 % | 0.75 - 0.79 % |
| velocity, common gate, 1.0 m/s^2 | **0.20 - 0.22 %** | **0.06 %** |

The velocity drive now beats the effort drive on the surface where it
was clearly worst. The crab's +0.24 deg is a separate small residual.

### The limit on every surface, and in Isaac

gz, five trials each, all healthy (0 clock warnings, 0 duplicate
servers):

| surface | common gate, no limit | common gate + 1.0 m/s^2 |
| --- | --- | --- |
| `empty_ground` wheel / EKF | 0.14 - 0.15 / 0.23 - 0.24 % | 0.23 - 0.25 / **0.05 - 0.06 %** |
| `low_friction` | 0.75 - 0.79 / 0.75 - 0.79 % | **0.20 - 0.22 / 0.06 %** |
| `mixed_surface` | 1 of 5 failed | **0 of 5 failed**, 2.7 - 2.9 / 0.50 - 1.14 % |
| `rough_ground` | 2.0 - 5.3 / 1.3 - 2.1 % | 2.4 - 7.2 / 0.86 - 1.86 % |

The limit also removed the `mixed_surface` failures, the bimodal
outcome that had survived every earlier change: the base turning ~48 deg
of a 134 deg drive. Those were most likely the same skid, triggered on
the mu 0.15 patches, where the skid threshold is lowest. Flat-ground
wheel odometry is slightly worse (0.23 against 0.14 %, a steady
+0.34 deg heading), but the EKF there is the best it has been.

Isaac, same USD, worlds and starts as the earlier gate tests (with the
limit at 0 the controller returns the speeds untouched, so the common
gate results are the limit-off baseline):

| Isaac | common gate, no limit | common gate + 1.0 m/s^2 |
| --- | --- | --- |
| flat, wheel / EKF | 0.17 - 0.25 / 0.23 - 0.29 % | **0.08 - 0.12** / 0.15 - 0.47 % |
| rough trial 1 (origin) | 2.57 / 1.49 % | 2.99 / 1.59 % |
| rough trial 2 | 0.82 / 0.72 % | 0.70 / 0.77 % |

No regression in Isaac, and flat-ground wheel odometry improves; the
rough pairs are neutral within what two can resolve. **Isaac now runs
the limit too**, so both simulators again share one controller
configuration: velocity drive, common gate at power 3, 1.0 m/s^2.

Isaac's EKF heading errors (+0.5 to +1.0 deg on flat) are larger than
its wheel odometry's. They predate the limit and match the earlier
observation that Isaac's IMU publishes at ~34 Hz with the render tick;
integrating a gyro that slowly loses yaw. Not a controller issue.

### The crab residual: rear knuckles arriving late

With the common gate at power 3 and the acceleration limit, a small
error was left in the crab (+0.24 deg on `low_friction` over the whole
segment). `crab_timeline.py` puts all of it in the ~0.4 s sweep. Entering
a crab from an arc, the rear knuckles swing 105-114 deg against the
fronts' 66-75, so at t = 0.2 s the fronts are within 5-6 deg of 90 and
the rears still 18-24 deg off -- and power 3 lets the wheels drive at
76 % of the gated speed at 24 deg. The base really turns, and wheel
odometry, reading the measured angles, misses it.

| sweep into the crab | base's real turn | odometry error |
| --- | --- | --- |
| gz flat, power 3 (default) | +0.21 / +0.22 deg | -0.16 / -0.17 deg |
| gz flat, power 10 | +0.07 | -0.06 |
| gz `low_friction`, power 3 | +0.16 | -0.11 |
| gz `low_friction`, power 10 | +0.04 | -0.03 |

Full scored drive on `low_friction`: crab segment +0.24 -> +0.12 deg,
drive total +0.30 -> +0.18 deg. A sharper gate cuts the residual three-
to fourfold. The cost is a slower start into any steered transition --
the wheels reach speed about 0.1 s later -- and power 10 also slows arc
entries (a 24 deg steer change gates to 0.40 instead of 0.76).

**Power 10 is now the default**, after rerunning the sweeps:

| gz, five trials | power 3 (wheel / EKF) | power 10 |
| --- | --- | --- |
| `empty_ground` | 0.23 - 0.25 / 0.05 - 0.06 % | **0.13 / 0.04 - 0.05 %** |
| `low_friction` | 0.20 - 0.22 / 0.06 % | **0.11 - 0.12 / 0.04 - 0.06 %** |
| `mixed_surface` | 0 of 5 failed, 2.7 - 2.9 / 0.50 - 1.14 % | 0 of 5 failed, **1.0 - 2.7 / 0.14 - 0.80 %** |
| `rough_ground` | 2.4 - 7.2 / 0.86 - 1.86 % (EKF mean 1.38) | 1.9 - 9.5 / 1.19 - 2.20 % (EKF mean 1.96) |

| Isaac | power 3 | power 10 |
| --- | --- | --- |
| flat, wheel / EKF | 0.08 - 0.12 / 0.15 - 0.47 % | 0.08 - 0.11 / 0.12 - 0.45 % |
| rough trial 1 (origin) | 2.99 / 1.59 % | 2.84 / 1.31 % |
| rough trial 2 | 0.70 / 0.77 % | 0.69 / 0.80 % |

Better on the three smoother surfaces, the same in Isaac. `rough_ground`
in gz is marginally worse on the mean, and that is probably noise rather
than the gate:

- The obvious mechanism is ruled out. `arc_probe.py` on rough ground at
  power 10 shows the steady arc exact -- every wheel on target, fit
  residual 0.0005 m/s, yaw rate 98 %, 138 deg of 137.5 -- so bump-jolted
  knuckles are not making the gate throttle the wheels mid-arc.
- Rough-ground trials diverge from identical starts. The first Isaac
  power-10 session scored 10.05 % / 3.04 % from the origin with the base
  turning only 119.5 deg; a fresh session from the same origin scored
  2.84 % / 1.31 % and turned 130.5 deg, matching power 3. The two worst
  gz power-10 trials are likewise the ones where the base diverged to
  ~126 deg, and power 3 had one of those too.

**Method note.** Single rough-ground trials can differ by 11 deg of net
heading from an identical start, in Isaac as well as gz. One pair of
trials cannot separate settings on rough ground; a regression seen there
should be repeated from a fresh session before it is believed.

**Shortest-path steering was tried and rejected.** Letting each knuckle
reach +/-90 from whichever side is nearer (the rears go to -90 with the
wheel reversed) makes the sweeps symmetric, 66-75 deg each, but it is
worse: the base turns -0.38 deg at power 3 and -0.19 at power 10, with
odometry reading exactly 0.00. Mid-sweep the front wheels push slightly
forward and the reversed rears slightly back, so each side fights
fore-and-aft; no rigid-body motion matches that, so odometry fits "no
turn", while the unequal front/rear tyre forces (the arm loads one end
more) turn the base anyway. Removed rather than left as a switch.

### The last ~0.1 deg is a physics-engine artifact

What remained at power 10 (~0.1 deg on `low_friction` in the full drive:
odometry 0.00, truth -0.12, repeatable) is not the controller or the
odometry.

- **Not the knuckles' reaction torque.** Swinging the knuckles with the
  wheels held (`crab_probe.py`, direct control) turns the base 0.00 deg,
  even on `low_friction`, from either start angle.
- **It depends on the world heading the crab happens at.** Varying the
  arc before it (`crab_timeline.py <arc seconds>`):

| crab at world heading | kind | base's real turn during the sweep |
| --- | --- | --- |
| +41.2 deg | diagonal | -0.10 deg |
| +133.7 deg | diagonal | -0.11 deg |
| -139.2 deg | diagonal | -0.10 deg |
| +68.5 deg | 21.5 deg off axis | +0.03 deg |
| -157.4 deg | 22.6 deg off axis | -0.05 deg |
| +176.4 deg | axis | +0.04 deg |
| -88.4 deg | axis | +0.02 deg |

All three diagonals give -0.10/-0.11 deg and the axes +0.02 - 0.04.
That is the signature of a friction pyramid aligned to the world X/Y
axes -- friction capped separately along each world axis, so a slipping
contact finds a different limit depending on its direction -- rather
than a true friction cone. The full scored drive happens to reach the
crab at ~137 deg, a diagonal, which is why it showed the largest value.
Real friction does not depend on world direction, so there is nothing
left to fix in the controller or the odometry for the crab.

`crab_timeline.py` now treats a knuckle at -90 as converged, so it
reads correctly with any steering scheme.

Also found while testing: `steer_gate_power:=3` on the command line
crashed the node, because rclpy rejected the integer for a parameter
declared as a double. It now uses dynamic typing and accepts either.

### Environment faults (still stand)

A Gazebo server survived teardown for hours and served a second
`/controller_manager` from its in-process `gz_ros2_control` -- find gz
with `pgrep -f "gz sim"`, since its process name is `ruby`. Stale Fast DDS
segments in `/dev/shm` compound it. `run_surface_sweep.sh` starts each
launch in a process group of its own and tears down only those two groups
(interrupt, 20 s, then kill), and reports how many of their processes are
left. It no longer kills by name across the machine or deletes
shared-memory files, since both reach processes it did not start: its
earlier name patterns once killed the shell that invoked it mid-sweep. `grep` is unreliable on USD crate files. The earlier
5-8x vertical-acceleration comparison was confounded by mismatched IMU
rates. The per-segment "truth vx/vy" decomposition assumed world-frame
ground-truth twist, which is unverified for either simulator.

## Added: KISS-ICP lidar odometry in the EKF (`lidar_odometry:=true`, off by default)

*(Dated 2026-09-27: not re-measured, no longer describes `main`; see the
note at the top.)*

KISS-ICP runs on the Ouster cloud, `lidar_odometry_relay.py` re-anchors its
pose into the EKF's odom frame, and the EKF fuses x, y and yaw as absolute
measurements at each scan's time (`smooth_lagged_data`). The relay only
publishes while the scene's horizontal structure can constrain scan matching
and each step's heading agrees with the gyro-held EKF; after an interruption
it re-anchors to the EKF's own pose.

Scored with `ekf_score.py`, position error as % of path, paired against
wheels + gyro in the same run:

| sim, world | conditions | fused | wheels + gyro | KISS-ICP alone |
|---|---|---|---|---|
| gz rough_room | default DDS, lidar ~5.6 Hz, noise-free | 0.05, 1.25, 1.12, 0.24, 0.30, 1.21, 1.12, 1.37 | 1.53, 2.20, 1.49, 1.18, 1.90, 1.27, 1.10, 2.08 | 0.05, 1.17, 1.06, 0.24, 0.30, 1.22, 1.13, 1.39 |
| gz rough_room | large-SHM DDS, lidar 10 Hz, noise-free | **30.4, 27.2, 26.8, 27.6** | 1.83, 1.53, 1.73, 1.05 | same as fused |
| gz outdoor_terrain_room | large-SHM DDS, lidar 10 Hz, noise-free | 2.77, 2.70, 2.71 | 1.56, 1.46, 0.21 | 2.83, 2.70, 2.71 |
| gz outdoor_terrain_room | large-SHM DDS, lidar 10 Hz, 1 cm noise | 0.28, 0.48, 0.29 | 1.10, 1.25, 0.15 | 0.28, 0.48, 0.29 |
| Isaac rough ground + room | large-SHM DDS, lidar 10 Hz | 1.27, 1.34, 3.07 | 1.52, 1.61, 1.58 | 1.24, 1.34, 3.07 |
| Isaac outdoor terrain + room | large-SHM DDS, lidar 10 Hz | 1.30, 1.25, 1.29 | 0.60, 1.18, 0.80 | 1.31, 1.23, 1.31 |
| gz empty_ground, rough_ground; Isaac rough ground | — | identical to wheels + gyro (lidar never trusted) | 0.04 / 2.2 / 1.5 - 2.8 | 28 - 186 |

In Isaac the fused heading error was 0.01 - 0.13 deg against 1.0 - 3.2 deg
for wheels + gyro: Isaac's gyro spikes on rough ground, and there the lidar
heading is worth more than the position.

The bold row is the one failure the relay cannot see: KISS-ICP under-counted
distance by 13 - 15 % with a perfect heading, and a slow scale error passes
both checks (heading fine, ~5 mm per step). Wheel distance cannot referee
it either, because wheel slip over-counts and looks the same. The cause was
the gz lidar having no noise at all: its floor returns are perfect rings
that move with the sensor, and each registration was pulled slightly
towards "not moving". Fed the full 10 Hz, that compounds; at the ~5.6 Hz
the default DDS let through it mostly did not. Hashing the clouds during a
drive ruled out repeated scans (96 of 96 distinct). With the 1 cm Gaussian
range noise of a real Ouster (now in `sensors_gazebo.xacro`) the same
terrain gives 0.28 - 0.48 %. A scale error from any other cause would still
go through.

Fault injection (floor-cropped cloud at real time, which makes KISS-ICP lose
its z/pitch constraint): KISS-ICP 13.95 % / -48 deg -> fused 0.37 %;
KISS-ICP 41 % / +153 deg -> fused 3.47 % against 2.02 % without lidar
(contained, not eliminated: some error enters before the heading jump).

What was tried and measured on the way, so nobody retries it:

- **Velocity fusion** (differential mode, or the relay publishing a twist):
  KISS-ICP's per-scan velocity is ~3x noisier than the wheels' (0.037 vs
  0.011 m/s RMS); the fused velocity was worse than the wheels alone and the
  score worse than the baseline. Its pose is good because per-scan errors
  cancel, which velocity fusion throws away.
- **Pose without yaw:** the anchored positions carry KISS-ICP's heading, and
  the EKF rotated itself ~3 deg to reconcile them with the gyro (here, with
  the drift before the bias corrector's first stationary window).
- **Blocking TF lookups in the relay** stalled it for seconds; the stale
  poses it then published dragged the EKF back 0.45 m. It now reads the
  EKF's odometry history and holds scans until the EKF catches up.
- **A tight per-step translation check** ratcheted error in (see the relay
  docstring). It now only catches gross jumps (0.5 m).
- **Cropping the floor** removed the saw-tooth bias on flat ground
  (KISS-ICP 1.0 % -> 0.02 %), but on rough ground KISS-ICP then failed every
  trial. The bias was the noise-free simulated floor, which lidar noise now
  breaks up, so there is no crop.

Simulation limits, not properties of the design:

- The cloud rate was never gz's rendering: a 2 - 3 MB cloud exceeds Fast
  DDS's 512 KB shared-memory segment, falls back to loopback UDP, and the
  default 212 KB receive buffer drops scans (gz 5.6 Hz, Isaac 1.7 Hz, UDP
  `RcvbufErrors` climbing). `ranger_xarm_bringup/config/fastdds_large_shm.xml`
  exported in every process fixes it (10 Hz in both). The same applies to
  the real Ouster driver and KISS-ICP in separate processes.
- Every world `make_surface_worlds.py` writes keeps the base file's name,
  `empty_ground`, so gz services live at `/world/empty_ground/...` whatever
  the file. An earlier "RTF 0.3" run here called
  `/world/rough_room/set_physics`, which does not exist; `gz service` timed
  out and still exited 0, so those runs were at normal speed, and a
  conclusion drawn from them ("evaluate gz at RTF 0.3") has been withdrawn.
  The one call that did apply, on `empty_ground`, left the robot unable to
  drive; not investigated.
- Isaac published the Ouster's transform under its prim name (`sensor`), so
  nothing connected `os_lidar` to the robot and KISS-ICP reported motion
  in the lidar's yawed frame, i.e. backwards; the scan origin was also
  72 mm above `os_sensor` instead of 36. Fixed on the Isaac side: the
  asset already carries the offset, and `os_sensor -> os_lidar` is now
  published statically as the real driver does. With the frame missing the
  relay never trusted the lidar, so the fused result stayed equal to
  wheels + gyro rather than going wrong.
- The heading check was 2 deg per step. Isaac's gyro spikes 2 - 3 deg in
  0.1 s on bumps; each false alarm re-anchored onto the EKF's error. Real
  registration failures jumped 16 - 48 deg, so it is now 5 deg.
- `rough_room`'s bump lattice (0.275 m effective x period) makes KISS-ICP's
  position flip by ~0.12 - 0.27 m and back. The outdoor terrain has no
  lattice; see its section below.

Untested: the real robot. On hardware, export `fastdds_large_shm.xml` in
the driver's and the EKF's shells and check `/ouster/points` arrives at the
sensor rate, check the Ouster's `t` field reaches KISS-ICP (deskew), and
that a raised arm does not enter the 0.8 m `lidar_min_range`.

## Added: outdoor rough terrain (`outdoor_terrain.sdf`, Isaac `--terrain`)

*(Isaac's `--terrain` and `--room` options are no longer in
`ranger_xarm_isaac`; the gz worlds below remain.)*

*(Dated 2026-09-27: not re-measured, no longer describes `main`; see the
note at the top.)*

The bump worlds sit on a lattice, and the wheels (y = +/-0.185 m) run
between its rows (y = 0, +/-0.55 m, each +/-0.08 m wide). On the scored
drive a wheel was on a bump for 25 % of the distance and never on the first
straight; the rest was flat floor. It was seen driving straight past every
bump in the Isaac GUI.

`models/outdoor_terrain` is built in Blender by
`scripts/make_outdoor_terrain.py` (seeded; the outputs are committed, so
Blender is only needed to change it), from CC0 Poly Haven assets
(`ATTRIBUTION.md`):

- undulation: band-limited noise, 1.5 - 10 m wavelengths, 3 cm std;
- surface: the scanned displacement of `dry_ground_rocks` (a 4 x 4 m patch
  of real ground) at the mesh's 4 cm spacing, plus fine noise;
- 197 scanned stones (`rock_07`, `rock_09`, `stone_01`, `moon_rock_*`),
  Poisson-disc scattered, randomly rotated, partly buried, 1.5 - 5 cm
  proud (half the wheel radius at most);
- a flat pad at the origin for repeatable resets, and edges that fade to
  the ground plane. Heights 0 - 0.20 m; slope over 0.5 m median 2.7 deg,
  99th percentile 11.6 deg.

One mesh (78k triangles) goes to gz as `terrain.glb` (visual and
collision) and to Isaac as `terrain.usdc` (triangle-mesh collision), both
at mu 1.5 like every other world, so the engines drive the same geometry.
`outdoor_terrain_room.sdf` / `--terrain --room` add the room's walls and
pillars for lidar odometry. gz still runs at 0.81x real time with it; the
robot rests on the pad at the pad's height.

On the scored drive a wheel is on a stone for 21 % of the distance (8
stones), and all four are on undulating, rough ground all the time: in
Isaac a 2.4 m straight rose 3 cm and pitched -6.4 to +1.3 deg, where the
lattice's first straight was flat. Scores are in the lidar table above;
wheel odometry alone is 3.7 - 5.9 % in gz and 1.1 - 3.9 % in Isaac.

## Watch: the non-finite guard in wheel_odometry.py is untested in anger

**Repo:** this one · **File:** `src/ranger_xarm_gazebo/scripts/wheel_odometry.py`

The first Isaac rough-ground run scored NaN on every trial. PhysX emitted
a non-finite joint value while the base settled onto the bumps at spawn,
and one sample was enough to poison the integrator for the whole
session: NaN compares false against every bound, so it passed the
angle-wrap loop untouched, went through the least squares, and left x, y
and yaw NaN with nothing logged.

The guard drops such a sample and warns, throttled. It did not fire on
the rerun, so the underlying event is intermittent and the guard has
never been observed catching a live one. If a run ever reports
`non-finite joint data from ...`, that is the guard doing its job and
the sample count is worth recording here.
