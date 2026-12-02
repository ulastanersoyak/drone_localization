# drone_localization

locates a quadrotor in 3d. the current setup is a pole beside its flight
path carrying a uwb anchor (range to a tag on the drone) and a camera on a
pan-tilt mount whose images go through a yolo detector (bearing to the
drone). a kalman filter fuses range and bearing, optionally with the drone's
own imu and gps, into a 3d position. everything runs in cosys-airsim (unreal
engine) over ros 2 and is scored against the true pose.

the kalman core, the imu sample type and the simulator side come from
[localization_core](external/localization_core), included as a git submodule. its sibling project, `gnss_imu_prediction`, estimates and
predicts the drone's position from its own gps and imu.

guides: [getting started](https://ulastanersoyak.github.io/drone_localization/getting-started.html) ·
[how it works](https://ulastanersoyak.github.io/drone_localization/how-it-works.html)

## layout

| path | what |
|---|---|
| `sim/src/pole_estimator.hpp` | the filter (header only, target `pole_estimator`) and the pole camera model |
| `sim/src/pole_tracking_sim.cpp` | the ros 2 node: simulated uwb, detections → rays, pan-tilt steering; its parameters in `pole_tracking_sim_parameters.yaml` |
| `sim/rf/uwb_los.py` | whether a building blocks the uwb anchor's line of sight to the drone, from unreal |
| `sim/launch/pole_tracking.launch.py` | starts airsim's ros side, the autopilot, the detector, the program and the recorder |
| `sim/rviz/pole.rviz` | the rviz2 view (`--rviz`) |
| `sim/detector/` | yolo setup, dataset generation and training, the synthetic detector |
| `sim/run_pole.sh`, `sim/build.sh` | build and run a simulation |
| `test/cpp/` | unit tests of the estimator (googletest) |
| `external/localization_core/` | submodule: shared libraries, the simulator side (`airsim/`) |
| `external/yolo_ros/` | submodule: [yolo_ros](https://github.com/mgonzs13/yolo_ros), the live detector |

## building

needs cmake ≥ 3.22, a c++20 compiler, eigen, geographiclib and googletest
(fedora: `eigen3-devel GeographicLib-devel gtest-devel`, ubuntu:
`libeigen3-dev libgeographiclib-dev libgtest-dev`); the simulation needs the `ros2` distrobox set up by
localization_core's `airsim/setup.sh` (see below).

```
git clone --recurse-submodules <url>/drone_localization
cd drone_localization        # or, in an existing clone: git submodule update --init
cmake -S . -B build
cmake --build build
ctest --test-dir build
```

for local clones side by side, git refuses `file://` submodules by default:
`git -c protocol.file.allow=always submodule update --init`.

## simulation

the same quadrotor is tracked from a pole beside its flight path. the pole
carries a uwb anchor (range, 20 hz) and a camera on a pan-tilt mount. a yolo
detector finds the drone in the camera image and each detection becomes a
bearing ray. `pole_tracking_sim` fuses the ranges and rays, optionally with
the drone's own imu and gps; the run is recorded and the estimate scored
against the true pose. the drone is flown by localization_core's
`airsim/autopilot.py`, which waits for the first detection like the program.
the camera is turned towards the estimate (never the ground truth), slew
rate limited, so it keeps the drone in view. detections arrive late because
yolo takes time, so all measurements are buffered and fused in timestamp
order a fixed time behind the simulation.

the simulation runs in [Cosys-AirSim](https://github.com/Cosys-Lab/Cosys-AirSim)
(Unreal Engine) over ROS 2: airsim flies the drone and simulates its imu and
gps, renders the pole camera (an airsim "external" camera, published and
turned by airsim's own ros 2 node), and `pole_tracking_sim` and the detector
([yolo_ros](https://github.com/mgonzs13/yolo_ros) with our weights) are ros 2
nodes, started by `sim/launch/pole_tracking.launch.py`. where the pole stands
and how its camera sees come from airsim's settings
(`localization_core/airsim/settings/pole_*.json`). the simulator side lives in
localization_core: run `external/localization_core/airsim/setup.sh` once (see
[localization_core/airsim](external/localization_core/airsim/README.md)).

the detector is trained once on airsim images from simulated flights in the
open field and in antwerp, in airsim's weather, labelled with airsim's own
object detection (the drone's box as unreal sees it):

```
distrobox enter ros2 -- sim/detector/setup.sh     # yolo into build-sim/yolo-venv (once)
sim/detector/train.sh                             # dataset + training, writes build-sim/drone-airsim.pt
```

then:

```
sim/run_pole.sh                                   # the open field, unreal window
sim/run_pole.sh --scenario antwerp                # the same pole on groenplaats, antwerp
sim/run_pole.sh --no-gui --duration 120           # no window
sim/run_pole.sh --detector synthetic              # no yolo: the true position projected, with noise
sim/run_pole.sh --rain 0.6 --fog 0.2              # airsim's weather
sim/run_pole.sh --no-gps --no-imu                 # camera and uwb only
sim/run_pole.sh --rviz                            # watch it in rviz2 (sim/rviz/pole.rviz)
sim/run_pole.sh --scenario antwerp --free-roam    # you fly (w a s d in unreal), the pole tracks you
sim/run_pole.sh --scenario antwerp --los-draw --detector synthetic   # draw the uwb line of sight in unreal
sim/run_pole.sh --scenario antwerp --uwb-rays     # draw the uwb signal paths (reflections) in unreal
```

`run_pole.sh` builds yolo_ros into `build-ros/colcon` and `pole_tracking_sim`
into `build-ros/` in the `ros2` distrobox (ros 2 jazzy; the yolo environment
is shared with it; `sim/build.sh`), starts unreal and then the launch file:
airsim's ros 2 node, the autopilot, the detector, the program, which prints the fused error
every second, and a recorder. the run is recorded into
`build-ros/runs/pole-<scenario>-<detector>-<time>` and scored at the end by
localization_core's `airsim/evaluate.py` (evo): the fused estimate
(`/pole/fused`), the camera ray at the uwb distance (`/pole/ray_uwb`) and
the raw gps (`/pole/gps`) against the true pose. the detector logs to the
ros log (`~/.ros/log/latest/`). the unreal window looks over the whole
scene (the pole, the flight) from a fixed point; the arrow keys and w a s d
move it. a second window, "pole camera" (`sim/detector/pole_view.py`), shows
what the pole camera sees, with the detector's box and confidence around the
drone, a magnified view of it and the fused error; `--no-gui` turns both
off. `--rviz` shows the estimates (arrows along the estimated velocity), the
true `drone` frame and the same camera image (`/pole/camera/annotated`). `DETECTOR_IMGSZ` sets the yolo input width
(default 1280). the options are ros 2 parameters (`--uwb-noise 0.2` becomes
`uwb_noise:=0.2`): `pole_tracking_sim`'s, defined in
`sim/src/pole_tracking_sim_parameters.yaml` with
[generate_parameter_library](https://github.com/PickNikRobotics/generate_parameter_library),
and the autopilot's (`--radius`, `--altitude`, `--altitude-swing`):

| option | default | |
|---|---|---|
| `--no-gps` | | don't use the gps |
| `--no-imu` | | don't use the imu |
| `--uwb-noise m` | 0.1 | uwb range noise |
| `--uwb-nlos-bias m` | 0.5 | added to a uwb range when a building blocks the line of sight |
| `--uwb-nlos-noise m` | 0.3 | random extra on a blocked range, never negative |
| `--gps-noise m` | 1.5 | white gps position noise |
| `--latency s` | 0.4 | fuse measurements this far behind the simulation |
| `--duration s` | forever | stop after this much simulated flight time |
| `--rviz` | | rviz2 with `sim/rviz/pole.rviz` |
| `--radius m` | 8 | figure-eight loop radius |
| `--altitude m` | 8 | cruise height above the ground |
| `--altitude-swing m` | 3 | how far it climbs and descends around the cruise height |
| `--seed n` | 1 | noise seed |
| `--fixed-camera` | | keep the pole camera in its rest pose instead of turning it towards the drone |
| `--slew-rate deg` | 120 | pan-tilt speed limit, degrees per second |

### free roam

`--free-roam` switches the autopilot off and lets you fly the drone in the
unreal window (click into it first): w a s d move, space / shift climb and
descend, q / e turn, `--speed m` sets the speed (3 m/s). the view chases the
drone (a copy of the pole settings with airsim's `SpringArmChase` view, in
`build-ros/settings/`). the pole camera follows you and `pole_tracking_sim`
estimates where you are, as in a normal run. it runs until ctrl-c.

### uwb signal paths

`--uwb-rays` puts cosys-airsim's uwb sensor on the drone (the tag; a copy
of the settings from `sim/edit_settings.py`) and a uwb beacon is on the
pole (the anchor; localization_core's `airsim/maps/build_maps.py`). twice a
second the sensor casts 5000 rays all around, bounces them off the
buildings and the ground (up to 5 times, 200 m), and the paths that reach
the anchor are drawn in the unreal window: green direct, yellow after one
reflection, red after more. cosys's sensor is simple: every surface
reflects alike, nothing passes through or bends around corners, and the
signal strength it reports means nothing; the paths show where the signal
can bounce. localization_core's `airsim/patches/0006` and `0007` make it
work (finding the beacon, drawing, the ros node). the rays slow the
simulation a little (about half the usual truth rate), the tracking keeps
up.

### uwb line of sight

`sim/rf/uwb_los.py`, started by the launch file, asks unreal whether a
building stands between the uwb anchor and the drone, 20 times a second:
cosys-airsim's `simTestLineOfSightBetweenPoints` traces a straight line
through the scene's collision geometry. it publishes the answer on
`/pole/uwb_los` (recorded), and `pole_tracking_sim` makes a blocked range
longer (`--uwb-nlos-bias`, `--uwb-nlos-noise`), as a real uwb range is when
the signal had to go around the building. no radio physics yet: no
reflections, no materials. `--los-draw` draws it in the unreal window: the
line pole -> drone (green clear, red blocked) and a trail of dots,
coloured the same, where the drone flew. the drawings show
in the pole camera's images too, where yolo takes the dots for drones, so
they are off by default; use `--los-draw` with `--detector synthetic`.
