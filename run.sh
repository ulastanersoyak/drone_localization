#!/usr/bin/env bash
# drone_localization: one entry point for the simulation, the detector and
# the tests.
#
#   ./run.sh COMMAND [options]
#   ./run.sh COMMAND --help          that command's options
#
# Commands:
#   setup           one time setup of the simulator (localization_core's
#                   airsim/setup.sh: Cosys-AirSim, its ROS 2 node, the maps)
#   detector-setup  one time: YOLO into build-sim/yolo-venv
#                                                     (sim/detector/setup.sh)
#   train           record a labelled image set in AirSim and train the drone
#                   detector -> build-sim/drone-airsim.pt
#                                                     (sim/detector/train.sh)
#   build           build yolo_ros and pole_tracking_sim  (sim/build.sh;
#                   `sim` does it too)
#   sim             fly the drone beside the pole (UWB anchor + pan-tilt
#                   camera) and run pole_tracking_sim; recorded and scored
#                                                     (sim/run_pole.sh)
#   weather         change the weather of a running simulation
#   evaluate        score a recorded run again (default: the latest)
#   runs            list the recorded runs (build-ros/runs)
#   test            build and run the unit tests (ctest), in the ros2 distrobox
#
# First time: setup, detector-setup, train (or use `sim --detector synthetic`,
# which needs no YOLO).
#
# Examples:
#   ./run.sh sim                             the open field, YOLO detector
#   ./run.sh sim --scenario antwerp --rviz   the pole on Groenplaats, with rviz2
#   ./run.sh sim --scenario antwerp --free-roam   you fly (W A S D in Unreal),
#                                            the pole tracks you
#   ./run.sh sim --detector synthetic        no YOLO: the true position, noisy
#   ./run.sh sim --no-gui --duration 120     no windows, 120 simulated seconds
#   ./run.sh sim --rain 0.6 --wind 8@270     rain, wind 8 m/s from the west
#   ./run.sh sim --no-gps --no-imu           camera and UWB only
#                                            (sim/src/pole_tracking_sim_parameters.yaml)
#   ./run.sh train 80                        80 epochs
#   ./run.sh evaluate --skip 10              the latest run, without take-off
#
# Weather (sim and weather): --rain --snow --fog --dust --leaves 0..1, and
# --wind SPEED[@FROM_DEG]: m/s, blowing from that compass direction
# (clockwise from north: 270 = from the west), e.g. --wind 8@270.
#
# Environment: LOCALIZATION_CORE_DIR (default: the submodule
# external/localization_core, or ../localization_core when only that one has
# the simulator set up), LOCSIM_ROS_BOX (default ros2),
# DETECTOR_IMGSZ (YOLO image size, 1280), YOLO_WORKERS, LOCSIM_REUSE_DATA
# (train, see its --help).
#
# Adding a command: a line in the case below and one in this list.
set -euo pipefail

root=$(cd "$(dirname "$0")" && pwd)
# localization_core: $LOCALIZATION_CORE_DIR if set, else the submodule if its
# simulator is set up (airsim/setup.sh made airsim/.venv), else the side by
# side checkout ../localization_core if that one is. Exported, so the scripts
# this runs (sim/*.sh) use the same one.
core=${LOCALIZATION_CORE_DIR:-}
if [[ -z $core ]]; then
  core=$root/external/localization_core
  if [[ ! -d $core/airsim/.venv && -d $root/../localization_core/airsim/.venv ]]; then
    core=$root/../localization_core
  fi
fi
core=$(cd "$core" 2>/dev/null && pwd || true)
export LOCALIZATION_CORE_DIR=$core
box=${LOCSIM_ROS_BOX:-ros2}
runs=$root/build-ros/runs
# What evaluate scores: NAME=TOPIC, as sim/run_pole.sh does after each run.
estimates=('fused estimate=/pole/fused'
           'camera ray + UWB only=/pole/ray_uwb'
           'raw GPS=/pole/gps')

usage () { awk 'NR > 1 { if (!/^#/) exit; sub(/^# ?/, ""); print }' "${1:-$0}"; }
wants_help () { local a; for a; do [[ $a == -h || $a == --help ]] && return 0; done; return 1; }
need_core () {
  if [[ ! -x $core/airsim/run.sh ]]; then
    echo "localization_core not found at ${LOCALIZATION_CORE_DIR:-external/localization_core}," \
      "run: git submodule update --init (or set LOCALIZATION_CORE_DIR)" >&2
    exit 1
  fi
}
# Runs a command (its arguments kept as they are) in the ros2 box, ROS sourced.
in_box () { distrobox enter "$box" -- bash -c '. /opt/ros/jazzy/setup.bash && exec "$@"' _ "$@"; }
# A shell script's --help is its header comment, printed here so that asking
# never starts it.
script () {
  local file=$1; shift
  if wants_help "$@"; then usage "$file"; exit 0; fi
  exec "$file" "$@"
}

command=${1:-}
[[ $# -gt 0 ]] && shift
case $command in
  setup) need_core; script "$core/airsim/setup.sh" "$@" ;;
  detector-setup)
    if wants_help "$@"; then usage "$root/sim/detector/setup.sh"; exit 0; fi
    exec distrobox enter "$box" -- "$root/sim/detector/setup.sh" "$@" ;;
  train) script "$root/sim/detector/train.sh" "$@" ;;
  build) script "$root/sim/build.sh" "$@" ;;
  sim) script "$root/sim/run_pole.sh" "$@" ;;
  weather) need_core; in_box "$core/airsim/.venv/bin/python" "$core/airsim/weather.py" "$@" ;;
  evaluate)
    need_core
    if wants_help "$@"; then
      echo "./run.sh evaluate [RUN] [--skip S] [--truth TOPIC] [NAME=TOPIC ...]"
      echo "scores RUN (default: the latest in build-ros/runs) with localization_core's"
      echo "airsim/evaluate.py; without NAME=TOPIC it scores this project's estimates:"
      printf '  %s\n' "${estimates[@]}"
      exit 0
    fi
    bag=
    if [[ $# -gt 0 && $1 != -* && $1 != *=* ]]; then bag=$1; shift; fi
    if [[ -z $bag ]]; then
      bag=$(ls -d "$runs"/*/ 2>/dev/null | sort | tail -n 1)
      [[ -n $bag ]] || { echo "no runs in $runs yet" >&2; exit 1; }
      echo "run: $bag"
    fi
    has_topics=false
    for a; do [[ $a == *=* ]] && has_topics=true; done
    $has_topics || set -- "$@" "${estimates[@]}"
    in_box "$core/airsim/.venv/bin/python" "$core/airsim/evaluate.py" "$bag" "$@" ;;
  runs) ls -1 "$runs" 2>/dev/null || echo "no runs yet" ;;
  test)
    need_core
    if wants_help "$@"; then
      echo "./run.sh test [ctest options]: builds the tests into build-test/ and runs them"
      echo "with ctest (e.g. -R pole; --output-on-failure is on), in the $box distrobox."
      exit 0
    fi
    # Without ROS sourced: only the plain CMake projects, not the ROS programs.
    distrobox enter "$box" -- bash -c 'set -e
      cmake -S "$1" -B "$1/build-test" -DLOCALIZATION_CORE_DIR="$2" >/dev/null
      cmake --build "$1/build-test" -j --target tests
      ctest --test-dir "$1/build-test" --output-on-failure "${@:3}"' _ "$root" "$core" "$@" ;;
  ""|-h|--help|help) usage ;;
  *) echo "unknown command $command" >&2; echo >&2; usage >&2; exit 2 ;;
esac
