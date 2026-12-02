#!/usr/bin/env bash
# Flies the drone in Cosys-AirSim (Unreal) beside a pole carrying a UWB anchor
# and a pan-tilt camera, and runs pole_tracking_sim, which fuses UWB, camera
# detections, IMU and GPS, against it over ROS 2.
#
#   sim/run_pole.sh [--scenario field|antwerp] [--detector yolo|synthetic]
#                   [--free-roam [--speed M]] [--los-draw] [--uwb-rays]
#                   [--no-gui] [--rviz]
#                   [weather] [options]
#
#   field      (default) open ground
#   antwerp    the same pole and flight on Groenplaats, among Antwerp's buildings
#   yolo       (default) yolo_ros (external/yolo_ros) on the camera images,
#              with weights trained on AirSim images (sim/detector/train.sh)
#   synthetic  sim/detector/synthetic_detect.py: the true position projected
#              into the camera, with noise and misses (no YOLO needed)
#   --help     this text
#   --no-gui   neither the Unreal window nor the pole camera window
#   --rviz     rviz2 with sim/rviz/pole.rviz (the estimates, the true drone
#              frame, the camera image with the detector's boxes)
#   --free-roam  no autopilot: you fly the drone in the Unreal window (W A S D
#              move, Space / Shift up / down, Q / E turn; click into the
#              window first) while the pole camera follows it and
#              pole_tracking_sim estimates where it is. The view chases the
#              drone. Runs until Ctrl-C unless --duration is given.
#   --speed M  free roam's flying speed, m/s (3)
#   --uwb-rays Cosys-AirSim's UWB sensor on the drone: rays from the drone
#              bounce off the buildings, and the paths that reach the UWB
#              anchor on the pole are drawn in the Unreal window, green direct,
#              yellow after one reflection, red after more (sim/edit_settings.py)
#   --los-draw draw the UWB line of sight in the Unreal window
#              (sim/rf/uwb_los.py): the line pole -> drone, green when clear
#              and red when a building blocks it, and a trail of dots, coloured
#              the same, where the drone flew.
#              The drawings show in the pole camera's images as well, where
#              YOLO takes the dots for drones: use it with --detector synthetic.
#   weather    --rain I --snow I --fog I --dust I --leaves I (0..1), --wind SPEED[@FROM_DEG]
#   options    ROS parameters written --name value: pole_tracking_sim's
#              (--duration S, --no-gps, --no-imu, --uwb-noise M, ...; the
#              list: sim/src/pole_tracking_sim_parameters.yaml) and the
#              autopilot's (--radius M, --altitude M, --altitude-swing M)
#
# The simulator side is localization_core/airsim (run airsim/setup.sh once);
# ROS 2 and the detector run in the "ros2" distrobox, started by
# sim/launch/pole_tracking.launch.py. AirSim's ROS node publishes the pole
# camera (/airsim_node/drone/pole_Scene/image) and turns it. The Unreal
# window looks over the whole scene from a fixed point (the pole settings'
# CameraDirector; the arrow keys and W A S D move it), and the "pole camera"
# window (sim/detector/pole_view.py) shows what the pole camera sees, with
# the detector's boxes and confidences. sim/rf/uwb_los.py asks Unreal
# whether a building blocks the line pole -> drone; a blocked UWB range comes
# out longer (--uwb-nlos-bias, --uwb-nlos-noise).
# The drone is flown by localization_core's airsim/autopilot.py.
#
# Each run is recorded into build-ros/runs/pole-<scenario>-<time> (rosbag2:
# the truth as TF, the estimates, the detections) and scored at the end by
# localization_core airsim/evaluate.py (evo); evo's own tools plot it.
# LOCALIZATION_CORE_DIR=../localization_core uses a side by side checkout.
set -euo pipefail

root=$(cd "$(dirname "$0")/.." && pwd)
core=${LOCALIZATION_CORE_DIR:-$root/external/localization_core}
core=$(cd "$core" 2>/dev/null && pwd || true)
if [[ ! -x $core/airsim/run.sh ]]; then
  echo "localization_core with airsim/ not found at ${LOCALIZATION_CORE_DIR:-external/localization_core}," \
    "run: git submodule update --init (or set LOCALIZATION_CORE_DIR)" >&2
  exit 1
fi
box=${LOCSIM_ROS_BOX:-ros2}
# shellcheck source=/dev/null
. "$core/airsim/params.sh"

scenario=field
detector=yolo
free_roam=false
uwb_rays=false
mode=()
engine_args=()
launch_args=()
args=()
while [[ $# -gt 0 ]]; do
  case $1 in
    --scenario) scenario=$2; shift 2 ;;
    -h|--help) awk 'NR > 1 { if (!/^#/) exit; sub(/^# ?/, ""); print }' "$0"; exit 0 ;;
    --detector) detector=$2; shift 2 ;;
    --no-gui|--headless) engine_args+=(--offscreen); launch_args+=(view:=false); shift ;;
    --rviz) launch_args+=(rviz:=true); shift ;;
    --free-roam) free_roam=true; shift ;;
    --speed) engine_args+=(--speed "$2"); shift 2 ;;
    --los-draw) launch_args+=(los_draw:=true); shift ;;
    --uwb-rays) uwb_rays=true; shift ;;
    --rain|--snow|--fog|--dust|--leaves|--wind) engine_args+=("$1" "$2"); shift 2 ;;
    *) args+=("$1"); shift ;;
  esac
done
case $scenario in
  field) map=Field ;;
  antwerp) map=Antwerp ;;
  *) echo "unknown scenario $scenario (field, antwerp)" >&2; exit 2 ;;
esac
settings=$core/airsim/settings/pole_$scenario.json

if [[ ${launch_args[*]-} == *los_draw:=true* && $detector == yolo ]]; then
  echo "warning: --los-draw puts dots into the pole camera's images and YOLO may take them" \
    "for drones; --detector synthetic is not affected" >&2
fi

# Free roam and the UWB rays run on a copy of the settings with their changes.
edits=()
if $free_roam; then
  # Unreal's keyboard flying: run.sh's "drone" mode turns it on, and the
  # --map and --settings that come after it keep it on.
  mode=(drone)
  launch_args+=(autopilot:=false)
  # The pole settings' fixed view moves with W A S D too: chase the drone.
  edits+=(--chase-view)
fi
$uwb_rays && edits+=(--uwb-rays)
if [[ ${#edits[@]} -gt 0 ]]; then
  edited=$root/build-ros/settings/pole_${scenario}$(printf '_%s' "${edits[@]#--}").json
  mkdir -p "$(dirname "$edited")"
  python3 "$root/sim/edit_settings.py" "$settings" "$edited" "${edits[@]}"
  settings=$edited
fi

weights=$root/build-sim/drone-airsim.pt
if [[ $detector == yolo && ! -f $weights ]]; then
  echo "no YOLO weights for AirSim images ($weights): train them with" \
    "sim/detector/train.sh, or run with --detector synthetic" >&2
  exit 1
fi

# Build yolo_ros (its messages are pole_tracking_sim's input) and
# pole_tracking_sim where ROS 2 and AirSim's ROS messages are.
"$root/sim/build.sh"

to_ros_params ${args[@]+"${args[@]}"}
# ros2 launch rejects an empty NAME:= value, so params:= only with options.
if [[ ${#ros_params[@]} -gt 0 ]]; then
  launch_args+=("params:=${ros_params[*]}")
fi
bag=$root/build-ros/runs/pole-$scenario-$detector$($free_roam && echo -free-roam)-$(date +%Y%m%d-%H%M%S)
mkdir -p "$(dirname "$bag")"

# Unreal, then sim/launch/pole_tracking.launch.py (AirSim's ROS node, the
# detector, pole_tracking_sim, the recorder); the run ends when
# pole_tracking_sim does.
status=0
LOCSIM_ROS_SETUP=$root/build-ros/colcon/install/setup.bash \
  "$core/airsim/run.sh" ${mode[@]+"${mode[@]}"} --map "$map" --settings "$settings" ${engine_args[@]+"${engine_args[@]}"} \
  --launch "$root/sim/launch/pole_tracking.launch.py" "settings:=$settings" "detector:=$detector" \
  "weights:=$weights" "imgsz:=${DETECTOR_IMGSZ:-1280}" "record:=$bag" \
  ${launch_args[@]+"${launch_args[@]}"} || status=$?

if [[ -d $bag ]]; then
  # evo reads the TF from the recording with ROS's tf2_py.
  distrobox enter "$box" -- bash -c ". /opt/ros/jazzy/setup.bash && exec '$core/airsim/.venv/bin/python' \
    '$core/airsim/evaluate.py' '$bag' 'fused estimate=/pole/fused' \
    'camera ray + UWB only=/pole/ray_uwb' 'raw GPS=/pole/gps'" || true
fi
exit "$status"
