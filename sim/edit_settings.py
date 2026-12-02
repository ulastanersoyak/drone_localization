#!/usr/bin/env python3
"""Writes a copy of an AirSim settings.json with changes for one run
(sim/run_pole.sh keeps the copies in build-ros/settings/).

    edit_settings.py IN OUT [--chase-view] [--uwb-rays]

    --chase-view  the Unreal window follows the drone (free roam: the pole
                  settings' fixed view would move with W A S D too)
    --uwb-rays    Cosys-AirSim's UWB sensor on the drone (the tag): it casts
                  rays all around, bounces them off the buildings and draws
                  the paths that reach the UWB beacon on the pole (the
                  anchor; localization_core airsim/patches/0006): green
                  direct, yellow after one reflection, red after more
"""
import argparse
import json

UWB_SENSOR = {
    "SensorType": 10,              # Cosys-AirSim's MarlocUwb
    "Enabled": True,
    "NumberOfTraces": 5000,        # rays per measurement, spread over the whole sphere
    "SensorOpeningAngle": 360,
    "MeasurementFrequency": 2,     # measurements per second
    "UpdateFrequency": 2,
    "PauseAfterMeasurement": False,
    "DrawSensor": True,            # draw the paths that reach the anchor
    "X": 0, "Y": 0, "Z": 0,
}

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("settings_in")
ap.add_argument("settings_out")
ap.add_argument("--chase-view", action="store_true")
ap.add_argument("--uwb-rays", action="store_true")
args = ap.parse_args()

settings = json.load(open(args.settings_in))
if args.chase_view:
    settings["ViewMode"] = "SpringArmChase"
if args.uwb_rays:
    settings["Vehicles"]["drone"]["Sensors"]["uwb"] = UWB_SENSOR
json.dump(settings, open(args.settings_out, "w"), indent=2)
