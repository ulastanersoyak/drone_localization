#!/usr/bin/env python3
"""Is there a building between the pole's UWB anchor and the drone?

Stage 1 of the RF simulation. Unreal answers the question: Cosys-AirSim's
simTestLineOfSightBetweenPoints traces a straight line through the scene's
collision geometry, the same buildings the camera sees. There is no radio
physics here (no reflections, no materials): only "clear" or "blocked".

What it does:
  - publishes /pole/uwb_los (std_msgs/Bool, 20 Hz): true when the line from
    the anchor to the drone is clear. pole_tracking_sim makes a blocked UWB
    range longer (its uwb_nlos_bias and uwb_nlos_noise), as a real one is
    when the signal had to go around the building.
  - draws in the Unreal window: the line anchor -> drone, green when clear
    and red when blocked, and a trail of dots, coloured the same, where the
    drone has been.

Where things are: the drone is asked of AirSim (simGetVehiclePose) right
before each check, not taken from ROS's TF, which lags Unreal a little: a
drone flying towards the pole would be checked a little behind itself, and
its own body would block the line. The anchor is the pole camera (AirSim
publishes its pose with each image; the anchor sits at the camera). Both
are used in ROS's "world" frame, the PlayerStart: x north, y west, z up.

AirSim's line of sight takes latitude, longitude and altitude, so points
are converted with pyproj (enu around the settings' OriginGeopoint ->
geodetic). Its drawing takes AirSim's NED (x north, y east, z down, from
the PlayerStart), which is world with y and z flipped.

    uwb_los.py --settings pole_antwerp.json [--no-draw]

Runs with localization_core's airsim/.venv Python (cosysairsim, pyproj, and
ROS from the system), started by sim/launch/pole_tracking.launch.py.
"""
import argparse
import json

import cosysairsim as airsim
import numpy as np
import pyproj
import rclpy
import rclpy.executors
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener

CAMERA_POSE = "/airsim_node/drone/pole_Scene/pose"
RATE_HZ = 20.0
TRAIL_EVERY = 5         # a trail dot every 5th check (4 per second)
DRONE_RADIUS_M = 1.0    # stop the line short of the drone: its own body (propellers too) would block it
GREEN = [0.0, 1.0, 0.0, 1.0]
RED = [1.0, 0.0, 0.0, 1.0]


def ned(p):
    """A point in ROS's world frame (x north, y west, z up) as AirSim's NED."""
    return airsim.Vector3r(p[0], -p[1], -p[2])


def world(v):
    """An AirSim NED Vector3r as a point in ROS's world frame."""
    return np.array([v.x_val, -v.y_val, -v.z_val])


class UwbLineOfSight(Node):
    def __init__(self, args):
        super().__init__("uwb_los")
        self.args = args

        # enu (around OriginGeopoint) -> latitude, longitude, altitude.
        origin = json.load(open(args.settings))["OriginGeopoint"]
        self.to_enu = pyproj.Transformer.from_pipeline(
            "+proj=pipeline"
            " +step +proj=unitconvert +xy_in=deg +xy_out=rad"
            " +step +proj=cart +ellps=WGS84"
            f" +step +proj=topocentric +ellps=WGS84 +lat_0={origin['Latitude']}"
            f" +lon_0={origin['Longitude']} +h_0={origin['Altitude']}")

        self.airsim = airsim.MultirotorClient()
        self.airsim.confirmConnection()

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.anchor = None  # world frame, metres
        self.checks = 0
        self.blocked = 0
        self.pub = self.create_publisher(Bool, "/pole/uwb_los", 10)
        self.create_subscription(PoseStamped, CAMERA_POSE, self.on_camera_pose, 10)
        self.create_timer(1.0 / RATE_HZ, self.tick)

    def on_camera_pose(self, msg):
        # The camera turns but does not move: its first pose is the anchor.
        if self.anchor is not None:
            return
        try:
            to_world = self.tf.lookup_transform("world", msg.header.frame_id, Time())
        except TransformException:
            return
        point = PointStamped(header=msg.header)
        point.point.x, point.point.y, point.point.z = msg.pose.position.x, msg.pose.position.y, msg.pose.position.z
        p = do_transform_point(point, to_world).point
        self.anchor = np.array([p.x, p.y, p.z])
        self.get_logger().info(f"UWB anchor at {self.anchor.round(2)} m (world)")

    def clear(self, a, b):
        """Whether the straight line between world points a and b is clear."""
        geo = []
        for p in (a, b):
            e, n, u = self.world_to_enu(p)
            lon, lat, alt = self.to_enu.transform(e, n, u, direction="INVERSE")
            point = airsim.GeoPoint()  # it takes no constructor arguments
            point.latitude, point.longitude, point.altitude = float(lat), float(lon), float(alt)
            geo.append(point)
        return self.airsim.simTestLineOfSightBetweenPoints(geo[0], geo[1])

    def world_to_enu(self, p):
        point = PointStamped()
        point.header.frame_id = "world"
        point.point.x, point.point.y, point.point.z = (float(v) for v in p)
        q = do_transform_point(point, self.tf.lookup_transform("enu", "world", Time())).point
        return q.x, q.y, q.z

    def tick(self):
        if self.anchor is None:
            return
        drone = world(self.airsim.simGetVehiclePose("drone").position)
        towards_anchor = (self.anchor - drone) / max(np.linalg.norm(self.anchor - drone), 1e-6)
        is_clear = self.clear(self.anchor, drone + DRONE_RADIUS_M * towards_anchor)
        self.pub.publish(Bool(data=bool(is_clear)))

        self.checks += 1
        self.blocked += not is_clear
        if self.checks % (5 * int(RATE_HZ)) == 0:
            self.get_logger().info(f"line of sight blocked {100 * self.blocked / self.checks:.0f}% of the time")

        if not self.args.no_draw:
            color = GREEN if is_clear else RED
            self.airsim.simPlotLineList([ned(self.anchor), ned(drone)], color, thickness=3.0,
                                        duration=1.5 / RATE_HZ)
            if self.checks % TRAIL_EVERY == 0:
                self.airsim.simPlotPoints([ned(drone)], color, size=8.0, is_persistent=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--settings", required=True, help="the AirSim settings.json Unreal runs with")
    ap.add_argument("--no-draw", action="store_true", help="publish only, draw nothing in Unreal")
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = UwbLineOfSight(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
