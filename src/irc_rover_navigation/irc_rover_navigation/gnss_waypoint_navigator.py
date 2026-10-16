#!/usr/bin/env python3
"""
GNSS Waypoint Navigator
========================
Accepts a WGS84 latitude/longitude target from the terminal and sends it
to Nav2 as a NavigateToPose goal in the rover's navigation map frame.

Coordinate conversion:
  WGS84 (lat, lon) → UTM (easting, northing) → Nav2 map frame
  The map frame origin is set at the first valid GNSS fix received.
  All subsequent waypoints are expressed relative to that origin.

Usage:
  # In a sourced terminal, while navigation stack is running:
  ros2 run irc_rover_navigation gnss_waypoint_navigator

  # Then in another terminal:
  ros2 topic pub /gnss_waypoint_goal std_msgs/msg/String \
    'data: "12.345678,77.901234"' --once

  # Or pass as command line argument:
  ros2 run irc_rover_navigation gnss_waypoint_navigator \
    --ros-args -p target_lat:=12.345678 -p target_lon:=77.901234

Safety:
  - Does NOT command physical movement (that requires motor interface connected)
  - Validates GNSS quality before accepting a goal
  - Cancels active goal if a new one is received
  - Reports failure if Nav2 is not available

Requirements:
  pip3 install pyproj  (or: sudo apt install python3-pyproj)
"""

import math
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

try:
    from pyproj import Proj, Transformer
    _PYPROJ_AVAILABLE = True
except ImportError:
    _PYPROJ_AVAILABLE = False


class GnssWaypointNavigator(Node):
    """
    Converts WGS84 GNSS targets to Nav2 goals.

    Map frame convention:
      Origin = position of rover at node startup (first good GNSS fix).
      X = East, Y = North, Z = Up.
      The Nav2 map frame must be oriented the same way (standard REP-103).
    """

    def __init__(self):
        super().__init__('gnss_waypoint_navigator')

        if not _PYPROJ_AVAILABLE:
            self.get_logger().fatal(
                'pyproj is not installed. Install with: pip3 install pyproj'
            )
            raise RuntimeError('pyproj not available')

        # ---------- parameters ----------
        self.declare_parameter('target_lat', 0.0)
        self.declare_parameter('target_lon', 0.0)
        self.declare_parameter('min_gnss_sats', 5)          # Min satellites for valid fix
        self.declare_parameter('waypoint_tolerance', 0.5)    # metres
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('gnss_topic', '/fix')

        self._map_frame = self.get_parameter('map_frame').value
        self._gnss_topic = self.get_parameter('gnss_topic').value

        # ---------- state ----------
        self._map_origin_lat = None      # WGS84 lat of map frame origin
        self._map_origin_lon = None      # WGS84 lon of map frame origin
        self._map_origin_utm_e = None    # UTM easting of origin
        self._map_origin_utm_n = None    # UTM northing of origin
        self._utm_proj = None            # pyproj UTM projection
        self._last_fix: NavSatFix = None
        self._active_goal_handle = None

        # ---------- GNSS subscriber ----------
        gnss_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._gnss_sub = self.create_subscription(
            NavSatFix,
            self._gnss_topic,
            self._gnss_callback,
            gnss_qos,
        )

        # ---------- goal string subscriber ----------
        # Accept "lat,lon" strings from /gnss_waypoint_goal topic
        self._goal_sub = self.create_subscription(
            String,
            '/gnss_waypoint_goal',
            self._goal_string_callback,
            10,
        )

        # ---------- Nav2 action client ----------
        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.get_logger().info('GNSS Waypoint Navigator started')
        self.get_logger().info(f'Waiting for GNSS fix on {self._gnss_topic} ...')

        # Check if a one-shot target was given as parameters
        self._check_parameter_goal()

    def _check_parameter_goal(self):
        """If target_lat/lon were given as non-zero params, queue them after first fix."""
        lat = self.get_parameter('target_lat').value
        lon = self.get_parameter('target_lon').value
        if lat != 0.0 or lon != 0.0:
            self.get_logger().info(
                f'Parameter goal received: lat={lat:.7f}, lon={lon:.7f}'
            )
            # Use a timer to wait for first GNSS fix and map origin
            self._param_goal = (lat, lon)
            self._param_timer = self.create_timer(1.0, self._try_param_goal)
        else:
            self._param_goal = None
            self._param_timer = None

    def _try_param_goal(self):
        """Attempt to send the parameter-based goal once map origin is set."""
        if self._map_origin_lat is not None and self._param_goal is not None:
            lat, lon = self._param_goal
            self._param_goal = None
            if self._param_timer is not None:
                self._param_timer.cancel()
            self._send_gnss_goal(lat, lon)

    def _gnss_callback(self, msg: NavSatFix):
        """Process incoming GNSS fix. Set map origin on first valid fix."""
        self._last_fix = msg

        # Check fix quality
        if msg.status.status < 0:  # STATUS_NO_FIX = -1
            return

        if not math.isfinite(msg.latitude) or not math.isfinite(msg.longitude):
            return

        # Set map frame origin on first valid fix
        if self._map_origin_lat is None:
            self._set_map_origin(msg.latitude, msg.longitude)

    def _set_map_origin(self, lat: float, lon: float):
        """Establish the map frame origin at the given WGS84 position."""
        # Determine UTM zone from longitude
        zone_number = int((lon + 180) / 6) + 1
        hemisphere = 'north' if lat >= 0 else 'south'

        self._utm_proj = Transformer.from_crs(
            'EPSG:4326',  # WGS84
            f'+proj=utm +zone={zone_number} +{hemisphere} +ellps=WGS84',
            always_xy=True,
        )

        e, n = self._utm_proj.transform(lon, lat)
        self._map_origin_utm_e = e
        self._map_origin_utm_n = n
        self._map_origin_lat = lat
        self._map_origin_lon = lon

        self.get_logger().info(
            f'Map origin set: lat={lat:.7f}, lon={lon:.7f} '
            f'(UTM zone {zone_number}{hemisphere[0].upper()}: '
            f'E={e:.2f}, N={n:.2f})'
        )
        self.get_logger().info('GNSS waypoint navigator is ready to accept goals.')

    def _latlon_to_map_xy(self, lat: float, lon: float):
        """Convert WGS84 lat/lon to map frame X, Y (East, North) in metres."""
        if self._map_origin_utm_e is None:
            raise RuntimeError('Map origin not yet established — no GNSS fix received')

        e, n = self._utm_proj.transform(lon, lat)
        x = e - self._map_origin_utm_e
        y = n - self._map_origin_utm_n
        return x, y

    def _validate_latlon(self, lat: float, lon: float) -> bool:
        """Basic sanity checks on coordinate values."""
        if not (-90.0 <= lat <= 90.0):
            self.get_logger().error(f'Invalid latitude: {lat} (must be -90..90)')
            return False
        if not (-180.0 <= lon <= 180.0):
            self.get_logger().error(f'Invalid longitude: {lon} (must be -180..180)')
            return False
        if lat == 0.0 and lon == 0.0:
            self.get_logger().error('Null Island (0, 0) rejected — likely uninitialized coordinates')
            return False
        return True

    def _goal_string_callback(self, msg: String):
        """Accept 'lat,lon' string from /gnss_waypoint_goal topic."""
        try:
            parts = msg.data.strip().split(',')
            if len(parts) != 2:
                raise ValueError('Expected format: "lat,lon"')
            lat = float(parts[0].strip())
            lon = float(parts[1].strip())
        except (ValueError, IndexError) as e:
            self.get_logger().error(f'Invalid goal string "{msg.data}": {e}')
            return

        self._send_gnss_goal(lat, lon)

    def _send_gnss_goal(self, lat: float, lon: float):
        """Convert GNSS coordinates and send NavigateToPose goal to Nav2."""
        # Validate input
        if not self._validate_latlon(lat, lon):
            return

        # Check GNSS quality
        if self._last_fix is None:
            self.get_logger().error('No GNSS fix received yet — cannot navigate')
            return
        if self._last_fix.status.status < 0:
            self.get_logger().error(f'Poor GNSS quality (status={self._last_fix.status.status}) — goal rejected')
            return

        # Check map origin established
        if self._map_origin_lat is None:
            self.get_logger().error('Map origin not established — wait for first GNSS fix')
            return

        # Convert to map frame
        try:
            x, y = self._latlon_to_map_xy(lat, lon)
        except Exception as e:
            self.get_logger().error(f'Coordinate conversion failed: {e}')
            return

        dist = math.sqrt(x ** 2 + y ** 2)
        self.get_logger().info(
            f'GNSS goal: lat={lat:.7f}, lon={lon:.7f} → '
            f'map frame: x={x:.2f} m, y={y:.2f} m  (dist={dist:.1f} m from origin)'
        )

        # Check Nav2 action server is available
        if not self._nav_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('NavigateToPose action server not available')
            return

        # Cancel any active goal
        if self._active_goal_handle is not None:
            self.get_logger().info('Cancelling previous navigation goal')
            self._active_goal_handle.cancel_goal()
            self._active_goal_handle = None

        # Build goal
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self._map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.position.z = 0.0
        # No heading constraint — rover will approach from any angle
        goal.pose.pose.orientation.w = 1.0

        self.get_logger().info(
            f'Sending NavigateToPose goal: ({x:.2f}, {y:.2f}) in frame "{self._map_frame}"'
        )
        self.get_logger().warn('SAFETY: Ensure motor interface is disconnected before enabling physical movement!')

        send_future = self._nav_client.send_goal_async(
            goal,
            feedback_callback=self._feedback_callback,
        )
        send_future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        """Handle Nav2 goal acceptance/rejection."""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Navigation goal REJECTED by Nav2')
            return

        self.get_logger().info('Navigation goal ACCEPTED')
        self._active_goal_handle = goal_handle

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_callback)

    def _feedback_callback(self, feedback_msg):
        """Log navigation progress feedback."""
        fb = feedback_msg.feedback
        dist = fb.distance_remaining
        self.get_logger().info(f'Navigating... distance remaining: {dist:.2f} m', throttle_duration_sec=5.0)

    def _result_callback(self, future):
        """Handle navigation completion."""
        result = future.result()
        status = result.status

        from action_msgs.msg import GoalStatus
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Navigation goal REACHED successfully')
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn('Navigation goal was CANCELLED')
        elif status == GoalStatus.STATUS_ABORTED:
            self.get_logger().error('Navigation goal ABORTED (Nav2 failure)')
        else:
            self.get_logger().warn(f'Navigation ended with status: {status}')

        self._active_goal_handle = None


def main(args=None):
    rclpy.init(args=args)
    try:
        node = GnssWaypointNavigator()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        print(f'[FATAL] {e}', file=sys.stderr)
        sys.exit(1)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()

