#!/usr/bin/env python3
import math
import rospy

from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState, Range


class RoboArmDrawingIKNode:
    """
    ROS node that mirrors Unity client's mapping + IK:
      - Input: UV (0..1) + penDown
      - zPlane_cm from VL53 long range topic (m -> cm) + offset
      - Map to robot space (cm)
      - Solve IK (base + shoulder + elbow + wrist)
      - Publish JointState to servo controller command topic
    """

    def __init__(self):
        rospy.init_node("wicom_roboarm_drawing_ik", anonymous=False)

        # ---------- Params (copied from Unity defaults / exposed) ----------
        # Robot kinematics (cm)
        self.L1_cm = float(rospy.get_param("~L1_cm", 6.0))
        self.L2_cm = float(rospy.get_param("~L2_cm", 5.5))
        self.L3_cm = float(rospy.get_param("~L3_cm", 5.5))

        # Workspace / draw options
        self.elbow_up = bool(rospy.get_param("~elbow_up", False))
        self.z_offset_cm = float(rospy.get_param("~z_offset_cm", 2.0))  # Unity: +2f
        self.zPlane_cm_default = float(rospy.get_param("~zPlane_cm_default", 15.0))

        # Use ySpan as draw area like Unity (_drawArea = ySpan)
        self.use_yspan_as_draw_area = bool(rospy.get_param("~use_yspan_as_draw_area", True))

        # Command rate limiting (Unity SendInterval = 0.5s)
        self.send_interval = float(rospy.get_param("~send_interval_sec", 0.5))

        # Servo output mapping (Unity end)
        self.base_scale = float(rospy.get_param("~base_scale", 1.5))
        self.shoulder_scale = float(rospy.get_param("~shoulder_scale", 1.25))
        self.elbow_scale = float(rospy.get_param("~elbow_scale", 1.25))
        self.wrist_scale = float(rospy.get_param("~wrist_scale", 1.25))

        self.base_offset_deg = float(rospy.get_param("~base_offset_deg", 90.0))
        self.shoulder_offset_deg = float(rospy.get_param("~shoulder_offset_deg", 90.0))
        self.elbow_offset_deg = float(rospy.get_param("~elbow_offset_deg", 180.0))
        self.wrist_offset_deg = float(rospy.get_param("~wrist_offset_deg", 100.0))

        # Joint names in servo controller
        self.joint_name_base = rospy.get_param("~joint_name_base", "base")
        self.joint_name_shoulder = rospy.get_param("~joint_name_shoulder", "shoulder")
        self.joint_name_elbow = rospy.get_param("~joint_name_elbow", "elbow")
        self.joint_name_wrist = rospy.get_param("~joint_name_wrist", "wrist_pitch")

        self.servo_command_topic = rospy.get_param("~servo_command_topic", "/pca9685_servo/command")

        # Input topics
        self.uv_topic = rospy.get_param("~input_uv_topic", "input_uv")
        self.vl53_long_topic = rospy.get_param("~vl53_long_topic", "/vl53/long_range")

        # Auto draw (square)
        self.auto_draw = bool(rospy.get_param("~auto_draw", False))
        self.auto_loop = bool(rospy.get_param("~auto_loop", True))
        self.auto_point_interval = float(rospy.get_param("~auto_point_interval", 0.2))
        self.auto_square_side_uv = float(rospy.get_param("~auto_square_side_uv", 0.25))
        self.auto_points_per_side = int(rospy.get_param("~auto_points_per_side", 20))

        # ---------- State ----------
        self._zPlane_cm = self.zPlane_cm_default

        self._have_uv = False
        self._last_u = 0.5
        self._last_v = 0.5
        self._last_pen_down = False

        self._last_send_time = 0.0

        # Auto path
        self._auto_path = []
        self._auto_index = 0
        self._auto_next_time = rospy.get_time()

        # ---------- Pub/Sub ----------
        self.pub_debug_target = rospy.Publisher("~debug_target_cm", Point, queue_size=10)
        self.pub_debug_angles = rospy.Publisher("~debug_angles", JointState, queue_size=10)

        self.pub_servo_cmd = rospy.Publisher(self.servo_command_topic, JointState, queue_size=10)

        self.sub_uv = rospy.Subscriber(self.uv_topic, Point, self._on_uv, queue_size=10)
        self.sub_vl53 = rospy.Subscriber(self.vl53_long_topic, Range, self._on_vl53_long, queue_size=10)

        # Timer
        self.timer = rospy.Timer(rospy.Duration(0.02), self._tick)  # 50 Hz internal loop

        if self.auto_draw:
            self._build_auto_square_path()

        rospy.loginfo(
            "DrawingIK node started. input_uv=%s vl53_long=%s servo_command_topic=%s auto_draw=%s",
            rospy.resolve_name(self.uv_topic),
            self.vl53_long_topic,
            self.servo_command_topic,
            self.auto_draw,
        )

    # ---------- Subscribers ----------
    def _on_vl53_long(self, msg: Range):
        # msg.range in meters
        if msg.range is None or math.isnan(msg.range) or msg.range <= 0.0:
            return
        self._zPlane_cm = msg.range * 100.0 + self.z_offset_cm

    def _on_uv(self, msg: Point):
        # geometry_msgs/Point: x=u, y=v, z=penDown (0/1)
        self._last_u = float(msg.x)
        self._last_v = float(msg.y)
        self._last_pen_down = (float(msg.z) >= 0.5)
        self._have_uv = True

    # ---------- Workspace & mapping (from Unity) ----------
    def calculate_workspace(self, zDistanceCm: float):
        r_max_total = self.L1_cm + self.L2_cm + self.L3_cm
        r_max_total_sq = r_max_total * r_max_total
        z_dist_sq = zDistanceCm * zDistanceCm

        if z_dist_sq >= r_max_total_sq:
            xHalfSpan = 0.0
        else:
            xHalfSpan = math.sqrt(r_max_total_sq - z_dist_sq)

        r_max_L1_L2 = self.L1_cm + self.L2_cm
        r_max_L1_L2_sq = r_max_L1_L2 * r_max_L1_L2

        r_wrist_at_X_zero = zDistanceCm - self.L3_cm
        r_wrist_sq = r_wrist_at_X_zero * r_wrist_at_X_zero

        if r_wrist_sq >= r_max_L1_L2_sq:
            yHalfSpan = 0.0
        else:
            yHalfSpan = math.sqrt(r_max_L1_L2_sq - r_wrist_sq)

        return xHalfSpan, yHalfSpan

    def map_to_robot_space_3d(self, u01: float, v01: float, penDown: bool):
        # Unity uses _drawArea = ySpan (not half-span)
        xHalf, yHalf = self.calculate_workspace(self._zPlane_cm)
        draw_area = (2.0 * yHalf) if self.use_yspan_as_draw_area else (2.0 * xHalf)

        # Map UV [0..1] to [-draw_area, +draw_area] (Unity code)
        Xr_cm = (2.0 * u01 - 1.0) * draw_area
        Yr_cm = (2.0 * v01 - 1.0) * draw_area
        Zr_cm = self._zPlane_cm
        return Xr_cm, Yr_cm, Zr_cm, draw_area

    # ---------- IK (from Unity SolveIK3DWithBase) ----------
    def solve_ik_3d_with_base(self, Xr_cm, Yr_cm, Zr_cm, elbow_up_mode):
        # Base
        theta0 = math.atan2(Xr_cm, Zr_cm)  # rad

        # planar reach
        r_target = math.sqrt(Xr_cm * Xr_cm + Zr_cm * Zr_cm)
        y_target = Yr_cm

        r_wrist = r_target - self.L3_cm
        y_wrist = y_target

        d_sq = r_wrist * r_wrist + y_wrist * y_wrist
        L1_sq = self.L1_cm * self.L1_cm
        L2_sq = self.L2_cm * self.L2_cm

        cosTheta2 = (d_sq - L1_sq - L2_sq) / (2.0 * self.L1_cm * self.L2_cm)
        cosTheta2 = max(-1.0, min(1.0, cosTheta2))

        theta2 = math.acos(cosTheta2)  # elbow
        if elbow_up_mode:
            theta2 = -theta2

        k1 = self.L1_cm + self.L2_cm * math.cos(theta2)
        k2 = self.L2_cm * math.sin(theta2)

        theta1 = math.atan2(y_wrist, r_wrist) - math.atan2(k2, k1)
        theta3 = -(theta1 + theta2)

        # degrees
        deg0 = math.degrees(theta0)
        deg1 = math.degrees(theta1)
        deg2 = math.degrees(theta2)
        deg3 = math.degrees(theta3)

        # Unity servo mapping
        degBase = self.base_offset_deg + (deg0 * self.base_scale)
        degShoulder = self.shoulder_offset_deg - (deg1 * self.shoulder_scale)
        degElbow = self.elbow_offset_deg + (deg2 * self.elbow_scale)
        degWrist = self.wrist_offset_deg - (deg3 * self.wrist_scale)

        return degBase, degShoulder, degElbow, degWrist

    # ---------- Auto draw square ----------
    def _build_auto_square_path(self):
        self._auto_path = []
        half = max(0.0, min(1.0, self.auto_square_side_uv)) * 0.5

        c0 = (0.5 - half, 0.5 - half)
        c1 = (0.5 + half, 0.5 - half)
        c2 = (0.5 + half, 0.5 + half)
        c3 = (0.5 - half, 0.5 + half)

        def add_segment(a, b, n):
            n = max(2, int(n))
            for i in range(n):
                t = 0.0 if n <= 1 else float(i) / float(n - 1)
                u = a[0] + (b[0] - a[0]) * t
                v = a[1] + (b[1] - a[1]) * t
                self._auto_path.append((max(0.0, min(1.0, u)), max(0.0, min(1.0, v))))

        add_segment(c0, c1, self.auto_points_per_side)
        add_segment(c1, c2, self.auto_points_per_side)
        add_segment(c2, c3, self.auto_points_per_side)
        add_segment(c3, c0, self.auto_points_per_side)

        self._auto_index = 0
        self._auto_next_time = rospy.get_time()

        rospy.loginfo("Auto square path built: %d points", len(self._auto_path))

    def _auto_sample(self):
        if not self._auto_path:
            return 0.5, 0.5, False

        now = rospy.get_time()
        if now >= self._auto_next_time:
            self._auto_next_time = now + max(0.01, self.auto_point_interval)
            self._auto_index += 1
            if self._auto_index >= len(self._auto_path):
                if self.auto_loop:
                    self._auto_index = 0
                else:
                    self.auto_draw = False
                    return self._auto_path[-1][0], self._auto_path[-1][1], False

        u, v = self._auto_path[self._auto_index]
        return u, v, True  # penDown True while auto

    # ---------- Main loop ----------
    def _tick(self, _evt):
        # Input selection: auto has priority (like Unity)
        if self.auto_draw:
            u01, v01, penDown = self._auto_sample()
        else:
            if not self._have_uv:
                return
            u01 = self._last_u
            v01 = self._last_v
            penDown = self._last_pen_down

        # Clamp UV
        u01 = max(0.0, min(1.0, u01))
        v01 = max(0.0, min(1.0, v01))

        Xr_cm, Yr_cm, Zr_cm, draw_area = self.map_to_robot_space_3d(u01, v01, penDown)

        # Debug target
        dbg = Point()
        dbg.x = Xr_cm
        dbg.y = Yr_cm
        dbg.z = Zr_cm
        self.pub_debug_target.publish(dbg)

        # IK
        degBase, degShoulder, degElbow, degWrist = self.solve_ik_3d_with_base(
            Xr_cm, Yr_cm, Zr_cm, self.elbow_up
        )

        # Debug angles
        js_dbg = JointState()
        js_dbg.header.stamp = rospy.Time.now()
        js_dbg.name = [self.joint_name_base, self.joint_name_shoulder, self.joint_name_elbow, self.joint_name_wrist]
        # publish radians (JointState convention)
        js_dbg.position = [math.radians(degBase), math.radians(degShoulder), math.radians(degElbow), math.radians(degWrist)]
        self.pub_debug_angles.publish(js_dbg)

        # Rate limit send (Unity only sends when drawing)
        if not penDown:
            return

        now = rospy.get_time()
        if (now - self._last_send_time) < self.send_interval:
            return
        self._last_send_time = now

        # Send command to servo controller
        cmd = JointState()
        cmd.header.stamp = rospy.Time.now()
        cmd.name = [self.joint_name_base, self.joint_name_shoulder, self.joint_name_elbow, self.joint_name_wrist]
        # IMPORTANT: servo controller accepts radians or degrees (it tries radians if abs(pos)<6.3 else degrees)
        # We'll send degrees to be explicit and match Unity (and avoid mistaken rad conversion).
        cmd.position = [degBase, degShoulder, degElbow, degWrist]
        self.pub_servo_cmd.publish(cmd)


def main():
    try:
        RoboArmDrawingIKNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass


if __name__ == "__main__":
    main()