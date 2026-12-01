"""Ground station node: the flight controller's TELEM frames (and, from a simulation, its
TRUTH frames) arrive over UDP and go out as standard ROS 2 messages, for Foxglove and
rosbag. One frame per datagram, as qsim_hil --telemetry and qsim_telemetry send them.

Topics (frame "map", ENU; the vehicle's body frame is FLU):
  /qr/estimate/odom    nav_msgs/Odometry       estimate, with the filter's covariance
  /qr/estimate/pose    geometry_msgs/PoseStamped
  /qr/estimate/path    nav_msgs/Path           the last path_seconds, at 2 Hz (live view; a
                                               recording keeps the poses, which draw the same trail)
  /qr/setpoint         geometry_msgs/PointStamped  where the controller is flying to
  /qr/sigma            geometry_msgs/Vector3Stamped  position 1-sigma per axis [m]
  /qr/bias/gyro        geometry_msgs/Vector3Stamped  [rad/s]
  /qr/bias/accel       geometry_msgs/Vector3Stamped  [m/s^2]
  /qr/motors           std_msgs/Float32MultiArray    rotor speed commands [rad/s]
  /qr/truth/pose, /qr/truth/path, /qr/reference      from TRUTH frames
  /qr/error            geometry_msgs/Vector3Stamped  estimate - truth [m]
  /qr/markers          visualization_msgs/MarkerArray  vehicle, 3-sigma position ellipsoid
  /diagnostics         diagnostic_msgs/DiagnosticArray  estimator and link health, 1 Hz
  /tf                  map -> base_link (estimate), map -> base_link_truth
"""
import socket

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, PointStamped, PoseStamped, TransformStamped, Vector3Stamped
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import ColorRGBA, Float32MultiArray
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from qr_ground import proto

ARM = 0.17  # rotor arm [m], X layout


def _pose(stamp, frame, pos, q):
    p = PoseStamped()
    p.header.stamp = stamp
    p.header.frame_id = frame
    p.pose.position.x, p.pose.position.y, p.pose.position.z = (float(v) for v in pos)
    p.pose.orientation.w, p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z = (float(v) for v in q)
    return p


def _vec(stamp, frame, v):
    m = Vector3Stamped()
    m.header.stamp = stamp
    m.header.frame_id = frame
    m.vector.x, m.vector.y, m.vector.z = (float(x) for x in v)
    return m


def _color(r, g, b, a=1.0):
    return ColorRGBA(r=r, g=g, b=b, a=a)


class GroundStation(Node):
    def __init__(self):
        super().__init__("qr_ground")
        self.declare_parameter("udp_port", 14560)
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("path_seconds", 30.0)
        self.frame = self.get_parameter("frame_id").value
        self.path_len = int(self.get_parameter("path_seconds").value * 50)
        port = self.get_parameter("udp_port").value
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", port))
        self.sock.setblocking(False)

        pub = self.create_publisher
        self.p_odom = pub(Odometry, "/qr/estimate/odom", 10)
        self.p_pose = pub(PoseStamped, "/qr/estimate/pose", 10)
        self.p_path = pub(Path, "/qr/estimate/path", 1)
        self.p_sp = pub(PointStamped, "/qr/setpoint", 10)
        self.p_sigma = pub(Vector3Stamped, "/qr/sigma", 10)
        self.p_bg = pub(Vector3Stamped, "/qr/bias/gyro", 10)
        self.p_ba = pub(Vector3Stamped, "/qr/bias/accel", 10)
        self.p_motors = pub(Float32MultiArray, "/qr/motors", 10)
        self.p_tpose = pub(PoseStamped, "/qr/truth/pose", 10)
        self.p_tpath = pub(Path, "/qr/truth/path", 1)
        self.p_ref = pub(PointStamped, "/qr/reference", 10)
        self.p_err = pub(Vector3Stamped, "/qr/error", 10)
        self.p_markers = pub(MarkerArray, "/qr/markers", 10)
        self.p_diag = pub(DiagnosticArray, "/diagnostics", 10)
        self.tf = TransformBroadcaster(self)

        self.path = Path()
        self.tpath = Path()
        self.path.header.frame_id = self.tpath.header.frame_id = self.frame
        self.last_truth = None
        self.last_telem = None
        self.n_telem = self.n_truth = self.n_bad = self.gaps = self.rejected = 0
        self.window_telem = 0
        self.rate_exec_max = self.est_step_max = 0
        self.create_timer(0.005, self.poll)
        self.create_timer(0.5, self.publish_paths)
        self.create_timer(1.0, self.diagnostics)
        self.get_logger().info(f"listening for telemetry on UDP {port}")

    def poll(self):
        while True:
            try:
                data = self.sock.recv(2048)
            except BlockingIOError:
                return
            msgs = proto.decode_frames(data)
            if not msgs:
                self.n_bad += 1
            for m in msgs:
                (self.on_telem if isinstance(m, proto.Telem) else self.on_truth)(m)

    def on_telem(self, t):
        stamp = self.get_clock().now().to_msg()
        if self.last_telem is not None and t.seq != self.last_telem.seq + 1:
            self.gaps += 1
        self.last_telem = t
        self.n_telem += 1
        self.window_telem += 1
        self.rejected += t.rejected
        self.rate_exec_max = max(self.rate_exec_max, t.rate_exec_us)
        self.est_step_max = max(self.est_step_max, t.est_step_us)
        if not t.est_status & proto.TELEM_RUNNING:
            return

        pose = _pose(stamp, self.frame, t.pos, t.q)
        self.p_pose.publish(pose)
        odom = Odometry()
        odom.header = pose.header
        odom.child_frame_id = "base_link"
        odom.pose.pose = pose.pose
        cov = [0.0] * 36
        for i in range(3):
            cov[i * 7] = t.pos_sigma[i] ** 2
            cov[(i + 3) * 7] = t.att_sigma[i] ** 2
        odom.pose.covariance = cov
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = (float(v) for v in t.vel)
        self.p_odom.publish(odom)

        self.path.poses.append(pose)
        del self.path.poses[: -self.path_len]

        sp = PointStamped()
        sp.header = pose.header
        sp.point.x, sp.point.y, sp.point.z = (float(v) for v in t.pos_sp)
        self.p_sp.publish(sp)
        self.p_sigma.publish(_vec(stamp, self.frame, t.pos_sigma))
        self.p_bg.publish(_vec(stamp, "base_link", t.gyro_bias))
        self.p_ba.publish(_vec(stamp, "base_link", t.accel_bias))
        self.p_motors.publish(Float32MultiArray(data=[float(w) for w in t.rotor_cmd]))
        self.publish_tf(stamp, "base_link", t.pos, t.q)
        if self.last_truth is not None:
            self.p_err.publish(_vec(stamp, self.frame, [a - b for a, b in zip(t.pos, self.last_truth.pos)]))
        self.p_markers.publish(self.markers(stamp, t))

    def on_truth(self, tr):
        stamp = self.get_clock().now().to_msg()
        self.last_truth = tr
        self.n_truth += 1
        pose = _pose(stamp, self.frame, tr.pos, tr.q)
        self.p_tpose.publish(pose)
        self.tpath.poses.append(pose)
        del self.tpath.poses[: -self.path_len]
        ref = PointStamped()
        ref.header = pose.header
        ref.point.x, ref.point.y, ref.point.z = (float(v) for v in tr.ref)
        self.p_ref.publish(ref)
        self.publish_tf(stamp, "base_link_truth", tr.pos, tr.q)

    def publish_paths(self):
        stamp = self.get_clock().now().to_msg()
        for path, pub in ((self.path, self.p_path), (self.tpath, self.p_tpath)):
            if path.poses:
                path.header.stamp = stamp
                pub.publish(path)

    def publish_tf(self, stamp, child, pos, q):
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = self.frame
        tf.child_frame_id = child
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = (float(v) for v in pos)
        r = tf.transform.rotation
        r.w, r.x, r.y, r.z = (float(v) for v in q)
        self.tf.sendTransform(tf)

    def markers(self, stamp, t):
        """The vehicle (arms and rotors, in base_link) and its 3-sigma position ellipsoid."""
        out = MarkerArray()
        arms = Marker()
        arms.header.stamp = stamp
        arms.header.frame_id = "base_link"
        arms.ns, arms.id, arms.type = "vehicle", 0, Marker.LINE_LIST
        arms.scale.x = 0.02
        arms.color = _color(0.15, 0.49, 0.88)
        d = ARM / 2 ** 0.5
        for sx, sy in ((1, 1), (1, -1)):
            arms.points += [Point(x=sx * d, y=sy * d, z=0.0), Point(x=-sx * d, y=-sy * d, z=0.0)]
        out.markers.append(arms)
        for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, -1), (-1, 1))):  # FL, FR, RR, RL
            m = Marker()
            m.header = arms.header
            m.ns, m.id, m.type = "vehicle", 1 + i, Marker.CYLINDER
            m.pose.position.x, m.pose.position.y = sx * d, sy * d
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.12
            m.scale.z = 0.01
            front = sx > 0
            m.color = _color(0.96, 0.45, 0.19, 0.8) if front else _color(0.4, 0.4, 0.4, 0.8)
            out.markers.append(m)
        e = Marker()
        e.header.stamp = stamp
        e.header.frame_id = self.frame
        e.ns, e.id, e.type = "uncertainty", 0, Marker.SPHERE
        e.pose.position.x, e.pose.position.y, e.pose.position.z = (float(v) for v in t.pos)
        e.pose.orientation.w = 1.0
        e.scale.x, e.scale.y, e.scale.z = (6.0 * float(s) for s in t.pos_sigma)  # 3-sigma diameter
        e.color = _color(0.15, 0.49, 0.88, 0.15)
        out.markers.append(e)
        return out

    def diagnostics(self):
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        t = self.last_telem
        st = DiagnosticStatus(name="qr: estimator", hardware_id="flight controller")
        if t is None:
            st.level, st.message = DiagnosticStatus.STALE, "no telemetry"
        else:
            running, armed = bool(t.est_status & proto.TELEM_RUNNING), bool(t.est_status & proto.TELEM_ARMED)
            st.level = DiagnosticStatus.OK if running and armed else DiagnosticStatus.WARN
            st.message = "flying on the estimate" if armed else ("aligned, pre-flight" if running else "not started")
            sig = t.pos_sigma
            st.values = [
                KeyValue(key="position sigma [m]", value=f"{sig[0]:.3f} {sig[1]:.3f} {sig[2]:.3f}"),
                KeyValue(key="attitude sigma [deg]", value=" ".join(f"{57.29578 * a:.2f}" for a in t.att_sigma)),
                KeyValue(key="gyro bias [deg/s]", value=" ".join(f"{57.29578 * b:.3f}" for b in t.gyro_bias)),
                KeyValue(key="measurements rejected (total)", value=str(self.rejected)),
                KeyValue(key="estimator step max [us]", value=str(self.est_step_max)),
            ]
        link = DiagnosticStatus(name="qr: telemetry link", hardware_id="udp")
        link.level = DiagnosticStatus.OK if self.window_telem > 0 and self.gaps == 0 else DiagnosticStatus.WARN
        link.message = f"{self.window_telem} TELEM/s"
        link.values = [
            KeyValue(key="TELEM received", value=str(self.n_telem)),
            KeyValue(key="TRUTH received", value=str(self.n_truth)),
            KeyValue(key="sequence gaps", value=str(self.gaps)),
            KeyValue(key="undecodable datagrams", value=str(self.n_bad)),
            KeyValue(key="rate loop step max [us]", value=str(self.rate_exec_max)),
        ]
        arr.status = [st, link]
        self.p_diag.publish(arr)
        self.window_telem = 0


def main():
    rclpy.init()
    node = GroundStation()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
