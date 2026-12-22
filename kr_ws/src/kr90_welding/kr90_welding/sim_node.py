"""ROS 2 node for live kinematic simulation in RViz."""

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

from kr90_welding.controllers import MAX_JOINT_VELOCITY, KinematicController
from kr90_welding.kinematics import WorkcellKinematics
from kr90_welding.trajectory import ZigzagTrajectory


class KinematicSimNode(Node):
    def __init__(self):
        super().__init__('kinematic_sim_node')

        self.declare_parameter('controller', 'b')
        self.declare_parameter('K', 80.0)
        self.declare_parameter('dt', 0.01)
        self.declare_parameter('start_delay', 15.0)

        self.mode = str(self.get_parameter('controller').value)
        self.K = float(self.get_parameter('K').value)
        self.dt = float(self.get_parameter('dt').value)
        self.start_delay = float(self.get_parameter('start_delay').value)
        self.hold_end = 2.0

        self.kin = WorkcellKinematics()
        self.traj = ZigzagTrajectory()
        self.ctrl = KinematicController(self.kin, mode=self.mode, K=self.K)

        self.q_table = np.zeros(2)
        self.f_ab_de = self.kin.fk_table_deposition(self.q_table)

        f_wp1, _, _ = self.traj.sample_in_base(0.0, self.f_ab_de)
        self.q_arm = self.kin.ik_arm(f_wp1)
        self.u_arm = np.zeros(6)

        self.elapsed = 0.0
        self.started = False
        self.finished = False
        self.last_countdown = None
        self.step_count = 0

        self.max_u = 0.0
        self.max_pos_err = 0.0
        self.max_ori_err = 0.0
        self.err_sq_sum = 0.0
        self.err_samples = 0

        # Transient-local QoS so RViz receives static markers even if it finishes loading later
        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.desired_path_pub = self.create_publisher(Path, '/desired_path', latched_qos)
        self.actual_path_pub = self.create_publisher(Path, '/actual_path', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/waypoint_markers', latched_qos)

        self.actual_path = Path()
        self.actual_path.header.frame_id = 'base_link'

        self._publish_static_visuals()
        self._publish_joints()

        self.get_logger().info(
            f'Controller ({self.mode}), K={self.K}, dt={self.dt}s, '
            f'start_delay={self.start_delay}s, duration={self.traj.total_duration:.2f}s'
        )
        self.timer = self.create_timer(self.dt, self._step)

    def _to_pose_stamped(self, frame, stamp):
        msg = PoseStamped()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = stamp
        msg.pose.position.x = float(frame.p.x())
        msg.pose.position.y = float(frame.p.y())
        msg.pose.position.z = float(frame.p.z())
        qx, qy, qz, qw = frame.M.GetQuaternion()
        msg.pose.orientation.x = float(qx)
        msg.pose.orientation.y = float(qy)
        msg.pose.orientation.z = float(qz)
        msg.pose.orientation.w = float(qw)
        return msg

    def _publish_static_visuals(self):
        stamp = self.get_clock().now().to_msg()

        path = Path()
        path.header.frame_id = 'base_link'
        path.header.stamp = stamp

        markers = MarkerArray()
        n_wps = len(self.traj.waypoints_de)
        for i, wp in enumerate(self.traj.waypoints_de):
            f_wp = self.kin.desired_tcp_in_base(wp, self.traj.rpy_de, self.q_table)
            path.poses.append(self._to_pose_stamped(f_wp, stamp))

            m = Marker()
            m.header.frame_id = 'base_link'
            m.header.stamp = stamp
            m.ns = 'waypoints'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(f_wp.p.x())
            m.pose.position.y = float(f_wp.p.y())
            m.pose.position.z = float(f_wp.p.z())
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.006
            m.color.a = 0.95
            if i == 0:
                m.color.r, m.color.g, m.color.b = 1.0, 0.85, 0.1
            elif i == n_wps - 1:
                m.color.r, m.color.g, m.color.b = 0.1, 0.9, 0.1
            else:
                m.color.r, m.color.g, m.color.b = 0.95, 0.3, 0.1
            markers.markers.append(m)

        self.desired_path_pub.publish(path)
        self.marker_pub.publish(markers)

    def _publish_joints(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.kin.arm_joint_names + self.kin.table_joint_names
        msg.position = list(self.q_arm) + list(self.q_table)
        msg.velocity = list(self.u_arm) + [0.0, 0.0]
        self.joint_pub.publish(msg)

    def _step(self):
        if self.elapsed < self.start_delay:
            rem = int(np.ceil(self.start_delay - self.elapsed))
            if rem != self.last_countdown and (rem <= 5 or rem % 5 == 0):
                self.get_logger().info(f'Starting in {rem}s...')
                self.last_countdown = rem
            self._publish_joints()
            self.elapsed += self.dt
            return

        t_traj = self.elapsed - self.start_delay
        if not self.started:
            self.started = True
            self.get_logger().info('Starting zigzag trajectory.')

        if t_traj <= self.traj.total_duration + self.hold_end:
            f_des, xd_dot, _ = self.traj.sample_in_base(t_traj, self.f_ab_de)
            u, err, f_actual = self.ctrl.compute(self.q_arm, f_des, xd_dot)

            if t_traj <= self.traj.total_duration:
                p_err = float(np.linalg.norm(err[:3]))
                o_err = float(np.linalg.norm(err[3:]))
                self.max_u = max(self.max_u, float(np.max(np.abs(u))))
                self.max_pos_err = max(self.max_pos_err, p_err)
                self.max_ori_err = max(self.max_ori_err, o_err)
                self.err_sq_sum += p_err * p_err
                self.err_samples += 1

            self.u_arm = u
            self.q_arm = self.q_arm + self.dt * u
            self._publish_joints()

            # Publish TCP trace at ~20 Hz so RViz doesn't choke on too many poses
            self.step_count += 1
            if self.step_count % 5 == 0:
                stamp = self.get_clock().now().to_msg()
                self.actual_path.header.stamp = stamp
                self.actual_path.poses.append(self._to_pose_stamped(f_actual, stamp))
                self.actual_path_pub.publish(self.actual_path)

            self.elapsed += self.dt
            return

        if not self.finished:
            self.finished = True
            self.u_arm = np.zeros(6)
            rms = np.sqrt(self.err_sq_sum / max(1, self.err_samples))
            status = 'PASS' if self.max_u <= MAX_JOINT_VELOCITY else 'FAIL'
            self.get_logger().info(
                f'Done (Controller {self.mode}, K={self.K}): '
                f'max|u|={self.max_u:.5f} rad/s ({status}), '
                f'max|e_p|={self.max_pos_err * 1e3:.4f} mm, '
                f'RMS|e_p|={rms * 1e3:.4f} mm, '
                f'max|e_o|={self.max_ori_err * 1e3:.4f} mrad'
            )

        self._publish_joints()


def main(args=None):
    rclpy.init(args=args)
    node = KinematicSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
