"""PyKDL kinematics loaded directly from workcell.urdf.xacro."""

import math
import os

import numpy as np
import PyKDL as kdl
import xacro
from ament_index_python.packages import get_package_share_directory
from urdf_parser_py.urdf import URDF


def _origin_to_frame(origin):
    if origin is None:
        return kdl.Frame.Identity()
    xyz = origin.xyz or [0.0, 0.0, 0.0]
    rpy = origin.rpy or [0.0, 0.0, 0.0]
    return kdl.Frame(kdl.Rotation.RPY(*rpy), kdl.Vector(*xyz))


def urdf_to_kdl_chain(robot, root_link, tip_link):
    """Build a PyKDL.Chain and joint limit arrays between root_link and tip_link.

    URDF applies a joint's <origin> before rotating around <axis>, whereas KDL's
    Segment applies the joint rotation before f_tip. Splitting each movable joint
    into a fixed origin segment + revolute segment matches URDF exactly.
    """
    joint_names = robot.get_chain(root_link, tip_link, joints=True, links=False, fixed=True)

    chain = kdl.Chain()
    active_joints = []
    q_min = []
    q_max = []

    for jname in joint_names:
        joint = robot.joint_map[jname]
        f_origin = _origin_to_frame(joint.origin)

        if joint.type == 'fixed':
            chain.addSegment(kdl.Segment(joint.child, kdl.Joint(kdl.Joint.Fixed), f_origin))
        elif joint.type in ('revolute', 'continuous'):
            axis = joint.axis or [0.0, 0.0, 1.0]
            chain.addSegment(kdl.Segment(f'{jname}_origin', kdl.Joint(kdl.Joint.Fixed), f_origin))
            kdl_joint = kdl.Joint(jname, kdl.Vector(0, 0, 0), kdl.Vector(*axis), kdl.Joint.RotAxis)
            chain.addSegment(kdl.Segment(joint.child, kdl_joint, kdl.Frame.Identity()))

            active_joints.append(jname)
            if joint.limit is not None and joint.limit.lower is not None:
                q_min.append(float(joint.limit.lower))
                q_max.append(float(joint.limit.upper))
            else:
                q_min.append(-2.0 * math.pi)
                q_max.append(2.0 * math.pi)
        else:
            raise ValueError(f'Unsupported joint type: {joint.type} ({jname})')

    return chain, active_joints, np.array(q_min), np.array(q_max)


def jacobian_to_matrix(jac):
    mat = np.zeros((jac.rows(), jac.columns()))
    for r in range(jac.rows()):
        for c in range(jac.columns()):
            mat[r, c] = jac[r, c]
    return mat


def pose_error(f_current, f_desired):
    """6D pose error [p_d - p; e_o] in base_link, matching KDL's geometric Jacobian."""
    tw = kdl.diff(f_current, f_desired)
    return np.array([tw.vel.x(), tw.vel.y(), tw.vel.z(), tw.rot.x(), tw.rot.y(), tw.rot.z()])


class WorkcellKinematics:
    def __init__(self, xacro_path=None):
        if xacro_path is None:
            pkg_share = get_package_share_directory('kr90_welding')
            xacro_path = os.path.join(pkg_share, 'urdf', 'workcell.urdf.xacro')

        urdf_xml = xacro.process_file(xacro_path).toxml()
        self.robot = URDF.from_xml_string(urdf_xml)

        self.arm_chain, self.arm_joint_names, self.arm_q_min, self.arm_q_max = (
            urdf_to_kdl_chain(self.robot, 'base_link', 'tcp_link')
        )
        self.table_chain, self.table_joint_names, self.table_q_min, self.table_q_max = (
            urdf_to_kdl_chain(self.robot, 'base_link', 'table_deposition_frame')
        )

        self._arm_fk = kdl.ChainFkSolverPos_recursive(self.arm_chain)
        self._arm_jac = kdl.ChainJntToJacSolver(self.arm_chain)
        self._arm_ik_vel = kdl.ChainIkSolverVel_pinv(self.arm_chain)
        self._arm_ik_lma = kdl.ChainIkSolverPos_LMA(self.arm_chain)
        self._arm_ik_nr = kdl.ChainIkSolverPos_NR_JL(
            self.arm_chain,
            self._to_jnt(self.arm_q_min),
            self._to_jnt(self.arm_q_max),
            self._arm_fk,
            self._arm_ik_vel,
            maxiter=500,
            eps=1e-10,
        )
        self._table_fk = kdl.ChainFkSolverPos_recursive(self.table_chain)

    @staticmethod
    def _to_jnt(q):
        arr = kdl.JntArray(len(q))
        for i, v in enumerate(q):
            arr[i] = float(v)
        return arr

    @staticmethod
    def _from_jnt(arr):
        return np.array([arr[i] for i in range(arr.rows())])

    def fk_arm(self, q_arm):
        frame = kdl.Frame()
        self._arm_fk.JntToCart(self._to_jnt(q_arm), frame)
        return frame

    def fk_table_deposition(self, q_table=None):
        if q_table is None:
            q_table = np.zeros(2)
        frame = kdl.Frame()
        self._table_fk.JntToCart(self._to_jnt(q_table), frame)
        return frame

    def desired_tcp_in_base(self, p_dt, rpy_dt=(math.pi, 0.0, math.pi / 2.0), q_table=None):
        f_ab_de = self.fk_table_deposition(q_table)
        f_de_t = kdl.Frame(kdl.Rotation.RPY(*rpy_dt), kdl.Vector(*p_dt))
        return f_ab_de * f_de_t

    def jacobian_arm(self, q_arm):
        jac = kdl.Jacobian(len(self.arm_joint_names))
        self._arm_jac.JntToJac(self._to_jnt(q_arm), jac)
        return jacobian_to_matrix(jac)

    def ik_arm(self, f_desired, q_seed=None):
        if q_seed is None:
            # Elbow-up, wrist-down seed on the non-flipped (A4 ~ 0, A5 > 0) branch
            q_seed = np.array([0.0, -1.2, 2.6, 0.0, 0.2, math.pi / 2.0])

        q_out = kdl.JntArray(len(self.arm_joint_names))
        ret = self._arm_ik_nr.CartToJnt(self._to_jnt(q_seed), f_desired, q_out)
        if ret < 0:
            # Fall back to LMA if seed needs to pass near the A5 = 0 wrist singularity
            q_lma = kdl.JntArray(len(self.arm_joint_names))
            if self._arm_ik_lma.CartToJnt(self._to_jnt(q_seed), f_desired, q_lma) < 0:
                raise RuntimeError('KDL IK failed to converge')
            if self._arm_ik_nr.CartToJnt(q_lma, f_desired, q_out) < 0:
                raise RuntimeError('KDL IK failed to converge within joint limits')
        return self._from_jnt(q_out)
