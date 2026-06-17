#!/usr/bin/env python3
"""Republish joint states with the ROHand's coupled-linkage joints resolved.

The ROHand is a coupled four-bar mechanism: each finger is driven by a single
prismatic "slider" joint, and the abpart/proximal/distal/connecting joints are
not independent - their angles are a (nonlinear) function of the slider. The
SolidWorks-exported URDF models every joint as free, so a plain
``joint_state_publisher_gui`` lets you move them independently and the hand
visually falls apart.

This node mirrors how the upstream ``rohand_ros2_pkg`` handles the URDF
(``scripts/urdf/rohand_urdf.py`` + ``FingerMathURDF.py``): it takes the slider
positions and recomputes the dependent joint angles via ``HAND_FingerPosToAngle``
so the linkage always stays consistent.

Pipeline (see view_ur_with_rohand.launch.xml):
    joint_state_publisher_gui --(gui_joint_states)--> this node --(joint_states)--> robot_state_publisher

Arm joints (and anything not recognised as a hand driver) are passed through
unchanged, so the same node works for the merged UR + ROHand model.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

# ---------------------------------------------------------------------------
# Finger / thumb linkage math, ported verbatim from the upstream package
# (rohand_ros2_pkg/scripts/urdf/FingerMathURDF.py). Kept inline so this node
# is self-contained and has no cross-package import dependency.
# ---------------------------------------------------------------------------
MAX_ANGLES_URDF = 4
MAX_ANGLES_URDF_THUMB = 3
NUM_FINGERS = 5
EXTRA_MOTORS = 1

PI = 3.141592653589793
HALF_PI = 1.570796326794896
ONE_HALF_PI = 4.71238898038469


def METER_TO_MILLIMETER(value):
    return value * 1000


def CLAMP(value, min_value, max_value):
    return max(min(value, max_value), min_value)


def ANGLE_COS(L_a, L_b, L_c):
    # Clamp guards against tiny domain overruns at the travel limits.
    return math.acos(CLAMP((L_b * L_b + L_c * L_c - L_a * L_a) / (2 * L_b * L_c), -1.0, 1.0))


def LENGTH_COS(angle, L_b, L_c):
    return math.sqrt(L_b * L_b + L_c * L_c - 2 * L_b * L_c * math.cos(angle))


def SQRT(value):
    return math.sqrt(value)


def ATAN(value):
    return math.atan(value)


ThumbParams = [
    11.48, 0.48, 10.98, 10.00, 0.5983, 43.78, 2.08, 0.2155, 52.52, 9.90,
    11.30, 1.2976, 27.54, 51.30, 26.8, 0.4184, 13.31,
]

FingerParams = [
    [12.70, 8.60, 19.63, 14.25, 0.5353, 0.7624, 0.8496, 35.92, 27.44, 8.63, 7.69, 34.14, 50.23],
    [13.17, 8.60, 19.63, 14.31, 0.5353, 0.7763, 0.8496, 41.01, 32.39, 8.63, 7.69, 39.48, 50.23],
    [13.00, 8.60, 19.63, 14.25, 0.5353, 0.7624, 0.8496, 35.92, 27.44, 8.63, 7.69, 34.14, 50.23],
    [13.15, 8.60, 19.63, 14.27, 0.5353, 0.7502, 0.8141, 31.93, 23.59, 8.63, 7.53, 30.85, 35.53],
]

OffsetAngleForURDF_Thumb = [0.6074383248631001, 2.8197538544904397, 1.2557970445133417]

OffsetAngleForURDF = [
    [3.055350818197261, 3.097067763726074, 2.87820648914036, 2.3908318621005367],
    [3.0346826701825362, 3.073820699422426, 2.944724914084966, 2.391084783991995],
    [3.0397366575345286, 3.065587927708385, 2.837397232568017, 2.3530467141470157],
    [3.0307258069795937, 3.0363511158112364, 2.865085492814143, 2.2973462058501406],
]


def THUMB_OffsetToAngle(offset_to_ref):
    pos = METER_TO_MILLIMETER(offset_to_ref)
    Angle_Thumb = [0] * MAX_ANGLES_URDF_THUMB
    L_BP0, L_OP, L_AB, L_OA, Angle_OAR, L_CT0, L_OT, Angle_EOQ, L_OE, L_CD, \
        L_ED, Angle_DEF, L_EF, XE = ThumbParams[:14]

    L_BP = L_BP0 + pos
    L_OB = SQRT(L_OP * L_OP + L_BP * L_BP)
    Angle_OBP = ATAN(L_OP / L_BP)
    Angle_AOB = ANGLE_COS(L_AB, L_OA, L_OB)
    Angle_AOQ = Angle_AOB - Angle_OBP
    Angle_QOS = Angle_AOQ - Angle_OAR

    L_CT = L_CT0 + pos
    L_OC = SQRT(L_CT * L_CT + L_OT * L_OT)
    Angle_OCT = ATAN(L_OT / L_CT)
    Angle_EOC = Angle_EOQ + Angle_OCT
    L_CE = LENGTH_COS(Angle_EOC, L_OE, L_OC)
    Angle_CED = ANGLE_COS(L_CD, L_CE, L_ED)
    Angle_CEF = Angle_CED + Angle_DEF
    L_CF = LENGTH_COS(Angle_CEF, L_CE, L_EF)
    Angle_ECF = ANGLE_COS(L_EF, L_CE, L_CF)
    Angle_ECU = HALF_PI - ATAN((XE - L_CT) / L_CE)
    Angle_FCU = Angle_ECU - Angle_ECF
    Angle_QCF = HALF_PI - Angle_FCU
    Angle_ECD = ANGLE_COS(L_ED, L_CD, L_CE)
    Angle_ECQ = Angle_QCF - Angle_ECF
    Angle_DCT = Angle_ECD + Angle_ECQ + HALF_PI

    Angle_OCD = Angle_DCT - Angle_OCT
    L_OD = LENGTH_COS(Angle_OCD, L_OC, L_CD)
    Angle_OED = ANGLE_COS(L_OD, L_OE, L_ED)

    Angle_Thumb[0] = Angle_QOS - OffsetAngleForURDF_Thumb[0]
    Angle_Thumb[1] = Angle_DCT - OffsetAngleForURDF_Thumb[1]
    Angle_Thumb[2] = OffsetAngleForURDF_Thumb[2] - Angle_OED
    return Angle_Thumb


def FINGER_OffsetToAngle(finger_id, offset_to_ref):
    pos = METER_TO_MILLIMETER(offset_to_ref)
    finger_id -= 1

    X_A0 = FingerParams[finger_id][0]
    L_AP = FingerParams[finger_id][1]
    L_AC = FingerParams[finger_id][2]
    L_OC = FingerParams[finger_id][3]
    Angle_BOQ = FingerParams[finger_id][4]
    Angle_COD = FingerParams[finger_id][5]
    Angle_EDF = FingerParams[finger_id][6]
    L_OD = FingerParams[finger_id][7]
    L_OB = FingerParams[finger_id][9]
    L_DE = FingerParams[finger_id][10]
    L_BE = FingerParams[finger_id][11]

    L_OP = X_A0 + pos
    L_OA = SQRT(L_OP * L_OP + L_AP * L_AP)
    Angle_AOP = ANGLE_COS(L_AP, L_OA, L_OP)
    Angle_OAP = HALF_PI - Angle_AOP
    Angle_CAO = ANGLE_COS(L_OC, L_AC, L_OA)
    Angle_CAR = ONE_HALF_PI - Angle_OAP - Angle_CAO

    Angle_COA = ANGLE_COS(L_AC, L_OC, L_OA)
    Angle_COP = Angle_AOP + Angle_COA
    Angle_DOP = Angle_COD + Angle_COP

    Angle_DOQ = PI - Angle_DOP
    Angle_DOB = Angle_BOQ + Angle_DOQ
    L_BD = LENGTH_COS(Angle_DOB, L_OB, L_OD)
    Angle_BDO = ANGLE_COS(L_OB, L_BD, L_OD)
    Angle_BDE = ANGLE_COS(L_BE, L_DE, L_BD)
    Angle_EDO = Angle_BDE - Angle_BDO
    Angle_EBO = ANGLE_COS(LENGTH_COS(Angle_BDE, L_DE, L_OD), L_BE, L_OB)

    Angle_FDO = Angle_EDF + Angle_EDO

    return [
        Angle_CAR - OffsetAngleForURDF[finger_id][0],  # abpart
        Angle_DOP - OffsetAngleForURDF[finger_id][1],  # proximal
        Angle_FDO - OffsetAngleForURDF[finger_id][2],  # distal
        Angle_EBO - OffsetAngleForURDF[finger_id][3],  # connecting
    ]


def HAND_FingerPosToAngle(finger_id, pos):
    if finger_id >= NUM_FINGERS + EXTRA_MOTORS:
        return None
    if finger_id >= NUM_FINGERS:
        return pos
    pos -= 0.003
    if finger_id == 0:
        return THUMB_OffsetToAngle(pos)
    return FINGER_OffsetToAngle(finger_id, pos)


# ---------------------------------------------------------------------------
# Joint groupings (ported from rohand_urdf.py). Names here are unprefixed; the
# node applies the configurable tf_prefix at runtime.
# ---------------------------------------------------------------------------
THUMB_ID = 0

# finger_id -> ordered joint names for that linkage group.
JOINTS_NAME = {
    0: ['th_proximal_link', 'th_slider_link', 'th_connecting_link', 'th_distal_link'],
    1: ['if_slider_link', 'if_slider_abpart_link', 'if_proximal_link', 'if_distal_link', 'if_connecting_link'],
    2: ['mf_slider_link', 'mf_slider_abpart_link', 'mf_proximal_link', 'mf_distal_link', 'mf_connecting_link'],
    3: ['rf_slider_link', 'rf_slider_abpart_link', 'rf_proximal_link', 'rf_distal_link', 'rf_connecting_link'],
    4: ['lf_slider_link', 'lf_slider_abpart_link', 'lf_proximal_link', 'lf_distal_link', 'lf_connecting_link'],
    5: ['th_root_link'],
}

# driving slider joint -> finger id.
SLIDER_TO_FINGER_ID = {
    'if_slider_link': 1,
    'mf_slider_link': 2,
    'rf_slider_link': 3,
    'lf_slider_link': 4,
    'th_slider_link': 0,
    'th_root_link': 5,
}


def resolve_group(finger_id, slider_value):
    """Return {joint_name: position} for a finger group given its slider value."""
    angles = HAND_FingerPosToAngle(finger_id, slider_value)
    names = JOINTS_NAME[finger_id]
    if finger_id == THUMB_ID:
        # [proximal, slider, connecting, distal]
        positions = [angles[0], slider_value, angles[1], angles[2]]
    elif finger_id == NUM_FINGERS:  # thumb root (independent)
        positions = [slider_value]
    else:
        # [slider, abpart, proximal, distal, connecting]
        positions = [slider_value] + list(angles)
    return dict(zip(names, positions))


class ROHandCouplingNode(Node):

    def __init__(self):
        super().__init__('rohand_coupling_node')
        self.prefix = self.declare_parameter('tf_prefix', 'rohand_').value
        self.input_topic = self.declare_parameter('input_topic', 'gui_joint_states').value
        self.output_topic = self.declare_parameter('output_topic', 'joint_states').value

        self.pub = self.create_publisher(JointState, self.output_topic, 10)
        self.create_subscription(JointState, self.input_topic, self._on_joint_states, 10)
        self.get_logger().info(
            f"ROHand coupling node up: '{self.input_topic}' -> '{self.output_topic}' "
            f"(prefix='{self.prefix}')"
        )

    def _on_joint_states(self, msg):
        # Start from everything the GUI sent (arm joints pass straight through).
        out = dict(zip(msg.name, msg.position))

        for driver_name, finger_id in SLIDER_TO_FINGER_ID.items():
            full_name = self.prefix + driver_name
            if full_name not in out:
                continue
            slider_value = float(out[full_name])
            try:
                group = resolve_group(finger_id, slider_value)
            except (ValueError, ZeroDivisionError) as exc:
                # Skip this update if the linkage math hits a domain limit; keep
                # the last consistent pose rather than breaking the model.
                self.get_logger().warn(f'linkage solve failed for {full_name}: {exc}')
                continue
            for joint_name, value in group.items():
                out[self.prefix + joint_name] = value

        result = JointState()
        result.header = msg.header
        if not result.header.stamp.sec and not result.header.stamp.nanosec:
            result.header.stamp = self.get_clock().now().to_msg()
        result.name = list(out.keys())
        result.position = [float(v) for v in out.values()]
        self.pub.publish(result)


def main(args=None):
    rclpy.init(args=args)
    node = ROHandCouplingNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
