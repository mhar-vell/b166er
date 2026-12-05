#!/usr/bin/env python3
"""
gazebo_sensor_sim — ponte de sensores para validação no Gazebo.

Substitui hardware real por dados sintéticos derivados do simulador:

  • /joint_states (Gazebo) → FK do braço → /t265/odom/sample (Odometry)
  • /gazebo/model_states[b166er] → /pioneer/pose (Odometry)
                                 → TF world_frame→base_link

Permite rodar o stack completo (state_estimator + fuzzy_wb_controller)
sem modificar nenhum nó de controle: apenas os tópicos de fonte mudam.

A TF world_frame→base_link existe só para visualização em RViz (a
posição real do Pioneer no Gazebo). O state_estimator NÃO depende dela —
ele calcula tudo por matrizes a partir de /pioneer/pose e /t265/odom/sample
diretamente, sem lookup de TF.

Atenção: /joint_states do Gazebo pode conter as juntas de rodas do Pioneer
além das juntas do braço (J1-J5). Este nó filtra pelo nome.
"""

import rospy
import math
import numpy as np
import tf2_ros
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Quaternion, TransformStamped
from gazebo_msgs.msg import ModelStates
from tf.transformations import quaternion_from_matrix

from b166er_whole_body_control.kinematics import (
    JOINT_NAMES, T_BASELINK_ARM, fk_arm,
)


def _matrix_to_odometry(T, frame_id, child_frame_id, stamp):
    """4×4 homogeneous matrix → nav_msgs/Odometry."""
    msg = Odometry()
    msg.header.stamp    = stamp
    msg.header.frame_id = frame_id
    msg.child_frame_id  = child_frame_id

    msg.pose.pose.position.x = T[0, 3]
    msg.pose.pose.position.y = T[1, 3]
    msg.pose.pose.position.z = T[2, 3]

    # quaternion a partir da sub-matriz de rotação
    q = quaternion_from_matrix(T)          # [x, y, z, w]
    msg.pose.pose.orientation = Quaternion(*q)
    return msg


class GazeboSensorSim:

    def __init__(self):
        rospy.init_node('gazebo_sensor_sim')

        self._world_frame = rospy.get_param('~world_frame', 'odom')

        # Publicadores
        self._pub_t265   = rospy.Publisher('/t265/odom/sample',
                                           Odometry, queue_size=5)
        self._pub_pioneer = rospy.Publisher('/pioneer/pose',
                                            Odometry, queue_size=5)

        # Subscritores
        rospy.Subscriber('/joint_states', JointState,
                         self._cb_joints, queue_size=5)
        rospy.Subscriber('/gazebo/model_states', ModelStates,
                         self._cb_model_states, queue_size=5)

        # Estado da base (do Gazebo) para montar T_world_base
        self._base_odom = None
        # T265 COM ORIGEM PRÓPRIA (05 Dez 2026, RELATORIO67): a T265 real nasce
        # na pose em que liga (no punho), gravidade alinhada, rumo arbitrário;
        # aqui ela nascia no referencial do mundo, o mesmo da base, e escondia
        # que o estimador supõe os dois iguais (RELATORIO65). Com true, publica
        # relativo à primeira pose da câmera (só posição + rumo).
        self._t265_origem_propria = bool(rospy.get_param('~t265_origem_propria', False))
        self._T0_inv = None
        self._model_name = 'b166er'
        self._tf_broadcaster = tf2_ros.TransformBroadcaster()

        rospy.loginfo('[gazebo_sensor_sim] pronto')

    # ------------------------------------------------------------------
    def _cb_model_states(self, msg):
        """Extrai pose do modelo b166er de /gazebo/model_states → /pioneer/pose."""
        try:
            idx = msg.name.index(self._model_name)
        except ValueError:
            return   # modelo ainda não spawnou

        pose  = msg.pose[idx]
        twist = msg.twist[idx]

        odom = Odometry()
        odom.header.stamp    = rospy.Time.now()
        odom.header.frame_id = self._world_frame
        odom.child_frame_id  = 'base_link'
        odom.pose.pose       = pose
        odom.twist.twist     = twist

        self._base_odom = odom
        self._pub_pioneer.publish(odom)

        # TF só para visualização (RViz) — o state_estimator não usa isto.
        t = TransformStamped()
        t.header.stamp    = odom.header.stamp
        t.header.frame_id = self._world_frame
        t.child_frame_id  = 'base_link'
        t.transform.translation.x = pose.position.x
        t.transform.translation.y = pose.position.y
        t.transform.translation.z = pose.position.z
        t.transform.rotation      = pose.orientation
        self._tf_broadcaster.sendTransform(t)

    def _cb_joints(self, msg):
        """Computa FK do braço e publica pose do T265 como Odometry."""
        # extrai apenas J1-J5 pelo nome
        name_to_pos = dict(zip(msg.name, msg.position))
        if not all(n in name_to_pos for n in JOINT_NAMES):
            return          # juntas do braço ainda não chegaram

        q = np.array([name_to_pos[n] for n in JOINT_NAMES])

        # FK: Base → t265_link (frame montado no EE)
        T_arm_t265 = fk_arm(q)           # em frame da base do braço

        if self._base_odom is not None:
            # calcula T_world_arm_base a partir do odom da base
            p = self._base_odom.pose.pose.position
            o = self._base_odom.pose.pose.orientation
            from tf.transformations import quaternion_matrix
            T_wb = quaternion_matrix([o.x, o.y, o.z, o.w])
            T_wb[:3, 3] = [p.x, p.y, p.z]
            T_world_arm_base = T_wb @ T_BASELINK_ARM
        else:
            # base ainda desconhecida → assume identidade
            T_world_arm_base = T_BASELINK_ARM.copy()

        T_world_t265 = T_world_arm_base @ T_arm_t265

        if self._t265_origem_propria:
            if self._T0_inv is None and self._base_odom is not None:
                yaw0 = math.atan2(T_world_t265[1, 0], T_world_t265[0, 0])
                T0 = np.eye(4)
                T0[0, 0], T0[0, 1], T0[1, 0], T0[1, 1] = math.cos(yaw0), -math.sin(yaw0), math.sin(yaw0), math.cos(yaw0)
                T0[:3, 3] = T_world_t265[:3, 3]
                self._T0_inv = np.linalg.inv(T0)
                rospy.loginfo('[gazebo_sensor_sim] T265 com origem própria: nasceu em (%.3f, %.3f, %.3f), rumo %.1f°',
                              T0[0, 3], T0[1, 3], T0[2, 3], math.degrees(yaw0))
            if self._T0_inv is None:
                return
            T_world_t265 = self._T0_inv @ T_world_t265
        odom_t265 = _matrix_to_odometry(
            T_world_t265,
            frame_id=self._world_frame,
            child_frame_id='t265_pose_frame',
            stamp=msg.header.stamp,
        )
        self._pub_t265.publish(odom_t265)


if __name__ == '__main__':
    try:
        GazeboSensorSim()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
