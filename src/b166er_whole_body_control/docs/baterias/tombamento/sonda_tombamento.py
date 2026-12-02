#!/usr/bin/env python3
"""Sonda da bateria de tombamento (2026-12-01).

Grava a 20 Hz, num CSV, o que decide se a chave emperrada tomba o robô:

  t            tempo de simulação (s)
  estado       último /b166er/mission_status (só o nome do estado)
  tilt_gz      inclinação REAL do chassi, pela pose do modelo no Gazebo (rad)
  tilt_imu     inclinação pela IMU (/imu/data), onde quer que ela esteja (rad)
  tilt_mon     o que o tilt_monitor publicou em /b166er/tilt (rad)
  warn, crit   /b166er/tilt_warning e /b166er/tilt_critical (0/1)
  lamina       ângulo da lâmina da chave (rad), pelo Gazebo
  lingueta     curso da lingueta (m), pelo Gazebo
  vx_cmd       /cmd_vel linear.x pedido à base (m/s)
  vx_real      velocidade real da base no frame do robô (m/s), pelo Gazebo
  j4_esf       esforço do J4 no /joint_states (N·m), o punho que cede
  wz_cmd       /cmd_vel angular.z (rad/s)
  yaw_gz       rumo real da base pelo Gazebo (rad)
  yaw_est      rumo da base no /b166er/robot_state (o que a missão usa) (rad)
  pos_err      distância entre a posição da base no robot_state e a real (m)

tilt = sqrt(roll^2 + pitch^2), a mesma conta do tilt_monitor.

Uso: sonda_tombamento.py saida.csv   (roda até receber SIGINT)
"""

import csv
import math
import sys

import rospy
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import GetJointProperties
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Float64, String
from tf.transformations import euler_from_quaternion

from b166er_whole_body_control.msg import RobotState

ROBO = 'b166er'


def tilt_de(q):
    r, p, _ = euler_from_quaternion([q.x, q.y, q.z, q.w])
    return math.hypot(r, p)


class Sonda:
    def __init__(self, caminho):
        self.v = dict(estado='', tilt_gz=float('nan'), tilt_imu=float('nan'),
                      tilt_mon=float('nan'), warn=0, crit=0,
                      lamina=float('nan'), lingueta=float('nan'),
                      vx_cmd=0.0, vx_real=float('nan'), j4_esf=float('nan'),
                      wz_cmd=0.0, yaw_gz=float('nan'), yaw_est=float('nan'),
                      pos_err=float('nan'))
        self.xy_gz = None
        self.f = open(caminho, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t'] + list(self.v.keys()))
        rospy.Subscriber('/gazebo/model_states', ModelStates, self.cb_modelo, queue_size=1)
        rospy.Subscriber('/imu/data', Imu, self.cb_imu, queue_size=5)
        rospy.Subscriber('/b166er/tilt', Float64, lambda m: self.v.update(tilt_mon=m.data))
        rospy.Subscriber('/b166er/tilt_warning', Bool, lambda m: self.v.update(warn=int(m.data)))
        rospy.Subscriber('/b166er/tilt_critical', Bool, lambda m: self.v.update(crit=int(m.data)))
        rospy.Subscriber('/b166er/mission_status', String, self.cb_status)
        rospy.Subscriber('/cmd_vel', Twist, self.cb_cmd)
        rospy.Subscriber('/joint_states', JointState, self.cb_js, queue_size=1)
        rospy.Subscriber('/b166er/robot_state', RobotState, self.cb_est, queue_size=1)
        rospy.wait_for_service('/gazebo/get_joint_properties', timeout=30)
        self.junta = rospy.ServiceProxy('/gazebo/get_joint_properties', GetJointProperties)
        self.n = 0

    def cb_modelo(self, m):
        if ROBO not in m.name:
            return
        i = m.name.index(ROBO)
        q = m.pose[i].orientation
        self.v['tilt_gz'] = tilt_de(q)
        _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.v['yaw_gz'] = yaw
        self.xy_gz = (m.pose[i].position.x, m.pose[i].position.y)
        t = m.twist[i].linear
        self.v['vx_real'] = t.x * math.cos(yaw) + t.y * math.sin(yaw)

    def cb_imu(self, m):
        self.v['tilt_imu'] = tilt_de(m.orientation)

    def cb_status(self, m):
        # O status é "run=..|estado=X|fase=Y|..."; guarda estado/fase.
        campos = dict(kv.split('=', 1) for kv in m.data.split('|') if '=' in kv)
        e = campos.get('estado', '')
        if campos.get('fase'):
            e += '/' + campos['fase']
        self.v['estado'] = e[:32]

    def cb_cmd(self, m):
        self.v['vx_cmd'] = m.linear.x
        self.v['wz_cmd'] = m.angular.z

    def cb_est(self, m):
        o = m.base_odom.pose.pose.orientation
        self.v['yaw_est'] = euler_from_quaternion([o.x, o.y, o.z, o.w])[2]
        if self.xy_gz is not None:
            q = m.base_odom.pose.pose.position
            self.v['pos_err'] = math.hypot(q.x - self.xy_gz[0], q.y - self.xy_gz[1])

    def cb_js(self, m):
        if 'J4' in m.name and m.effort:
            self.v['j4_esf'] = m.effort[m.name.index('J4')]

    def amostra(self, _evt):
        # Juntas da chave a 5 Hz (serviço é caro); o resto a 20 Hz.
        if self.n % 4 == 0:
            for nome, chave in (('chave_seccionadora_fixture::chave_blade_joint', 'lamina'),
                                ('chave_seccionadora_fixture::chave_lingueta_joint', 'lingueta')):
                try:
                    r = self.junta(nome)
                    if r.success and r.position:
                        self.v[chave] = r.position[0]
                except rospy.ServiceException:
                    pass
        self.n += 1
        self.w.writerow(['%.3f' % rospy.get_time()] +
                        [('%.5f' % x) if isinstance(x, float) else x for x in self.v.values()])
        if self.n % 40 == 0:
            self.f.flush()


def main():
    rospy.init_node('sonda_tombamento', anonymous=True)
    s = Sonda(sys.argv[1])
    rospy.Timer(rospy.Duration(0.05), s.amostra)
    rospy.on_shutdown(s.f.close)
    rospy.spin()


if __name__ == '__main__':
    main()
