#!/usr/bin/env python3

import rospy
import math
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

class EvitaColision:

    def __init__(self):
        rospy.init_node('EvitaColision')

        self.sub_scan = rospy.Subscriber('/scan', LaserScan, self.scan_callback)
        self.pub_cmd = rospy.Publisher('/cmd_vel', Twist, queue_size=10)

        self.safe_distance = 0.7
        self.linear_speed = 0.14
        self.angular_speed = 0.6

        self.vel = Twist()

        # Estados
        self.estado = "AVANZAR"

        rospy.loginfo("Evitar Colision con rodeo iniciado")

    def limpiar_datos(self, data):
        return [x for x in data if not (math.isinf(x) or math.isnan(x))]

    def scan_callback(self, msg):
        ranges = msg.ranges
        n = len(ranges)
        ventana = 20

        # frente en índice 0
        front = ranges[0:ventana] + ranges[-ventana:]
        left = ranges[ventana:3*ventana]
        right = ranges[-3*ventana:-ventana]

        front = self.limpiar_datos(front)
        left = self.limpiar_datos(left)
        right = self.limpiar_datos(right)

        min_front = min(front) if front else float('inf')
        min_left = min(left) if left else float('inf')
        min_right = min(right) if right else float('inf')

        rospy.loginfo(f"Estado: {self.estado} | F:{min_front:.2f} L:{min_left:.2f} R:{min_right:.2f}")

        # =========================
        # ESTADO AVANZAR
        # =========================
        if self.estado == "AVANZAR":
            if min_front < self.safe_distance:
                rospy.logwarn("Obstáculo detectado → EVITAR")
                self.estado = "EVITAR"
            else:
                self.vel.linear.x = self.linear_speed
                self.vel.angular.z = 0.0

        # =========================
        # ESTADO EVITAR (giro inicial)
        # =========================
        elif self.estado == "EVITAR":
            self.vel.linear.x = 0.0

            if min_left > min_right:
                self.vel.angular.z = self.angular_speed
                self.lado_seguir = "IZQUIERDA"
            else:
                self.vel.angular.z = -self.angular_speed
                self.lado_seguir = "DERECHA"

            rospy.loginfo(f"Iniciando rodeo por {self.lado_seguir}")
            self.estado = "RODEAR"

        # =========================
        # ESTADO RODEAR (seguir borde)
        # =========================
        elif self.estado == "RODEAR":

            self.vel.linear.x = 0.1

            if self.lado_seguir == "IZQUIERDA":
                # mantener distancia al obstáculo
                if min_left < self.safe_distance:
                    self.vel.angular.z = -0.3  # alejarse
                else:
                    self.vel.angular.z = 0.3   # acercarse

            else:  # DERECHA
                if min_right < self.safe_distance:
                    self.vel.angular.z = 0.3
                else:
                    self.vel.angular.z = -0.3

            # salir del rodeo
            if min_front > self.safe_distance * 1.5:
                rospy.loginfo("Camino libre → AVANZAR")
                self.estado = "AVANZAR"

        self.pub_cmd.publish(self.vel)


if __name__ == '__main__':
    try:
        EvitaColision()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
