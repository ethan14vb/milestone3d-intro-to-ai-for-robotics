"""Simulation only: publish /ir_intensity as the real Create 3 does, one IrIntensityVector with all seven readings
named ir_intensity_side_left ... ir_intensity_right.

The packaged irobot_create_gz simulator (Jazzy) publishes /ir_intensity with a single unnamed reading per message,
and its per-sensor topics are mislabeled. This node reads the bridged ray scans (/_internal/ir_intensity_*/scan,
range 0.025-0.2 m) and converts the range r to an intensity with the simulator's own model
I = 3500 exp(-r / 0.0365), with 3 % noise and the no-return floor 15 of the real sensor."""
import math
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from irobot_create_msgs.msg import IrIntensity, IrIntensityVector

NAMES = ['side_left', 'left', 'front_left', 'front_center_left', 'front_center_right', 'front_right', 'right']
I0, SCALE, FLOOR = 3500.0, 0.0365, 15


class IrVector(Node):
    def __init__(self):
        super().__init__('ir_vector_sim')
        self.rng = random.Random(3)
        self.range = {k: math.inf for k in NAMES}
        for k in NAMES:
            self.create_subscription(LaserScan, f'/_internal/ir_intensity_{k}/scan',
                                     lambda m, k=k: self.on_scan(k, m), qos_profile_sensor_data)
        self.pub = self.create_publisher(IrIntensityVector, '/ir_intensity', qos_profile_sensor_data)
        self.create_timer(1 / 62.0, self.tick)

    def on_scan(self, k, m):
        r = [v for v in m.ranges if math.isfinite(v)]
        self.range[k] = min(r) if r else math.inf

    def tick(self):
        out = IrIntensityVector()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        for k in NAMES:
            r = IrIntensity()
            r.header.stamp = out.header.stamp
            r.header.frame_id = f'ir_intensity_{k}'
            i = I0 * math.exp(-self.range[k] / SCALE) if math.isfinite(self.range[k]) else 0.0
            r.value = max(FLOOR, int(i * (1 + 0.03 * self.rng.gauss(0, 1))))
            out.readings.append(r)
        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(IrVector())


if __name__ == '__main__':
    main()
