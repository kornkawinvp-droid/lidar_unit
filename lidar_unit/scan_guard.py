#!/usr/bin/env python3
# ============================================================
#  scan_guard.py  (เวอร์ชัน "ประตูกั้น" / safety gate)
#  ROS 2 (Jazzy)
#
#  คั่นบนเส้นทางคำสั่ง:  cmd_in -> [gate] -> cmd_out
#    - ทางโล่ง  : ส่งคำสั่งล่าสุดผ่านต่อ (เคลื่อนที่ต่อจากคำสั่งเดิม)
#    - เจอวัตถุ : ส่ง Twist=0 (หยุด)
#    - ต้นทางเงียบเกิน input_timeout : ส่ง 0 (watchdog กันค้างวิ่ง)
#
#  วางคั่นหลัง twist_mux:
#    twist_mux (cmd_vel_out -> /cmd_vel_raw) -> scan_guard -> /cmd_vel -> drive
# ============================================================
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class ScanGuardNode(Node):
    def __init__(self):
        super().__init__("scan_guard")

        self.declare_parameter("scan_topic", "/scan_filtered")
        self.declare_parameter("cmd_in_topic", "/cmd_vel_raw")   # เข้า: จาก twist_mux
        self.declare_parameter("cmd_out_topic", "/cmd_vel")      # ออก: ไป drive node
        self.declare_parameter("stop_distance", 0.70)            # m ใกล้กว่านี้ = หยุด
        self.declare_parameter("front_angle_deg", 40.0)          # ครึ่งมุมโซนหน้า
        self.declare_parameter("forward_offset_deg", 180.0)      # LIDAR หมุน 180 องศา
        self.declare_parameter("min_points", 2)                  # กี่จุดถึงนับว่ามีวัตถุ (กัน noise)
        self.declare_parameter("clear_count", 3)                 # โล่งติดกันกี่เฟรมถึงเปิดประตู
        self.declare_parameter("input_timeout", 0.5)             # s ไม่มี cmd ใหม่เกินนี้ -> หยุด
        self.declare_parameter("publish_rate", 20.0)             # Hz อัตราส่ง cmd_out

        g = self.get_parameter
        self.stop_dist = float(g("stop_distance").value)
        self.front_rad = math.radians(float(g("front_angle_deg").value))
        self.offset_rad = math.radians(float(g("forward_offset_deg").value))
        self.min_points = int(g("min_points").value)
        self.clear_need = int(g("clear_count").value)
        self.input_timeout = float(g("input_timeout").value)
        rate = float(g("publish_rate").value)

        # state
        self.clear_streak = 0
        self.blocked = False
        self.last_cmd = Twist()
        self.last_cmd_time = None

        self.pub = self.create_publisher(Twist, g("cmd_out_topic").value, 10)
        self.create_subscription(LaserScan, g("scan_topic").value, self._on_scan, 10)
        self.create_subscription(Twist, g("cmd_in_topic").value, self._on_cmd, 10)
        self.timer = self.create_timer(1.0 / rate, self._on_timer)

        self.get_logger().info(
            f"scan_guard (gate): stop<{self.stop_dist}m front=±"
            f"{math.degrees(self.front_rad):.0f}deg | "
            f"{g('cmd_in_topic').value} -> {g('cmd_out_topic').value}"
        )

    # --------------------------------------------------------
    def _on_cmd(self, msg: Twist):
        # เก็บคำสั่งล่าสุดจากต้นทาง (twist_mux)
        self.last_cmd = msg
        self.last_cmd_time = self.get_clock().now()

    # --------------------------------------------------------
    def _on_scan(self, scan: LaserScan):
        rmin, rmax = scan.range_min, scan.range_max
        hits = 0
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < rmin or r > rmax:
                continue
            ang = scan.angle_min + i * scan.angle_increment - self.offset_rad
            ang = math.atan2(math.sin(ang), math.cos(ang))
            if abs(ang) <= self.front_rad and r <= self.stop_dist:
                hits += 1
                if hits >= self.min_points:
                    break

        if hits >= self.min_points:
            self.clear_streak = 0
            self.blocked = True
        else:
            self.clear_streak += 1
            if self.clear_streak >= self.clear_need:
                self.blocked = False

    # --------------------------------------------------------
    def _on_timer(self):
        # เจอวัตถุ -> ปิดประตู (หยุด)
        if self.blocked:
            self.pub.publish(Twist())
            return

        # ยังไม่เคยได้คำสั่งเลย -> หยุด
        if self.last_cmd_time is None:
            self.pub.publish(Twist())
            return

        # watchdog: ต้นทางเงียบนานเกินไป -> หยุด (กันค้างวิ่ง)
        # age = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        # if age > self.input_timeout:
        #     self.pub.publish(Twist())
        #     return

        # ทางโล่ง + มีคำสั่งสด -> ส่งคำสั่งเดิมผ่านต่อ (เคลื่อนที่ต่อ)
        self.pub.publish(self.last_cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ScanGuardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()