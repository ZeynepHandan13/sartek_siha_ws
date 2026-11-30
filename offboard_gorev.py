import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sartek_msgs.msg import MissionCommand, TelemetryStatus


class OffboardGorevNode(Node):
    def __init__(self):
        super().__init__("av11_offboard_node")
        self.cmd_pub = self.create_publisher(MissionCommand, "/gorev/mission_command", 10)
        self.veh_pub = self.create_publisher(String, "/gorev/vehicle_command", 10)
        self.telemetry_sub = self.create_subscription(
            TelemetryStatus, "/gorev/telemetry_status", self.telemetry_callback, 10
        )

        # Farkli irtifalarda 6 adet waypoint (x, y, z - metre cinsinden)
        self.waypoints = [
            (150.0, 100.0, 60.0),
            (300.0, 250.0, 80.0),
            (250.0, 450.0, 100.0),
            (0.0,   450.0, 90.0),
            (-150.0, 250.0, 75.0),
            (-50.0, 100.0, 65.0),
        ]

        self.current_wp_idx = 0
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pos_z = 0.0
        self.telemetry_geldi = False

        self.sayac = 0
        self.offboard_istendi = False
        self.rtl_gonderildi = False

        self.timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info("AV-11 6 Waypoint + RTL Offboard Gorev Dugumu baslatildi.")

    def telemetry_callback(self, msg):
        for attr_x, attr_y, attr_z in [
            ("pos_x", "pos_y", "pos_z"),
            ("x", "y", "z"),
            ("local_x", "local_y", "local_z"),
        ]:
            if hasattr(msg, attr_x):
                self.pos_x = getattr(msg, attr_x)
                self.pos_y = getattr(msg, attr_y)
                self.pos_z = getattr(msg, attr_z)
                self.telemetry_geldi = True
                break

    def timer_callback(self):
        if self.rtl_gonderildi:
            return

        # 1. Tum waypointler tamamlandiysa RTL komutu gonder ve Home'a don
        if self.current_wp_idx >= len(self.waypoints):
            rtl_msg = String()
            rtl_msg.data = "RTL"
            self.veh_pub.publish(rtl_msg)
            self.rtl_gonderildi = True
            self.get_logger().info("Tum 6 waypoint tamamlandi! RTL (Home'a donus) komutu gonderildi.")
            return

        tx, ty, tz = self.waypoints[self.current_wp_idx]

        # Hedefe yaklasma kontrolu (35m yatay yaricap icindeyse sonraki waypoint'e gec)
        if self.telemetry_geldi:
            dist = math.sqrt((tx - self.pos_x) ** 2 + (ty - self.pos_y) ** 2)
            if dist < 35.0:
                self.get_logger().info(
                    f"Waypoint {self.current_wp_idx + 1}/{len(self.waypoints)} ({tx}, {ty}, {tz}) tamamlandi!"
                )
                self.current_wp_idx += 1
                return
        else:
            # Telemetri gelmezse zaman bazli yedek gecis
            if self.sayac > 20 and (self.sayac - 20) % 150 == 0:
                self.get_logger().info(
                    f"Waypoint {self.current_wp_idx + 1}/{len(self.waypoints)} ({tx}, {ty}, {tz}) geciliyor."
                )
                self.current_wp_idx += 1
                return

        # 2. Aktif waypoint icin GOTO komutu yayinla
        cmd = MissionCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.command_type = "GOTO"
        cmd.target_x = tx
        cmd.target_y = ty
        cmd.target_z = tz
        cmd.speed = 20.0
        cmd.state_name = f"AV11_WP_{self.current_wp_idx + 1}"
        cmd.is_dynamic_target = False
        cmd.commander_id = "av11_offboard_node"
        self.cmd_pub.publish(cmd)

        # 3. 2 saniye sonra OFFBOARD moduna gecis iste
        if self.sayac == 20 and not self.offboard_istendi:
            mode_msg = String()
            mode_msg.data = "OFFBOARD"
            self.veh_pub.publish(mode_msg)
            self.offboard_istendi = True
            self.get_logger().info("OFFBOARD modu komutu gonderildi.")

        self.sayac += 1


def main(args=None):
    rclpy.init(args=args)
    node = OffboardGorevNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()