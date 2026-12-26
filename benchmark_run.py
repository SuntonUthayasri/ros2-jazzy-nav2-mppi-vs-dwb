import csv
import json
import math
import pathlib
import sys
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose

label = sys.argv[1] if len(sys.argv) > 1 else "RUN"
ws = pathlib.Path.home() / "nav2_mppi_ws"
meta = json.loads((ws / "maps" / "maze_meta.json").read_text())
gx, gy, gyaw = meta["goal"]["x"], meta["goal"]["y"], meta["goal"]["yaw"]

class Bench(Node):
    def __init__(self):
        super().__init__("nav2_bench")
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.sub = self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 50)
        self.last_wz = None
        self.sum_dwz = 0.0
        self.vx_list = []
        self.nav_time = 0.0
        self.recoveries = 0

    def on_cmd(self, msg):
        self.vx_list.append(msg.linear.x)
        if self.last_wz is not None:
            self.sum_dwz += abs(msg.angular.z - self.last_wz)
        self.last_wz = msg.angular.z

    def on_fb(self, fb_msg):
        fb = fb_msg.feedback
        self.nav_time = fb.navigation_time.sec + fb.navigation_time.nanosec * 1e-9
        self.recoveries = fb.number_of_recoveries

rclpy.init()
node = Bench()
if not node.client.wait_for_server(timeout_sec=10.0):
    print("ERROR: navigate_to_pose action server not ready. Wait until Navigation: active.")
    sys.exit(1)

goal = NavigateToPose.Goal()
goal.pose.header.frame_id = "map"
goal.pose.header.stamp = node.get_clock().now().to_msg()
goal.pose.pose.position.x = float(gx)
goal.pose.pose.position.y = float(gy)
goal.pose.pose.orientation.z = math.sin(gyaw / 2.0)
goal.pose.pose.orientation.w = math.cos(gyaw / 2.0)

print(f"[{label}] Sending goal ({gx}, {gy})...")
send_fut = node.client.send_goal_async(goal, feedback_callback=node.on_fb)
rclpy.spin_until_future_complete(node, send_fut)
gh = send_fut.result()
if not gh.accepted:
    print(f"[{label}] Goal REJECTED by server.")
    sys.exit(1)

res_fut = gh.get_result_async()
rclpy.spin_until_future_complete(node, res_fut)
status = res_fut.result().status
ok = (status == GoalStatus.STATUS_SUCCEEDED)
avg_vx = sum(node.vx_list) / len(node.vx_list) if node.vx_list else 0.0
jerk = node.sum_dwz / node.nav_time if node.nav_time > 0 else 0.0

row = [label, "YES" if ok else f"NO({status})", round(node.nav_time, 2),
       node.recoveries, round(avg_vx, 3), round(jerk, 3), len(node.vx_list)]

csv_path = ws / "results" / "comparison.csv"
write_hdr = not csv_path.exists()
with csv_path.open("a", newline="") as f:
    w = csv.writer(f)
    if write_hdr:
        w.writerow(["controller", "reached", "time_s", "recoveries", "avg_vx_mps", "wz_jitter_per_s", "cmd_msgs"])
    w.writerow(row)

print(f"\n[{label}] DONE -> reached={row[1]} | time={row[2]}s | recoveries={row[3]} | "
      f"avg_vx={row[4]} m/s | wz_jitter={row[5]}/s | cmd_msgs={row[6]}")
print(f"Saved to {csv_path}")
node.destroy_node()
rclpy.shutdown()
