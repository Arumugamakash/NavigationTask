import math
import json
import os
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import Quaternion


#  JSON memory file path
MEMORY_FILE = os.path.expanduser('~/robot_memory.json')


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.w = math.cos(yaw / 2.0)
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    return q

def load_memory() -> dict:
    """Load memory from JSON file. Returns {} if file missing/corrupt."""
    if not os.path.exists(MEMORY_FILE):
        return {}
    try:
        with open(MEMORY_FILE, 'r') as f:
            raw = json.load(f)
        # Convert lists-of-lists back to lists-of-tuples
        return {k: [tuple(p) for p in v] for k, v in raw.items()}
    except Exception as e:
        print(f"[WARN] Could not load memory file: {e}")
        return {}


def save_memory(memory: dict):
    """Save memory dict to JSON file."""
    try:
        with open(MEMORY_FILE, 'w') as f:
            json.dump(memory, f, indent=2)
    except Exception as e:
        print(f"[WARN] Could not save memory file: {e}")

class GoalSender(Node):

    def __init__(self):
        super().__init__('goal_sender')

        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.create_subscription(String,        '/objects',       self.objects_callback, 10)
        self.create_subscription(String,        '/semantic_goal', self.goal_callback,    10)
        self.create_subscription(Odometry,      '/odom',          self.odom_callback,    10)
        self.create_subscription(OccupancyGrid, '/map',           self.map_callback,     10)

        # ── Load persisted memory from JSON ───────────────────
        self.memory = load_memory()
        self.get_logger().info(
            f"Loaded memory from '{MEMORY_FILE}': "
            f"{sum(len(v) for v in self.memory.values())} poses across "
            f"{len(self.memory)} labels → {list(self.memory.keys())}"
        )

        self.map_data = None

        self.robot_x = 0.0
        self.robot_y = 0.0

        self.exploring           = False
        self.target              = None
        self.visited_frontiers   = []
        self.goal_in_progress    = False
        self.current_goal_handle = None

        self.safe_dist = 0.3

        self._explore_retry_count = 0
        self._max_explore_retries = 10

        self._explore_timer      = None
        self._post_cancel_timer  = None
        self._retry_timer        = None

        self.get_logger().info("GoalSender node started")

    def _find_memory_match(self, target: str):
        if not target:
            return None

        for key in self.memory:
            if key in target and self.memory[key]:
                return key

        return None

    def _store_object(self, label: str, x: float, y: float):
        if label not in self.memory:
            self.memory[label] = []

        # De-duplicate within 0.3 m
        if any(math.dist((x, y), p) < 0.3 for p in self.memory[label]):
            return   # already known — skip

        self.memory[label].append((x, y))
        save_memory(self.memory)
        self.get_logger().info(
            f"Memory: stored '{label}' @ ({x:.2f},{y:.2f})  "
            f"[total {len(self.memory[label])} pose(s)] -> saved to {MEMORY_FILE}")

    #  SUBSCRIBERS

    def odom_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

    def map_callback(self, msg):
        self.map_data = msg

    def objects_callback(self, msg: String):
        try:
            parts = msg.data.split(',')
            label = parts[0].strip().lower()
            x     = float(parts[1])
            y     = float(parts[2])
        except (ValueError, IndexError):
            self.get_logger().warn(f"Bad /objects msg: '{msg.data}'")
            return

        self._store_object(label, x, y)

        # Partial match during exploration
        if self.exploring and self.target and (label in self.target or self.target in label):
            self.get_logger().info(
                f"'{label}' spotted during exploration -> switching to object nav")
            self.exploring = False
            self.target    = label
            self._cancel_retry_timer()
            self._cancel_goal_then(lambda: self.navigate_to_object(label))

    def goal_callback(self, msg: String):
        target = msg.data.strip().lower()
        self.get_logger().info(f"New semantic goal: '{target}'")

        self.exploring            = False
        self.visited_frontiers    = []
        self._explore_retry_count = 0
        self.target               = target
        self._cancel_all_timers()

        matched_key = self._find_memory_match(target)

        if matched_key:
            self.get_logger().info(
                f"'{target}' matched '{matched_key}' in memory -> navigating directly")
            self.target = matched_key
            self._cancel_goal_then(lambda: self.navigate_to_object(matched_key))
        else:
            self.get_logger().info(f"'{target}' not in memory -> exploring")
            self.exploring = True
            self._cancel_goal_then(self._wait_for_map_then_explore)

    #  OBJECT NAVIGATION

    def navigate_to_object(self, label: str):
        if not self.memory.get(label):
            self.get_logger().warn(f"navigate_to_object: no memory for '{label}'")
            return

        # Closest stored pose to robot current position
        ox, oy = min(
            self.memory[label],
            key=lambda p: math.dist(p, (self.robot_x, self.robot_y))
        )

        gx, gy      = self._approach_point(ox, oy)
        face_yaw    = math.atan2(oy - gy, ox - gx)
        orientation = yaw_to_quaternion(face_yaw)

        self.get_logger().info(
            f"Navigate to '{label}': object=({ox:.2f},{oy:.2f})  "
            f"goal=({gx:.2f},{gy:.2f})  yaw={math.degrees(face_yaw):.1f} deg  "
            f"robot->goal={math.dist((gx,gy),(self.robot_x,self.robot_y)):.2f}m"
        )
        self.send_goal(gx, gy, orientation=orientation, explore=False)

    def _approach_point(self, ox: float, oy: float):
        dx   = self.robot_x - ox
        dy   = self.robot_y - oy
        dist = math.hypot(dx, dy)

        if dist < 0.01:
            dx, dy, dist = 1.0, 0.0, 1.0

        ux = dx / dist
        uy = dy / dist

        for step in range(11):
            offset = self.safe_dist + step * 0.1
            gx = ox + ux * offset
            gy = oy + uy * offset
            if self.is_map_free(gx, gy):
                if step > 0:
                    self.get_logger().info(
                        f"Approach offset adjusted to {offset:.1f} m (step {step})")
                return gx, gy

        self.get_logger().warn("No free approach cell; using raw safe_dist offset")
        return ox + ux * self.safe_dist, oy + uy * self.safe_dist
    
    def _world_to_cell(self, x: float, y: float):
        if self.map_data is None:
            return None
        res  = self.map_data.info.resolution
        orig = self.map_data.info.origin.position
        mx   = int((x - orig.x) / res)
        my   = int((y - orig.y) / res)
        if 0 <= mx < self.map_data.info.width and 0 <= my < self.map_data.info.height:
            return mx, my
        return None

    def is_map_free(self, x: float, y: float) -> bool:
        cell = self._world_to_cell(x, y)
        if cell is None:
            return False
        mx, my = cell
        return self.map_data.data[my * self.map_data.info.width + mx] == 0

    #  FRONTIER EXPLORATION
    def _wait_for_map_then_explore(self):
        if self.map_data is None:
            self.get_logger().warn("Map not yet received — retrying in 2 s")
            if self._explore_timer is None:
                self._explore_timer = self.create_timer(2.0, self._on_map_wait_timer)
            return
        self.get_logger().info("Map ready -> starting exploration")
        self.explore()

    def _on_map_wait_timer(self):
        if self._explore_timer is not None:
            self._explore_timer.cancel()
            self._explore_timer = None
        self._wait_for_map_then_explore()

    def explore(self):
        if not self.exploring:
            return
        if self.goal_in_progress:
            self.get_logger().info("Explore: goal in progress — skipping")
            return

        matched = self._find_memory_match(self.target)
        if matched:
            self.get_logger().info(f"'{matched}' in memory -> stopping exploration")
            self.exploring = False
            self.target    = matched
            self._cancel_retry_timer()
            self.navigate_to_object(matched)
            return

        frontiers = self.detect_frontiers()

        if not frontiers:
            self._explore_retry_count += 1
            if self._explore_retry_count <= self._max_explore_retries:
                self.get_logger().warn(
                    f"No frontiers — retrying "
                    f"{self._explore_retry_count}/{self._max_explore_retries} in 2 s")
                self._retry_timer = self.create_timer(2.0, self._on_retry_timer)
            else:
                self.get_logger().warn(
                    f"No frontiers after {self._max_explore_retries} retries — giving up")
                self.exploring            = False
                self._explore_retry_count = 0
            return

        self._explore_retry_count = 0

        goal = self.select_frontier(frontiers)
        if goal is None:
            self.get_logger().warn("No frontier selected")
            return

        self.get_logger().info(f"Frontier goal -> ({goal[0]:.2f},{goal[1]:.2f})")
        self.visited_frontiers.append(goal)
        self.send_goal(goal[0], goal[1], explore=True)

    def _on_retry_timer(self):
        self._cancel_retry_timer()
        self.explore()

    def _cancel_retry_timer(self):
        if self._retry_timer is not None:
            self._retry_timer.cancel()
            self._retry_timer = None

    def detect_frontiers(self):
        if self.map_data is None:
            return []

        data = np.array(self.map_data.data, dtype=np.int8).reshape(
            self.map_data.info.height, self.map_data.info.width)
        res  = self.map_data.info.resolution
        orig = self.map_data.info.origin.position

        free_n = int(np.sum(data == 0))
        unk_n  = int(np.sum(data == -1))
        occ_n  = int(np.sum(data > 0))
        self.get_logger().info(
            f"Map: free={free_n} unknown={unk_n} occupied={occ_n} | "
            f"robot=({self.robot_x:.2f},{self.robot_y:.2f})")

        frontiers = []
        for i in range(1, data.shape[0] - 1):
            for j in range(1, data.shape[1] - 1):
                if data[i, j] == 0 and -1 in data[i-1:i+2, j-1:j+2]:
                    wx = orig.x + j * res
                    wy = orig.y + i * res
                    if (math.dist((wx, wy), (self.robot_x, self.robot_y)) > 1.0
                            and self.is_map_free(wx, wy)):
                        frontiers.append((wx, wy))

        self.get_logger().info(f"Frontiers found: {len(frontiers)}")
        return frontiers

    def cluster_frontiers(self, frontiers, radius=0.6):
        used     = [False] * len(frontiers)
        clusters = []
        for i, f in enumerate(frontiers):
            if used[i]:
                continue
            grp     = [f]
            used[i] = True
            for j in range(i + 1, len(frontiers)):
                if not used[j] and math.dist(f, frontiers[j]) < radius:
                    grp.append(frontiers[j])
                    used[j] = True
            clusters.append((
                sum(p[0] for p in grp) / len(grp),
                sum(p[1] for p in grp) / len(grp),
            ))
        return clusters

    def is_visited(self, pt, thr=1.0):
        return any(math.dist(pt, v) < thr for v in self.visited_frontiers)

    def select_frontier(self, frontiers):
        clustered = self.cluster_frontiers(frontiers)
        unvisited = [f for f in clustered if not self.is_visited(f)]
        if not unvisited:
            self.get_logger().warn("All clusters visited — clearing history")
            self.visited_frontiers = []
            unvisited = clustered
        unvisited.sort(key=lambda p: math.dist(p, (self.robot_x, self.robot_y)))
        return unvisited[min(2, len(unvisited) - 1)]
    
    #  NAV2 INTERFACE
    def send_goal(self, x: float, y: float,
                  orientation: Quaternion = None, explore: bool = False):
        if not self.client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("NavigateToPose action server not available")
            self.goal_in_progress = False
            return

        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = "map"
        msg.pose.header.stamp    = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y

        if orientation is not None:
            msg.pose.pose.orientation = orientation
        else:
            msg.pose.pose.orientation.w = 1.0

        self.goal_in_progress = True
        self.client.send_goal_async(msg).add_done_callback(
            lambda f: self._on_goal_response(f, explore))

    def _on_goal_response(self, future, explore):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn("Goal REJECTED by Nav2")
            self.goal_in_progress    = False
            self.current_goal_handle = None
            if explore and self.exploring:
                self.explore()
            return
        self.current_goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f: self._on_goal_result(f, explore))

    def _on_goal_result(self, future, explore):
        self.goal_in_progress    = False
        self.current_goal_handle = None
        result = future.result()
        status = result.status if result else '?'
        self.get_logger().info(f"Goal finished — status={status}")
        if explore and self.exploring:
            self.explore()

    def _cancel_goal_then(self, callback):
        if self.current_goal_handle is not None:
            self.get_logger().info("Cancelling active Nav2 goal ...")
            handle = self.current_goal_handle
            self.current_goal_handle = None
            self.goal_in_progress    = False
            handle.cancel_goal_async().add_done_callback(
                lambda f: self._after_cancel(f, callback))
        else:
            self.goal_in_progress = False
            callback()

    def _after_cancel(self, _future, callback):
        self.get_logger().info("Cancel acknowledged -> waiting 0.5 s for Nav2 to stop")
        self._post_cancel_timer = self.create_timer(
            0.5, lambda: self._fire_post_cancel(callback))

    def _fire_post_cancel(self, callback):
        if self._post_cancel_timer is not None:
            self._post_cancel_timer.cancel()
            self._post_cancel_timer = None
        self.get_logger().info("Post-cancel wait done -> running callback")
        callback()

    def _cancel_all_timers(self):
        if self._explore_timer is not None:
            self._explore_timer.cancel()
            self._explore_timer = None
        if self._post_cancel_timer is not None:
            self._post_cancel_timer.cancel()
            self._post_cancel_timer = None
        self._cancel_retry_timer()


def main():
    rclpy.init()
    node = GoalSender()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()