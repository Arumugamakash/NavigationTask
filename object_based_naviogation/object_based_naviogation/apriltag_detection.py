import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
import tf2_ros
import tf2_geometry_msgs
from rclpy.duration import Duration
from rclpy.time import Time

import cv2
from pupil_apriltags import Detector


class AprilTagMapperNode(Node):

    def __init__(self):
        super().__init__('apriltag_mapper_node')

        self.subscription = self.create_subscription(
            Image,
            '/front_camera/image',
            self.image_callback,
            10
        )
        self.publisher = self.create_publisher(String, '/objects', 10)

        self.bridge   = CvBridge()
        self.detector = Detector(
            families='tag36h11',
            nthreads=4,
            quad_decimate=1.0,
            quad_sigma=0.0,
            refine_edges=1,
        )

        # Camera intrinsics
        self.fx = 600.12
        self.fy = 601.34
        self.cx = 319.87
        self.cy = 241.20

        self.tag_size = 0.16

        # ← FIXED: all values are already lowercase — consistent with goal_sender
        self.marker_map = {
            0: "crate",
            1: "box",
            2: "pallet",
            3: "box",
            4: "bucket",
            5: "bench",
        }

        self.tf_buffer   = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self._last_pub: dict[int, float] = {}
        self._pub_interval = 0.5

        self.get_logger().info("AprilTag Mapper Node started")

    def image_callback(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray  = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        detections = self.detector.detect(
            gray,
            estimate_tag_pose=True,
            camera_params=(self.fx, self.fy, self.cx, self.cy),
            tag_size=self.tag_size,
        )

        for det in detections:
            tag_id = det.tag_id
            pose_t = det.pose_t

            cam_x = float(pose_t[0][0])
            cam_y = float(pose_t[1][0])
            cam_z = float(pose_t[2][0])

            # ← FIXED: .lower() ensures published label is always lowercase
            obj_label = self.marker_map.get(tag_id, f"tag_{tag_id}").lower()

            pose_cam = PoseStamped()
            pose_cam.header.frame_id = "front_camera_optical_link"
            pose_cam.header.stamp    = Time().to_msg()

            # Raw optical-frame values — TF handles rotation automatically
            pose_cam.pose.position.x    = cam_x
            pose_cam.pose.position.y    = cam_y
            pose_cam.pose.position.z    = cam_z
            pose_cam.pose.orientation.w = 1.0

            try:
                pose_map = self.tf_buffer.transform(
                    pose_cam,
                    "map",
                    timeout=Duration(seconds=0.1),
                )
            except tf2_ros.LookupException as exc:
                self.get_logger().warn(
                    f"TF lookup failed: {exc}",
                    throttle_duration_sec=2.0,
                )
                continue
            except tf2_ros.ExtrapolationException as exc:
                self.get_logger().warn(
                    f"TF extrapolation failed: {exc}",
                    throttle_duration_sec=2.0,
                )
                continue
            except Exception as exc:
                self.get_logger().warn(
                    f"TF transform failed: {exc}",
                    throttle_duration_sec=2.0,
                )
                continue

            map_x = pose_map.pose.position.x
            map_y = pose_map.pose.position.y

            # Rate limiting per tag
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self._last_pub.get(tag_id, 0.0) < self._pub_interval:
                continue
            self._last_pub[tag_id] = now

            out      = String()
            out.data = f"{obj_label},{map_x:.4f},{map_y:.4f}"
            self.publisher.publish(out)

            self.get_logger().info(
                f"[ID:{tag_id}] {obj_label} → map ({map_x:.2f}, {map_y:.2f}) "
                f"| cam depth={cam_z:.2f} m"
            )


def main():
    rclpy.init()
    node = AprilTagMapperNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()