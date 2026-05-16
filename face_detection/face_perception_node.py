#!/usr/bin/env python3
# encoding:utf-8
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from ai_msgs.msg import PerceptionTargets
from geometry_msgs.msg import Point32
from rclpy.node import Node


class FacePerceptionNode(Node):
    def __init__(self):
        super().__init__('face_perception_node')

        self.yolo_sub = self.create_subscription(
            PerceptionTargets,
            '/hobot_face_landmarks_detection',
            self.yolo_callback,
            10,
        )
        self.target_pub = self.create_publisher(Point32, 'target_info', 10)

        self.kf = cv2.KalmanFilter(4, 2)
        self.kf.transitionMatrix = np.array(
            [
                [1, 0, 1, 0],
                [0, 1, 0, 1],
                [0, 0, 1, 0],
                [0, 0, 0, 1],
            ],
            np.float32,
        )
        self.kf.measurementMatrix = np.array(
            [
                [1, 0, 0, 0],
                [0, 1, 0, 0],
            ],
            np.float32,
        )
        self.kf.processNoiseCov = np.eye(4, dtype=np.float32) * 0.05
        self.kf.measurementNoiseCov = np.eye(2, dtype=np.float32) * 2.0
        self.kf.errorCovPost = np.eye(4, dtype=np.float32)

        self.is_tracking = False
        self.face_size_ema = 0.0
        self.face_size_alpha = 0.45

        self.get_logger().info(
            "Face perception node is listening on /hobot_face_landmarks_detection."
        )

    def _find_largest_face(self, msg):
        best_face = None

        for target in msg.targets:
            for roi in target.rois:
                if roi.type != "face":
                    continue

                width = float(roi.rect.width)
                height = float(roi.rect.height)
                face_size = max(width, height)
                if face_size <= 0:
                    continue

                center_x = float(roi.rect.x_offset) + width / 2.0
                center_y = float(roi.rect.y_offset) + height / 2.0

                if best_face is None or face_size > best_face[2]:
                    best_face = (center_x, center_y, face_size)

        return best_face

    def _reset_filter(self, meas_x, meas_y):
        self.kf.statePost = np.array(
            [[meas_x], [meas_y], [0.0], [0.0]],
            np.float32,
        )
        self.kf.errorCovPost = np.eye(4, dtype=np.float32)
        self.is_tracking = True

    def yolo_callback(self, msg):
        face = self._find_largest_face(msg)
        out = Point32()

        if face is None:
            self.is_tracking = False
            self.face_size_ema = 0.0
            out.x, out.y, out.z = 0.0, 0.0, 0.0
            self.target_pub.publish(out)
            return

        meas_x, meas_y, face_size = face

        if not self.is_tracking:
            self._reset_filter(meas_x, meas_y)

        self.kf.predict()
        estimated = self.kf.correct(np.array([[meas_x], [meas_y]], np.float32))

        self.face_size_ema = (
            self.face_size_ema * (1.0 - self.face_size_alpha)
            + face_size * self.face_size_alpha
        )

        out.x = float(estimated[0][0])
        out.y = float(estimated[1][0])
        out.z = float(self.face_size_ema)
        self.target_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = FacePerceptionNode()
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
