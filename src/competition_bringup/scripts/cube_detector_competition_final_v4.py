#!/usr/bin/env python3
"""V3 RGB estimates plus exposure-matched silhouettes for the transit guard."""
import cv2
import rclpy

from cube_detector import CubeDetector


class MissionDetector(CubeDetector):
    def update_track(self, candidate, estimate, now, odom_rotation=None, odom_translation=None):
        item = super().update_track(candidate, estimate, now, odom_rotation, odom_translation)
        if not item['valid']:
            item['outline'] = candidate['outline']
        return item

    def publish_detections(self, source, preview, error):
        # The mission consumes status. Build visualization messages only when
        # a viewer is connected. Tracking, frame stamps and status run every frame.
        show_image = self.pub_image.get_subscription_count() > 0
        if show_image or any(pub.get_subscription_count() for pub in
                             (self.pub_2d, self.pub_3d, self.pub_markers)):
            super().publish_detections(source, preview if show_image else None, error)


def main():
    cv2.setNumThreads(1)
    rclpy.init()
    node = MissionDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
