import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import numpy as np
import cv2
from cv_bridge import CvBridge

class ROS2ImageSubscriber(Node):
    def __init__(self, 
                topic_name_ld = "/gatekeeper_bot_1/gatekeeper_bot_1_low_resolution_camera/image_raw",
                topic_name_hd = "/gatekeeper_bot_1/gatekeeper_bot_1_high_resolution_camera/image_raw",
                scale_factor_ld = 100,
                scale_factor_hd = 1):
        super().__init__('ros2_image_subscriber')
        self.scale_factor_ld = scale_factor_ld
        self.scale_factor_hd = scale_factor_hd
        self.show_images = True  # Default visualization state

        self.bridge = CvBridge()
        self.last_image_ld = None
        self.last_image_hd = None

        self.subscription_ld = self.create_subscription(
            Image,
            topic_name_ld,
            lambda msg: self.image_callback(msg, "ld"),
            10)

        self.subscription_hd = self.create_subscription(
            Image,
            topic_name_hd,
            lambda msg: self.image_callback(msg, "hd"),
            10)

        self.get_logger().warning("ROS2ImageSubscriber Initialized")

    def image_callback(self, msg, image_type):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            cv_image_bgr = cv2.cvtColor(cv_image, cv2.COLOR_RGB2BGR)

            if image_type == "ld":
                scale_factor = self.scale_factor_ld
            elif image_type == "hd":
                scale_factor = self.scale_factor_hd
            else:
                raise ValueError("Invalid image type")

            width = cv_image_bgr.shape[1] * scale_factor
            height = cv_image_bgr.shape[0] * scale_factor
            dimensions = (width, height)
            scaled_image = cv2.resize(cv_image_bgr, dimensions, interpolation=cv2.INTER_NEAREST)

            if image_type == "ld":
                self.last_image_ld = np.array(cv_image_bgr)
                last_image_ld_scaled = np.array(scaled_image)
                if self.show_images:
                    cv2.imshow("ROS2 LD Image", last_image_ld_scaled)
            elif image_type == "hd":
                self.last_image_hd = np.array(scaled_image)
                if self.show_images:
                    cv2.imshow("ROS2 HD Image", self.last_image_hd)

            cv2.waitKey(1)
        except Exception as e:
            self.get_logger().error('Failed to convert image: %s' % str(e))

    def activate_visualization(self):
        self.show_images = True
        self.get_logger().warning("Camera Visualization Activated")

    def deactivate_visualization(self):
        self.show_images = False
        cv2.destroyAllWindows()
        self.get_logger().warning("Camera Visualization Deactivated")

    def get_pixel_ld(self, x, y, scale=100, display_time=1):
        if self.last_image_ld is not None:
            pixel_value = self.last_image_ld[y, x]
            zoomed_pixel = np.full((scale, scale, 3), pixel_value, dtype=np.uint8)
            cv2.imshow("Zoomed LD Pixel", zoomed_pixel)
            cv2.waitKey(display_time)
            return pixel_value
        else:
            return None

    def get_image_ld(self, rgb=True):
        if rgb:
            return_image = cv2.cvtColor(self.last_image_ld, cv2.COLOR_RGB2BGR)
        else:
            return_image = self.last_image_ld
        return return_image


    def get_pixel_hd(self, x, y, scale=100, display_time=2000):
        if self.last_image_hd is not None:
            pixel_value = self.last_image_hd[y, x]
            zoomed_pixel = np.full((scale, scale, 3), pixel_value, dtype=np.uint8)
            cv2.imshow("Zoomed HD Pixel", zoomed_pixel)
            cv2.waitKey(display_time)
            return pixel_value
        else:
            return None


    def get_image_hd(self):
        return self.last_image_hd

def main(args=None):
    rclpy.init(args=args)
    image_subscriber = ROS2ImageSubscriber()

    # Example usage of activate and deactivate visualization
    image_subscriber.deactivate_visualization()
    # ...some operations...
    image_subscriber.activate_visualization()

    rclpy.spin(image_subscriber)
    image_subscriber.destroy_node()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
