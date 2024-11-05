import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import numpy as np
import cv2
from cv_bridge import CvBridge

def get_image_data(retry_num=5):
    rclpy.init(args=None)
    image_subscriber = ROS2ImageSubscriber(show_images = False)
    got_image = False
    ld_image = None
    retry_index = 0

    while not got_image:
        rclpy.spin_once(image_subscriber, timeout_sec=1)
        ld_image = image_subscriber.get_image_ld()
        if ld_image is not None:
            got_image = True
        else:
            print("NO Camera image received...Retry=" + str(retry_index))
            retry_index += 1
            if retry_index >= retry_num:
                break

    rclpy.shutdown()
    return ld_image


def get_pixel_data(row=1, col=2, scale=200, display_time=5000, retry_num=5):
    rclpy.init(args=None)
    image_subscriber = ROS2ImageSubscriber()
    got_pixel = False
    pixel = [0, 0, 0]
    retry_index = 0

    while not got_pixel:
        rclpy.spin_once(image_subscriber, timeout_sec=1)
        if image_subscriber.get_image_ld() is not None:
            pixel = image_subscriber.get_pixel_ld(x=col, y=row, scale=scale, display_time=display_time)
            print(f"SUCCESS...Pixel at [{row},{col}] (LD) [Blue, Green, Red]:", pixel)
            got_pixel = True
        else:
            print("NO Camera image received...Retry=" + str(retry_index))
            retry_index += 1
            if retry_index >= retry_num:
                break

    rclpy.shutdown()
    return pixel

class ROS2ImageSubscriber(Node):
    def __init__(self, 
                topic_name_ld = "/gatekeeper_bot_1/gatekeeper_bot_1_low_resolution_camera/image_raw",
                topic_name_hd = "/gatekeeper_bot_1/gatekeeper_bot_1_high_resolution_camera/image_raw",
                scale_factor_ld = 100,
                scale_factor_hd = 1, 
                show_images = True):
        super().__init__('ros2_image_subscriber')
        self.scale_factor_ld = scale_factor_ld
        self.scale_factor_hd = scale_factor_hd
        self.show_images = show_images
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

            width = int(cv_image_bgr.shape[1] * scale_factor)
            height = int(cv_image_bgr.shape[0] * scale_factor)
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
        if self.last_image_ld is None:
            self.get_logger().warning("No LD image received yet.")
            return None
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

    image_subscriber.deactivate_visualization()
    image_subscriber.activate_visualization()

    rclpy.spin(image_subscriber)
    image_subscriber.destroy_node()
    rclpy.shutdown()
    cv2.destroyAllWindows()  # This closes all OpenCV windows after the node is shut down


def get_pixel(args=None):
    pixel_data = get_pixel_data(row=1, col=2, scale=200, display_time=5000)


def show_image(in_image):
    scale_factor = 100
    width = int(in_image.shape[1] * scale_factor)
    height = int(in_image.shape[0] * scale_factor)
    dimensions = (width, height)
    rgb_image = cv2.cvtColor(in_image, cv2.COLOR_BGR2RGB)
    scaled_image = cv2.resize(rgb_image, dimensions, interpolation=cv2.INTER_NEAREST)
    cv2.imshow("SCALED Image", scaled_image)
    display_time = 5000  # Change to the desired display time in milliseconds
    cv2.waitKey(display_time)
    cv2.destroyAllWindows()  # Ensure the window closes

def get_image(args=None):
    image_data = get_image_data(retry_num=5)
    show_image(image_data)


if __name__ == "__main__":
    main()
    
