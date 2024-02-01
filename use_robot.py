import rclpy
from robot import ROS2ImageSubscriber

def main(args=None):
    rclpy.init(args=args)

    # Create subscriber instance
    image_subscriber = ROS2ImageSubscriber()

    try:
        while rclpy.ok():
            rclpy.spin_once(image_subscriber, timeout_sec=1)
            if image_subscriber.get_image_ld() is not None:
                row = 1
                col = 2
                pixel = image_subscriber.get_pixel_ld(x = col,y = row)
                print(f"Pixel at [{row},{col}] (LD) [Blue, Green, Red]:", pixel)


    except KeyboardInterrupt:
        pass
    finally:
        image_subscriber.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
