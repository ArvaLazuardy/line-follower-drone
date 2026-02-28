import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import matplotlib.pyplot as plt
from std_msgs.msg import Float32  

class ImageSubscriber(Node):
    def __init__(self):
        super().__init__('image_subscriber')
        self.subscription = self.create_subscription(
            Image,
            '/camera',
            self.listener_callback,
            10)
        self.subscription  # prevent unused variable warning
        self.bridge = CvBridge()

        self.publisher_ = self.create_publisher(Float32, 'line/offset', 10)
        timer_period = 0.1  # seconds
        # self.timer = self.create_timer(timer_period, self.listener_callback)
        self.i = 0



    def listener_callback(self, data):

        font = cv2.FONT_HERSHEY_COMPLEX

        # Convert ROS Image message to OpenCV image
        current_frame = self.bridge.imgmsg_to_cv2(data, desired_encoding='bgr8')
        
        h, w, _ = current_frame.shape

        top_crop = current_frame[h//3 * 2 : h, : ]
        
        # Convert BGR to HSV
        hsv_image = cv2.cvtColor(top_crop, cv2.COLOR_BGR2HSV)

        ## Range for Lower Red (0 - 10)+
        lower_red_low = np.array([0, 100, 100])
        upper_red_low = np.array([10, 255, 255])
        mask0 = cv2.inRange(hsv_image, lower_red_low, upper_red_low)

        # Range for Upper Red (160 - 180) - Your current range
        lower_red_high = np.array([160, 100, 100])
        upper_red_high = np.array([179, 255, 255])
        mask1 = cv2.inRange(hsv_image, lower_red_high, upper_red_high)

        # Combine masks
        full_red_mask = cv2.bitwise_or(mask0, mask1)

        # Apply the combined mask
        red_segmented_image = cv2.bitwise_and(top_crop, top_crop, mask=full_red_mask)

        gray_image = cv2.cvtColor(red_segmented_image, cv2.COLOR_BGR2GRAY)

        _, thresh_binary = cv2.threshold(gray_image, 5, 255, cv2.THRESH_BINARY)

        contours, _ = cv2.findContours(thresh_binary, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)

        for i in contours:
            M = cv2.moments(i)
            if M['m00'] != 0:
                cx = int(M['m10']/M['m00'])
            calc = cx/thresh_binary.shape[1]*2-1
            print(f"x: {calc}")

        msg = Float32()
        msg.data = calc
        
        # 3. Publish
        self.publisher_.publish(msg)
        self.get_logger().info(f'Publishing Calc: {msg.data}')


# Show result
        
        #cv2.imshow('Contours', edged)
        cv2.waitKey(1)  


        
def show_image(img, title):
    plt.imshow(img, cmap='gray')
    plt.title(title)
    plt.axis('off')
    plt.show()

def main(args=None):
    rclpy.init(args=args)
    image_subscriber = ImageSubscriber()
    rclpy.spin(image_subscriber)
    image_subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()