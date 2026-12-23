#!/usr/bin/env python3
"""
Robot Inspection Camera - Automatic timed photo capture for inspection missions
Part of robot-inspection skill

Automatically captures photos at fixed intervals from RealSense camera,
saves to specified directory with timestamp-based sequential naming.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os
import datetime
import argparse

class InspectionCamera(Node):
    def __init__(self, save_dir, interval_seconds=60):
        super().__init__('inspection_camera')
        self.save_dir = save_dir
        self.interval_seconds = interval_seconds
        self.bridge = CvBridge()
        self.latest_image = None
        
        # 订阅彩色图像
        self.subscription = self.create_subscription(
            Image,
            '/camera/camera/color/image_raw',
            self.image_callback,
            10
        )
        
        # 创建定时器，定期拍照
        self.timer = self.create_timer(interval_seconds, self.take_photo_timer)
        self.photo_count = 0
        
        # 创建保存目录
        os.makedirs(save_dir, exist_ok=True)
        
        self.get_logger().info(f'Inspection camera node initialized:')
        self.get_logger().info(f'  - Save directory: {save_dir}')
        self.get_logger().info(f'  - Capture interval: {interval_seconds} seconds')
        
    def image_callback(self, msg):
        self.latest_image = msg
        
    def take_photo_timer(self):
        self.take_photo()
        
    def take_photo(self):
        if self.latest_image is None:
            self.get_logger().warn('No image received yet, skipping photo')
            return False
            
        try:
            # 转换ROS图像到OpenCV
            cv_image = self.bridge.imgmsg_to_cv2(self.latest_image, desired_encoding='bgr8')
            
            # 生成文件名：时间戳_序号.jpg
            timestamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            self.photo_count += 1
            filename = f'{timestamp}_{self.photo_count:04d}.jpg'
            filepath = os.path.join(self.save_dir, filename)
            
            # 保存照片
            cv2.imwrite(filepath, cv_image)
            self.get_logger().info(f'✅ Photo saved: {filepath} (#{self.photo_count})')
            return True
            
        except Exception as e:
            self.get_logger().error(f'Failed to save photo: {e}')
            return False

def main():
    parser = argparse.ArgumentParser(description='Robot inspection timed photo capture')
    parser.add_argument('--save-dir', default='/home/tom/Pictures/ceshi', 
                        help='Directory to save photos')
    parser.add_argument('--interval', type=float, default=60.0,
                        help='Interval between photos in seconds (default: 60 = 1 minute)')
    args = parser.parse_args()
    
    rclpy.init(args=None)
    node = InspectionCamera(args.save_dir, args.interval)
    
    # 立即拍第一张
    node.get_logger().info('Taking first photo immediately...')
    while node.latest_image is None and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.5)
    
    if node.latest_image is not None:
        node.take_photo()
        node.get_logger().info(f'✅ First photo taken, will capture every {args.interval} seconds...')
    else:
        node.get_logger().warn('⚠️ No image received yet, will start capturing once images arrive')
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
