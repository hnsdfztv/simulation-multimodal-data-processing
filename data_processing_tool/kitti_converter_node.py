import os
import sys
import numpy as np
import yaml
from pathlib import Path

# ROS 2 and data types
import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py
from sensor_msgs.msg import Image, LaserScan, PointCloud2, PointField
from geometry_msgs.msg import TransformStamped
import std_msgs.msg

# TF2
import tf2_ros
from tf2_ros import TransformException
import tf2_geometry_msgs

# Image processing
import cv2
from cv_bridge import CvBridge

def get_rosbag_options(path, serialization_format='cdr', storage_id='sqlite3'):
    """Helper function to create storage options for rosbag2_py Reader."""
    storage_options = rosbag2_py.StorageOptions(uri=path, storage_id=storage_id)
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format=serialization_format,
        output_serialization_format=serialization_format
    )
    return storage_options, converter_options

class KittiConverterNode(Node):
    def __init__(self):
        super().__init__('kitti_converter_node')

        # 声明并获取参数
        self.declare_parameter('bag_path', '')
        self.declare_parameter('output_path', 'output_dataset')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('lidar_topic', '/scan')
        self.declare_parameter('target_frame', 'camera_link')
        self.declare_parameter('lidar_frame', 'base_scan')
        self.declare_parameter('sync_tolerance_ns', 10000000)

        self.bag_path = self.get_parameter('bag_path').get_parameter_value().string_value
        self.output_path = Path(self.get_parameter('output_path').get_parameter_value().string_value)
        self.image_topic = self.get_parameter('image_topic').get_parameter_value().string_value
        self.lidar_topic = self.get_parameter('lidar_topic').get_parameter_value().string_value
        self.target_frame = self.get_parameter('target_frame').get_parameter_value().string_value
        self.lidar_frame = self.get_parameter('lidar_frame').get_parameter_value().string_value
        self.sync_tolerance_ns = self.get_parameter('sync_tolerance_ns').get_parameter_value().integer_value

        # <--- 新增调试语句 (1/2) --->
        self.get_logger().info("--- [DEBUG] SCRIPT INITIALIZATION ---")
        self.get_logger().info(f"    Bag path received: '{self.bag_path}'")
        self.get_logger().info(f"    Output path resolved to: '{str(self.output_path.resolve())}'")
        self.get_logger().info("------------------------------------")


        if not self.bag_path:
            self.get_logger().error("'bag_path' parameter is not set. Please provide the path to the ros2 bag.")
            sys.exit(1)

        self.get_logger().info(f"Starting KITTI conversion for bag: {self.bag_path}")
        
        # 初始化CV Bridge
        self.bridge = CvBridge()
        
        # 创建输出目录
        try:
            self.image_dir = self.output_path / "images"
            self.lidar_dir = self.output_path / "lidar"
            self.image_dir.mkdir(parents=True, exist_ok=True)
            self.lidar_dir.mkdir(parents=True, exist_ok=True)
            self.get_logger().info(f"Successfully created or found output directories in '{self.output_path}'")
        except Exception as e:
            self.get_logger().fatal(f"Failed to create output directories. Please check permissions for path '{self.output_path}'. Error: {e}")
            sys.exit(1)


    def run(self):
        """主处理函数"""
        messages = self._read_messages_from_bag()
        if not messages['image'] or not messages['lidar']:
             self.get_logger().warning("No image or lidar messages were read from the bag. Check topic names in config. Stopping.")
             return # 直接返回，不继续执行

        tf_buffer = self._populate_tf_buffer(messages['tf'], messages['tf_static'])
        self._process_synchronized_data(messages, tf_buffer)

        self.get_logger().info("Conversion process completed successfully.")
        # <--- 新增调试语句 (2/2) --->
        self.get_logger().info(f"--- [DEBUG] SCRIPT FINISHED ---")
        self.get_logger().info(f"    Please check for output files in the directory: '{str(self.output_path.resolve())}'")
        self.get_logger().info(f"---------------------------------")


    def _read_messages_from_bag(self):
        """从bag文件中读取并分类消息"""
        storage_options, converter_options = get_rosbag_options(self.bag_path)
        reader = rosbag2_py.SequentialReader()
        reader.open(storage_options, converter_options)

        topic_types = reader.get_all_topics_and_types()
        type_map = {topic.name: topic.type for topic in topic_types}

        messages = {
            'image': [],
            'lidar': [],
            'tf': [],
            'tf_static': []
        }
        
        relevant_topics = [self.image_topic, self.lidar_topic, '/tf', '/tf_static']

        while reader.has_next():
            (topic, data, t) = reader.read_next()
            if topic in relevant_topics:
                msg_type = get_message(type_map[topic])
                msg = deserialize_message(data, msg_type)
                
                if topic == self.image_topic:
                    messages['image'].append((t, msg))
                elif topic == self.lidar_topic:
                    messages['lidar'].append((t, msg))
                elif topic == '/tf':
                    messages['tf'].extend([(t, transform) for transform in msg.transforms])
                elif topic == '/tf_static':
                    messages['tf_static'].extend([(t, transform) for transform in msg.transforms])
        
        messages['image'].sort(key=lambda x: x[0])
        messages['lidar'].sort(key=lambda x: x[0])

        self.get_logger().info(f"Read {len(messages['image'])} image messages.")
        self.get_logger().info(f"Read {len(messages['lidar'])} lidar messages.")
        self.get_logger().info(f"Read {len(messages['tf'])} TF messages and {len(messages['tf_static'])} static TF messages.")
        
        return messages

    def _populate_tf_buffer(self, tf_msgs, tf_static_msgs):
        """使用bag中的TF消息填充一个离线的tf_buffer"""
        tf_buffer = tf2_ros.Buffer()
        for _, transform in tf_static_msgs:
            tf_buffer.set_transform_static(transform, "default_authority")
        for _, transform in tf_msgs:
            tf_buffer.set_transform(transform, "default_authority")
        return tf_buffer

    def _process_synchronized_data(self, messages, tf_buffer):
        """以图像为基准，同步激光雷达数据，并进行处理"""
        frame_idx = 0
        lidar_idx = 0
        processed_pairs_count = 0

        for img_time_ns, img_msg in messages['image']:
            best_lidar_msg = None
            min_dt = float('inf')
            best_lidar_time_ns = 0

            search_idx = lidar_idx
            while search_idx < len(messages['lidar']):
                lidar_time_ns, lidar_msg = messages['lidar'][search_idx]
                dt = abs(img_time_ns - lidar_time_ns)

                if dt < min_dt:
                    min_dt = dt
                    best_lidar_msg = lidar_msg
                    best_lidar_time_ns = lidar_time_ns
                    lidar_idx = search_idx
                
                if lidar_time_ns > img_time_ns and dt > min_dt:
                    break
                search_idx += 1
            
            if min_dt > self.sync_tolerance_ns:
                self.get_logger().warning(
                    f"Skipping image {frame_idx}: No suitable lidar scan found within tolerance. "
                    f"Min delta: {min_dt / 1e6:.2f} ms > {self.sync_tolerance_ns / 1e6:.2f} ms."
                )
                frame_idx += 1
                continue

            transform = None
            try:
                transform = tf_buffer.lookup_transform(
                    self.target_frame, 
                    self.lidar_frame, 
                    rclpy.time.Time(nanoseconds=img_time_ns),
                )
            except TransformException as ex:
                self.get_logger().warning(f'Skipping image {frame_idx}: Could not transform {self.lidar_frame} to {self.target_frame}: {ex}')
                frame_idx += 1
                continue
            
            self._save_image(img_msg, processed_pairs_count)
            self._process_and_save_lidar(best_lidar_msg, transform, processed_pairs_count)
            
            self.get_logger().info(
                f"Processed pair {processed_pairs_count}: image_ts={img_time_ns}, "
                f"lidar_ts={best_lidar_time_ns}, transform_found=True"
            )
            frame_idx += 1
            processed_pairs_count += 1
    
    def _save_image(self, img_msg, frame_idx):
        """将sensor_msgs/Image保存为PNG文件"""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(img_msg, "bgr8")
            filename = self.image_dir / f"{frame_idx:06d}.png"
            cv2.imwrite(str(filename), cv_image)
        except Exception as e:
            self.get_logger().error(f"Failed to save image frame {frame_idx}: {e}")
            
    def _process_and_save_lidar(self, lidar_msg, transform, frame_idx):
        """转换、变换并保存激光雷达数据"""
        points = self._laserscan_to_points(lidar_msg)
        transformed_points = self._transform_points(points, transform)
        intensities = np.ones((transformed_points.shape[0], 1), dtype=np.float32)
        kitti_points = np.hstack([transformed_points, intensities]).astype(np.float32)
        filename = self.lidar_dir / f"{frame_idx:06d}.bin"
        kitti_points.tofile(str(filename))

    def _laserscan_to_points(self, lidar_msg):
        """将sensor_msgs/LaserScan转换为Numpy点云数组 (x, y, z)"""
        ranges = np.array(lidar_msg.ranges)
        angles = np.arange(lidar_msg.angle_min, lidar_msg.angle_max, lidar_msg.angle_increment)
        valid_indices = np.isfinite(ranges) & (ranges > lidar_msg.range_min) & (ranges < lidar_msg.range_max)
        ranges = ranges[valid_indices]
        angles = angles[valid_indices]
        x = ranges * np.cos(angles)
        y = ranges * np.sin(angles)
        z = np.zeros_like(x)
        return np.vstack((x, y, z)).T

    def _transform_points(self, points, transform: TransformStamped):
        """将Numpy点云数组应用TF变换"""
        translation = np.array([
            transform.transform.translation.x,
            transform.transform.translation.y,
            transform.transform.translation.z
        ])
        quat = transform.transform.rotation
        x, y, z, w = quat.x, quat.y, quat.z, quat.w
        rotation_matrix = np.array([
            [1 - 2*y**2 - 2*z**2, 2*x*y - 2*z*w, 2*x*z + 2*y*w],
            [2*x*y + 2*z*w, 1 - 2*x**2 - 2*z**2, 2*y*z - 2*x*w],
            [2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x**2 - 2*y**2]
        ])
        return points @ rotation_matrix.T + translation

def main(args=None):
    rclpy.init(args=args)
    node = KittiConverterNode()
    try:
        node.run()
    except Exception as e:
        node.get_logger().fatal(f"An unhandled exception occurred: {e}", exc_info=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()