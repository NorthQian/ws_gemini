#!/usr/bin/env python3
"""对正在运行的 Gemini 节点做 5 秒只读检查。成功返回 0，失败返回 1。"""

from collections import deque
from time import monotonic

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py.point_cloud2 import dtype_from_fields
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer


def valid_points(depth, cloud):
    """比较同一时刻的毫米深度和点云光轴坐标（米），兼容行填充。"""
    dtype = dtype_from_fields(cloud.fields, point_step=cloud.point_step)
    if not all(k in dtype.names and dtype[k] == np.float32 for k in 'xyz'):
        raise ValueError('点云缺少 float32 类型的 x、y、z 字段')
    shape = (depth.height, depth.width)
    mm = np.ndarray(shape, '>u2' if depth.is_bigendian else '<u2', depth.data,
                    strides=(depth.step, 2))
    xyz = np.ndarray(shape, dtype.newbyteorder('>' if cloud.is_bigendian else '<'),
                     cloud.data, strides=(cloud.row_step, cloud.point_step))
    valid = np.isfinite(xyz['x']) & np.isfinite(xyz['y']) & np.isfinite(xyz['z']) & (xyz['z'] > 0)
    if not valid.any() or not np.array_equal(valid, mm > 0):
        raise ValueError('没有有效深度或点云有效像素与深度不符')
    if not np.allclose(xyz['z'][valid] * 1000, mm[valid], rtol=0, atol=0.5):
        raise ValueError('同帧点云 Z 值与深度偏差超过 0.5 mm')
    return np.count_nonzero(valid)


def check(node):
    tf = Buffer()

    def static_tf(msg):
        for transform in msg.transforms:
            tf.set_transform_static(transform, 'gemini_check')

    node.create_subscription(TFMessage, '/tf_static', static_tf, QoSProfile(
        depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    topics = {
        'depth/image_raw': Image, 'color/image_raw': Image,
        'depth/camera_info': CameraInfo, 'color/camera_info': CameraInfo,
        'depth/points': PointCloud2,
    }
    times = {name: [] for name in topics}
    recent = {name: deque(maxlen=8) for name in topics}

    def callback(name):
        def receive(msg):
            times[name].append(monotonic())
            recent[name].append(msg)
        return receive

    for name, cls in topics.items():
        node.create_subscription(cls, '/camera/' + name, callback(name), qos_profile_sensor_data)
    end = monotonic() + 5.0
    while rclpy.ok() and monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)

    for name, arrivals in times.items():
        n = len(arrivals)
        hz = (n - 1) / (arrivals[-1] - arrivals[0]) if n > 1 else 0.0
        print(f'/camera/{name:<19} {n:3d} 帧  {hz:5.1f} Hz')
    for name, cls in topics.items():
        if len(times[name]) < (1 if cls is CameraInfo else 2):
            raise ValueError(f'/camera/{name} 消息不足')
        msg = recent[name][-1]
        stream = name.split('/')[0]
        frame = f'camera_{stream}_optical_frame'
        height, encoding, stride = (400, '16UC1', 1280) if stream == 'depth' else (480, 'rgb8', 1920)
        if msg.header.frame_id != frame or (msg.width, msg.height) != (640, height):
            raise ValueError(f'{name} 坐标系或尺寸异常')
        if cls is Image and (msg.encoding != encoding or msg.step < stride or
                             len(msg.data) != msg.step * height):
            raise ValueError(f'{name} 图像格式或字节数异常')
        if cls is CameraInfo:
            if not (msg.k[0] > 0 and msg.k[4] > 0 and np.isfinite(msg.k).all()):
                raise ValueError(f'{name} 内参无效')
            if not tf.can_transform('camera_link', frame, Time()):
                raise ValueError(f'/tf_static 中 camera_link 与 {frame} 不连通')

    for cloud in reversed(recent['depth/points']):
        for depth in recent['depth/image_raw']:
            if depth.header == cloud.header:
                count = valid_points(depth, cloud)
                print(f'通过，内参与静态 TF 正常，同帧深度和点云吻合，有效点 {count:,} 个。')
                return 0
    raise ValueError('未收到时间戳和坐标系一致的深度与点云')


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('gemini_check')
    try:
        raise SystemExit(check(node))
    except (ValueError, TypeError) as error:
        raise SystemExit(f'检查失败，{error}') from None
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
