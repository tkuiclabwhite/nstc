"""把 RealSense 的 16 位元深度圖上色成彩色圖，給網頁（web_video_server）看。

web_video_server 只會把影像轉成 bgr8 再壓 MJPEG，16UC1 的深度圖轉不了。
realsense 自己的 colorizer 會把原本的深度主題直接換成彩色圖（深度數值就沒了，辨識不能用），所以另外做。

- 訂：<depth_topic>（16UC1，單位 mm）
- 發：<out_topic>（bgr8，JET 上色，縮到 width 寬；沒深度的地方是黑色）
- 只有 <out_topic> 有人訂的時候才訂深度、才算（每秒檢查一次），沒人看不吃 CPU。

參數：depth_topic、out_topic、width（640）、max_hz（10）、min_m（0.1）、max_m（2.0）
"""
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class DepthView(Node):
    def __init__(self):
        super().__init__('depth_view')
        self.depth_topic = self.declare_parameter('depth_topic', 'depth/image_rect_raw').value
        self.out_topic = self.declare_parameter('out_topic', 'depth/colorized').value
        self.width = int(self.declare_parameter('width', 640).value)
        self.max_hz = float(self.declare_parameter('max_hz', 10.0).value)
        self.min_mm = float(self.declare_parameter('min_m', 0.1).value) * 1000.0
        self.max_mm = float(self.declare_parameter('max_m', 2.0).value) * 1000.0
        self.pub = self.create_publisher(Image, self.out_topic, 1)
        self.sub = None
        self.last = 0.0
        self.create_timer(1.0, self._check_viewers)
        self.get_logger().info(
            f'{self.depth_topic} → {self.out_topic}（有人看才算，寬 {self.width}、最多 {self.max_hz:g} Hz、'
            f'{self.min_mm / 1000:g}～{self.max_mm / 1000:g} m）')

    def _check_viewers(self):
        watching = self.pub.get_subscription_count() > 0
        if watching and self.sub is None:
            self.sub = self.create_subscription(Image, self.depth_topic, self._cb, qos_profile_sensor_data)
            self.get_logger().info('有人在看，開始訂深度')
        elif not watching and self.sub is not None:
            self.destroy_subscription(self.sub)
            self.sub = None
            self.get_logger().info('沒人看了，停止訂深度')

    def _cb(self, msg):
        now = time.monotonic()
        if self.max_hz > 0 and now - self.last < 1.0 / self.max_hz:
            return
        self.last = now
        if msg.encoding not in ('16UC1', 'mono16'):
            self.get_logger().warning(f'深度圖格式是 {msg.encoding}，只吃 16UC1', throttle_duration_sec=10.0)
            return
        depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
        out = colorize(depth, self.min_mm, self.max_mm, self.width)
        img = Image()
        img.header = msg.header
        img.height, img.width = out.shape[:2]
        img.encoding = 'bgr8'
        img.is_bigendian = 0
        img.step = img.width * 3
        img.data = out.tobytes()
        self.pub.publish(img)


def colorize(depth_mm, min_mm, max_mm, width):
    """uint16 深度（mm）→ bgr8 JET 圖，近 = 藍、遠 = 紅；0 或範圍外 = 黑。寬度縮到 width（最近鄰，不造出假深度）。"""
    h, w = depth_mm.shape
    if width and w != width:
        depth_mm = cv2.resize(depth_mm, (width, max(1, round(h * width / w))), interpolation=cv2.INTER_NEAREST)
    d = depth_mm.astype(np.float32)
    valid = (d >= min_mm) & (d <= max_mm)
    scaled = np.clip((d - min_mm) * (255.0 / max(max_mm - min_mm, 1.0)), 0, 255).astype(np.uint8)
    out = cv2.applyColorMap(scaled, cv2.COLORMAP_JET)
    out[~valid] = 0
    return out


def main(args=None):
    rclpy.init(args=args)
    node = DepthView()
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
