"""Image processing with the camera of a vehicle: find red and green buoys and compare the result with the truth.

    ros2 launch oceantwin_gazebo gazebo.launch.py scenario:=find_buoys.yaml
    python3 find_buoys.py                                   # finds the buoys and tells how well
    python3 find_buoys.py --ros-args -p save:=pictures      # writes pictures with labels (YOLO format) to train a network

The function find() is the detector. Put your own in its place. It gets one picture and gives back boxes.
"""
from pathlib import Path

import cv2
import numpy as np

COLORS = {'buoy_port': [((0, 120, 40), (8, 255, 255)), ((172, 120, 40), (180, 255, 255))],  # hue, saturation, value
          'buoy_starboard': [((45, 90, 30), (90, 255, 255))]}
HEIGHT = 4.35  # m, of a buoy above the water


def find(picture):
    """Boxes (label, left, top, right, bottom) of the buoys in a picture with the order blue, green, red."""
    hsv, out = cv2.cvtColor(picture, cv2.COLOR_BGR2HSV), []
    for label, ranges in COLORS.items():
        mask = np.zeros(picture.shape[:2], np.uint8)
        for low, high in ranges:
            mask |= cv2.inRange(hsv, low, high)
        parts = [cv2.boundingRect(c) for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]]
        buoys = []
        for x, y, w, h in sorted(parts, key=lambda q: -q[1] - q[3]):  # from the float up to the top mark, 3 m above it
            for b in buoys:
                if b[0] - 2 <= x + 0.5 * w <= b[2] + 2 and b[1] - (y + h) < 1.7 * (b[2] - b[0]):
                    b[:] = min(b[0], x), min(b[1], y), max(b[2], x + w), max(b[3], y + h)
                    break
            else:
                buoys.append([x, y, x + w, y + h])
        out += [(label, *b) for b in buoys if b[2] - b[0] >= 4 and b[3] - b[1] > 1.2 * (b[2] - b[0])]
    return out


def main():
    import rclpy
    from cv_bridge import CvBridge
    from message_filters import ApproximateTimeSynchronizer, Subscriber
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from vision_msgs.msg import Detection2DArray

    class FindBuoys(Node):
        def __init__(self):
            super().__init__('find_buoys')
            camera = self.declare_parameter('camera', '/boat/camera').value
            self.save = self.declare_parameter('save', '').value
            self.bridge, self.k, self.count, self.known, self.found, self.errors = CvBridge(), None, 0, 0, 0, []
            self.drawn = self.create_publisher(Image, camera + '/found', 1)
            self.create_subscription(CameraInfo, camera + '_info', self.on_info, qos_profile_sensor_data)
            self.sync = ApproximateTimeSynchronizer(
                [Subscriber(self, Image, camera), Subscriber(self, Detection2DArray, camera + '/true_boxes', qos_profile=qos_profile_sensor_data)], 60, 0.011)
            self.sync.registerCallback(self.on_picture)
            self.create_timer(5.0, self.report)

        def on_info(self, m):
            self.k = np.array(m.k).reshape(3, 3)

        def on_picture(self, message, truth):
            if self.k is None:
                return
            picture = self.bridge.imgmsg_to_cv2(message, 'bgr8')
            self.count += 1
            if self.save and self.count % 5 == 1:
                self.write(picture, truth)
            boxes, focal, middle = find(picture), self.k[0, 0], self.k[0, 2]
            for d in truth.detections:
                label, x = d.results[0].hypothesis.class_id, d.bbox.center.position.x
                if label not in COLORS or d.bbox.size_y < 12:  # smaller ones are too far away
                    continue
                self.known += 1
                near = [b for b in boxes if b[0] == label and abs(0.5 * (b[1] + b[3]) - x) < max(d.bbox.size_x, 6)]
                if near:
                    b = max(near, key=lambda q: q[4] - q[2])
                    self.found += 1
                    p = d.results[0].pose.pose.position
                    bearing = np.degrees(np.arctan2(0.5 * (b[1] + b[3]) - middle, focal) - np.arctan2(p.x, p.z))
                    if b[1] > 0 and b[3] < picture.shape[1]:  # not cut by the edge of the picture
                        self.errors.append((bearing, focal * HEIGHT / (b[4] - b[2]) / p.z - 1.0))
            for label, x0, y0, x1, y1 in boxes:
                cv2.rectangle(picture, (x0 - 3, y0 - 3), (x1 + 3, y1 + 3), (60, 60, 255) if label == 'buoy_port' else (90, 230, 90), 2)
                cv2.putText(picture, f'{focal * HEIGHT / (y1 - y0):.0f} m', (x0 - 3, y0 - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            self.drawn.publish(self.bridge.cv2_to_imgmsg(picture, 'bgr8', header=message.header))

        def write(self, picture, truth):
            folder, (h, w) = Path(self.save), picture.shape[:2]
            folder.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(folder / f'{self.count:06d}.jpg'), picture)
            rows = [(list(COLORS).index(d.results[0].hypothesis.class_id), d.bbox.center.position.x / w, d.bbox.center.position.y / h,
                     d.bbox.size_x / w, d.bbox.size_y / h) for d in truth.detections if d.results[0].hypothesis.class_id in COLORS]
            (folder / f'{self.count:06d}.txt').write_text(''.join('%d %.6f %.6f %.6f %.6f\n' % r for r in rows))

        def report(self):
            if self.errors:
                bearing, distance = np.array(self.errors).T
                self.get_logger().info(f'{self.count} pictures, {self.found} of {self.known} buoys found, bearing error {np.sqrt(np.mean(bearing ** 2)):.2f} deg, '
                                       f'distance error {100 * np.sqrt(np.mean(distance ** 2)):.0f} %')

    rclpy.init()
    try:
        rclpy.spin(FindBuoys())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
