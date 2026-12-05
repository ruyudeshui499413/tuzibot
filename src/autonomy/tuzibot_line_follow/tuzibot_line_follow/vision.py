"""在地面坐标中测量目标黄线。坐标原点在驱动轴中点，X 朝行进方向。"""

from dataclasses import dataclass
from math import atan, cos, sin

import cv2
import numpy as np


COLOR_THRESHOLDS = {
    'yellow': ([16, 100, 75], [42, 255, 255]),
    'blue': ([91, 95, 55], [133, 255, 255]),
}


@dataclass(frozen=True)
class Line:
    lateral: float
    heading: float
    bands: int
    residual: float


class GroundLineDetector:
    resolution = 0.002

    def __init__(self, camera_x, camera_y, height, pitch, horizontal_fov, hsv_low, hsv_high):
        self.mount = camera_x, camera_y, height, pitch, horizontal_fov
        self.hsv_low = np.array(hsv_low, dtype=np.uint8)
        self.hsv_high = np.array(hsv_high, dtype=np.uint8)
        self.distance = camera_x + np.arange(0.010, 0.171, self.resolution)
        self.lateral = camera_y + np.arange(0.100, -0.101, -self.resolution)
        self.shape = None
        self.maps = None

    def project(self, shape):
        """用无畸变针孔模型生成地面采样网格。"""
        rows, cols = shape
        x, y, height, pitch, fov = self.mount
        forward, left = np.meshgrid(self.distance - x, self.lateral - y, indexing='ij')
        focal = cols / (2 * np.tan(fov / 2))
        depth = forward * cos(pitch) + height * sin(pitch)
        u = (cols - 1) / 2 - focal * left / depth
        v = (rows - 1) / 2 + focal * (height * cos(pitch) - forward * sin(pitch)) / depth
        self.maps = u.astype(np.float32), v.astype(np.float32)
        self.shape = shape

    def detect(self, bgr):
        if self.shape != bgr.shape[:2]:
            self.project(bgr.shape[:2])
        ground = cv2.remap(bgr, *self.maps, cv2.INTER_LINEAR)
        mask = cv2.inRange(cv2.cvtColor(ground, cv2.COLOR_BGR2HSV), self.hsv_low, self.hsv_high)
        points = []
        for band in np.array_split(np.arange(len(self.distance)), 8):
            row = (np.count_nonzero(mask[band], axis=0) >= len(band) / 2).astype(np.int8)
            edges = np.flatnonzero(np.diff(row, prepend=0, append=0))
            candidates = [
                (self.distance[band].mean(), self.lateral[start:end].mean())
                for start, end in zip(edges[::2], edges[1::2])
                if 0 < start < end < len(row) and 0.018 <= (end - start) * self.resolution <= 0.045
            ]
            if len(candidates) == 1:
                points.extend(candidates)
        if len(points) < 5 or points[-1][0] - points[0][0] < 0.080:
            return None, ground, mask

        points = np.array(points, dtype=np.float32)
        vx, vy, x, y = cv2.fitLine(points, cv2.DIST_HUBER, 0, 0.001, 0.001).ravel()
        if abs(vx) < 0.8:
            return None, ground, mask
        slope = vy / vx
        residual = float(np.sqrt(np.mean((points[:, 1] - y - slope * (points[:, 0] - x)) ** 2)))
        if residual > 0.008:
            return None, ground, mask
        # 相机位于驱动轴前方，向驱动轴外推后扣除相机所在的作业侧偏置。
        lateral = float(y - slope * x - self.mount[1])
        return Line(lateral, atan(slope), len(points), residual), ground, mask
