"""在带车身朝向的通道图上搜索，起步连接使用底盘包络校核。"""

from collections import defaultdict
from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count
from math import atan2, ceil, cos, hypot, isfinite, pi, sin

from .layout import EAST, HEADLAND, NORTH, SOUTH, WEST, Pose


@dataclass(frozen=True)
class Leg:
    pose: Pose
    action: str


def angle(yaw):
    return atan2(sin(yaw), cos(yaw))


class Planner:
    def __init__(self, layout):
        self.layout = layout
        self.racks = [layout.rack_bounds(row) for row in range(1, layout.rows + 1)]

    def clear(self, pose):
        # 左夹爪收拢后的包络向左多出 60 mm，另留 20 mm 几何裕量。
        c, s = cos(pose.yaw), sin(pose.yaw)
        x, y = pose.x - 0.03 * s, pose.y + 0.03 * c
        a, b = 0.495, 0.330
        ex, ey = a * abs(c) + b * abs(s), a * abs(s) + b * abs(c)
        if not (-HEADLAND <= x - ex and x + ex <= self.layout.length + HEADLAND
                and 0 <= y - ey and y + ey <= self.layout.width):
            return False
        half_length = self.layout.length / 2
        for low, high in self.racks:
            dx, dy, half_width = half_length - x, (low + high) / 2 - y, (high - low) / 2
            if (abs(dx) <= half_length + ex and abs(dy) <= half_width + ey
                    and abs(dx*c + dy*s) <= a + half_length*abs(c) + half_width*abs(s)
                    and abs(-dx*s + dy*c) <= b + half_length*abs(s) + half_width*abs(c)):
                return False
        return True

    def turn(self, start, yaw):
        delta = angle(yaw - start.yaw)
        steps = max(1, ceil(abs(delta) / 0.055))
        return all(self.clear(Pose(start.x, start.y, start.yaw + delta * i / steps))
                   for i in range(steps + 1))

    def connector(self, start, stop, reverse):
        """显式保留起点姿态，生成转向、直行、最终对齐的短连接。"""
        length = hypot(stop.x - start.x, stop.y - start.y)
        if length < 1e-7:
            if not self.turn(start, stop.yaw):
                return None
            turn = abs(angle(stop.yaw-start.yaw))
            return turn * 0.48, [Leg(stop, 'turn')] if turn > 1e-6 else []
        yaw = angle(atan2(stop.y-start.y, stop.x-start.x) + (pi if reverse else 0.0))
        first, last = Pose(start.x, start.y, yaw), Pose(stop.x, stop.y, yaw)
        if not (self.turn(start, yaw) and self.turn(last, stop.yaw)):
            return None
        steps = ceil(length / 0.07)
        if not all(self.clear(Pose(
            start.x + (stop.x-start.x)*i/steps, start.y + (stop.y-start.y)*i/steps, yaw,
        )) for i in range(steps + 1)):
            return None
        result = []
        if abs(angle(yaw-start.yaw)) > 1e-6:
            result.append(Leg(first, 'turn'))
        result.append(Leg(last, 'reverse' if reverse else 'forward'))
        if abs(angle(yaw-stop.yaw)) > 1e-6:
            result.append(Leg(stop, 'turn'))
        cost = length*(1.13 if reverse else 1) + 0.48*(abs(angle(yaw-start.yaw)) + abs(angle(yaw-stop.yaw)))
        return cost, result

    def route(self, start, target, allow_recovery=True):
        if not all(isfinite(value) for value in (start.x, start.y, start.yaw)):
            raise ValueError('起点坐标和航向必须是有限数值')
        if not self.clear(start):
            raise ValueError('起点底盘包络超出可通行区，请修正位置或朝向')
        goal = self.layout.target_pose(target)
        if not self.clear(goal):
            raise ValueError('目标停车姿态超出可通行区')
        xs = self.layout.crosses
        lanes = {round(y, 8) for _, _, y in self.layout.lanes()}
        docks = [self.layout.station_pose(station) for station in self.layout.stations]
        cross_ys = sorted(lanes | {pose.y for pose in docks} | {start.y})
        graph = defaultdict(list)

        def add(a, b, cost, legs):
            graph[a].append((b, cost, legs))

        def road(a, b):
            for first, last in ((a, b), (b, a)):
                delta = (last.x-first.x)*cos(first.yaw) + (last.y-first.y)*sin(first.yaw)
                reverse = delta < 0
                add(first, last, hypot(last.x-first.x, last.y-first.y)*(1.13 if reverse else 1),
                    [Leg(last, 'reverse' if reverse else 'forward')])

        for x in xs:
            for y in cross_ys:
                for heading in (EAST, NORTH, WEST, SOUTH):
                    first = Pose(x, y, heading)
                    for other in (EAST, NORTH, WEST, SOUTH):
                        last = Pose(x, y, other)
                        if other != heading and self.turn(first, other):
                            add(first, last, 0.48*abs(angle(other-heading)), [Leg(last, 'turn')])
            for y1, y2 in zip(cross_ys, cross_ys[1:]):
                for heading in (NORTH, SOUTH):
                    a, b = Pose(x, y1, heading), Pose(x, y2, heading)
                    if self.clear(a) and self.clear(b):
                        road(a, b)

        candidates = {Pose(x, y, h) for x in xs for y in cross_ys for h in (EAST, NORTH, WEST, SOUTH)}
        for y in lanes:
            # 为真实起点加入沿通道的前后接入候选，较长的斜接可减少原地转角。
            waypoints = set(xs)
            if 0.0 <= start.x <= self.layout.length:
                waypoints.update(max(xs[0], min(xs[1], start.x+d)) for d in (0, -0.55, 0.55, -1.10, 1.10, -2.0, 2.0))
            if target['kind'] == 'cage' and abs(goal.y-y) < 1e-7:
                waypoints.add(goal.x)
            for heading in (EAST, WEST):
                road_poses = [Pose(x, y, heading) for x in sorted(waypoints)]
                candidates.update(road_poses)
                for a, b in zip(road_poses, road_poses[1:]):
                    road(a, b)
        if target['kind'] == 'cage':
            # 消除标称坐标舍入带来的字典键差异。
            goal = Pose(goal.x, round(goal.y, 8), goal.yaw)
        for dock in docks:
            x = xs[0] if dock.yaw == WEST else xs[1]
            entrance = Pose(x, dock.y, dock.yaw)
            road(entrance, dock)
        source = object()
        for dock in docks:
            if hypot(start.x-dock.x, start.y-dock.y) < 1e-7 and abs(angle(start.yaw-dock.yaw)) < 1e-7:
                add(source, dock, 0.0, [])
                return self.search(graph, source, goal, start)
        for candidate in sorted(candidates, key=lambda p: (p.x, p.y, p.yaw)):
            if hypot(candidate.x-start.x, candidate.y-start.y) > 3.4:
                continue
            for reverse in (False, True):
                result = self.connector(start, candidate, reverse)
                if result:
                    cost, legs = result
                    add(source, candidate, cost, legs)
        try:
            return self.search(graph, source, goal, start)
        except ValueError:
            if not allow_recovery:
                raise
        return self.recover_to_headland(start, target)

    def recover_to_headland(self, start, target):
        # 窄过道里先沿当前横向位置出棚头，再在开阔处并入计划通道。
        positions = (-1.50, self.layout.length+1.50)
        for x in sorted(positions, key=lambda value: abs(value-start.x)):
            for heading in sorted((EAST, WEST), key=lambda value: abs(angle(value-start.yaw))):
                seed = Pose(x, start.y, heading)
                backwards = (x-start.x)*cos(heading) < 0
                transition = self.connector(start, seed, backwards)
                if transition is None:
                    continue
                try:
                    rest = self.route(seed, target, allow_recovery=False)
                except ValueError:
                    continue
                return [Leg(start, 'start'), *transition[1], *rest[1:]]
        raise ValueError('起点附近未找到可通行的接入动作，请检查朝向、墙距与实地障碍')

    @staticmethod
    def search(graph, source, goal, start):
        serial = count()
        queue = [(0.0, next(serial), source)]
        costs, previous = {source: 0.0}, {}
        while queue:
            cost, _, current = heappop(queue)
            if cost != costs[current]:
                continue
            if current == goal:
                stages = []
                while current != source:
                    current, legs = previous[current]
                    stages.append(legs)
                result = [Leg(start, 'start')]
                for legs in reversed(stages):
                    result.extend(leg for leg in legs if leg != result[-1])
                return result
            for other, weight, legs in graph[current]:
                total = cost + weight
                if total < costs.get(other, float('inf')):
                    costs[other], previous[other] = total, (current, legs)
                    heappush(queue, (total, next(serial), other))
        raise ValueError('未找到满足车身朝向和通行包络的路线')
