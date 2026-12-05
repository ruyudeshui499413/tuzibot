#!/usr/bin/env python3
"""验证参数化棚舍、起步接入、作业朝向和单端补料。"""

import math
import unittest

from tuzibot_barn_planner.layout import WORK_SETBACK, Layout, Pose, Station
from tuzibot_barn_planner.planner import Planner, angle


class BarnPlannerTest(unittest.TestCase):
    def check_path(self, planner, start, target):
        route = planner.route(start, target)
        self.assertEqual(route[0].pose, start)
        goal = planner.layout.target_pose(target)
        finish = route[-1].pose
        self.assertAlmostEqual(finish.x, goal.x)
        self.assertAlmostEqual(finish.y, goal.y)
        self.assertAlmostEqual(angle(finish.yaw-goal.yaw), 0.0)
        for previous, leg in zip(route, route[1:]):
            a, b = previous.pose, leg.pose
            if leg.action == 'turn':
                self.assertEqual((a.x, a.y), (b.x, b.y))
                self.assertTrue(planner.turn(a, b.yaw))
            else:
                self.assertAlmostEqual(angle(a.yaw-b.yaw), 0.0)
                shift = (b.x-a.x)*math.cos(a.yaw) + (b.y-a.y)*math.sin(a.yaw)
                self.assertGreater(shift if leg.action == 'forward' else -shift, 0.0)
                count = max(1, math.ceil(math.hypot(b.x-a.x, b.y-a.y)/0.12))
                for i in range(count+1):
                    self.assertTrue(planner.clear(Pose(a.x+(b.x-a.x)*i/count, a.y+(b.y-a.y)*i/count, a.yaw)))
        return route

    def test_shelves_and_stations(self):
        for rows, tiers, bays, width in ((2, 1, 20, 1.0), (3, 2, 60, 1.1), (4, 4, 200, 1.2)):
            model = Layout(rows, tiers, bays, aisle=width,
                           stations=(Station('A', 'near', 0), Station('B', 'far', rows)))
            planner = Planner(model)
            target = dict(kind='cage', row=1, tier=tiers, bay=bays)
            result = self.check_path(planner, Pose(2.0, width/2, 0.0), target)
            self.assertAlmostEqual(math.cos(result[-1].pose.yaw), -1.0)
            for name, start in (('A', result[-1].pose), ('B', Pose(-1.4, model.width/2, -0.5))):
                dock = self.check_path(planner, start, dict(kind='station', name=name))
                self.assertEqual(dock[-1].action, 'forward')
            exit_route = self.check_path(
                planner, model.station_pose(model.stations[0]),
                dict(kind='cage', row=model.row_count, tier=1, bay=2),
            )
            self.assertEqual(exit_route[1].action, 'reverse')
            self.assertAlmostEqual(math.cos(exit_route[-1].pose.yaw), 1.0)

    def test_numbering_from_large_hopper(self):
        target = dict(kind='cage', row=4, tier=2, bay=100)
        for end in ('near', 'far'):
            with self.subTest(head=end):
                model = Layout(2, 2, 100, stations=(Station('大料仓', end, 0),))
                goals = [model.cage_pose(row, 2, 1) for row in range(1, 5)]
                left_distances = [model.head_view(goal.x, goal.y)[1] for goal in goals]
                self.assertEqual(left_distances, sorted(left_distances))
                self.assertEqual(len(set(left_distances)), 4)
                for first in goals:
                    self.assertAlmostEqual(model.head_view(first.x, first.y)[0], model.pitch / 2)
                finish = model.target_pose(target)
                self.assertAlmostEqual(model.head_view(finish.x, finish.y)[0], 99.5 * model.pitch)
                self.assertAlmostEqual(finish.y, (model.aisle - WORK_SETBACK if end == 'near'
                                                  else model.width - model.aisle + WORK_SETBACK))
                self.assertAlmostEqual(math.cos(finish.yaw), 1.0 if end == 'near' else -1.0)
                self.check_path(Planner(model), model.station_pose(model.stations[0]), target)

    def test_legacy_cage_address(self):
        request = dict(kind='cage', row=2, face='north', tier=2, bay=100)
        near = Layout(2, 2, 100)
        far = Layout(2, 2, 100, stations=(Station('大料仓', 'far', 0),))
        self.assertEqual(near.target_pose(request), far.target_pose(request))
        self.assertEqual(near.target_pose(request), near.cage_pose(1, 2, 100))
        self.assertEqual(far.target_pose(request), far.cage_pose(4, 2, 1))

    def test_recovery_from_narrow_aisle(self):
        model = Layout(4, 4, 200, aisle=1.0, stations=(Station('B', 'far', 4),))
        self.check_path(Planner(model), Pose(39.6, 0.496, 0.014), dict(kind='station', name='B'))

    def test_input_errors(self):
        with self.assertRaises(ValueError):
            Layout(2, 5, 20)
        model = Layout()
        with self.assertRaises(ValueError):
            model.cage_pose(5, 2, 1)
        with self.assertRaises(ValueError):
            Planner(model).route(Pose(1.0, 2.0, 0.0), dict(kind='station', name='料仓 A'))


if __name__ == '__main__':
    unittest.main()
