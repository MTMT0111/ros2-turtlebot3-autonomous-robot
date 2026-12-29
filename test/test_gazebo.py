"""Check Gazebo trial inputs offline with PyYAML and no ROS installation."""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from xml.etree import ElementTree

import yaml

from experiments.gazebo import scene
from my_robot.frontiers import FREE, UNKNOWN
from my_robot.map_report import Grid


class TestGazeboScene(unittest.TestCase):
    """Exercise the boundary between saved-map planning and simulator inputs."""

    def test_trial_candidates(self):
        """All three budgets start at the same cell center in the saved map frame."""
        for budget, cell, target, count in [
            (1.25, [32, 32], [0.355, -0.905], 9),
            (2.30, [32, 89], [0.355, 1.945], 14),
            (4.30, [79, 18], [2.705, -1.605], 17),
        ]:
            with self.subTest(budget=budget):
                plan = scene.candidate(budget)
                self.assertEqual(plan['budget_m'], budget)
                self.assertAlmostEqual(plan['grid_path_m'], budget)
                self.assertEqual(plan['cell'], cell)
                self.assertEqual(plan['visible'], count)
                for key, expected in [('start', [0.005, -0.005]), ('target', target)]:
                    self.assertEqual([round(v, 6) for v in plan[key]], expected)

    def test_insufficient_budget(self):
        """The first view of the unknown cell needs two steps along the middle row."""
        grid = Grid(7, 3, 0.2, [FREE] * 21, (0, 0, 0))
        grid.data[13] = UNKNOWN
        with (patch.object(scene, 'load_map', return_value=grid),
              patch.object(scene, 'START', (1, 1))):
            with self.assertRaisesRegex(ValueError, 'No reachable observation point'):
                scene.candidate(0.39)
            self.assertEqual(scene.candidate(0.4)['cell'], [3, 1])

    def test_local_world_and_spawn_offset(self):
        """Keep the pillars and drive plugin while replacing online models with a floor."""
        with TemporaryDirectory() as folder:
            share = Path(folder)
            world = share / 'worlds/turtlebot3_world.world'
            model = share / 'models/turtlebot3_burger/model.sdf'
            world.parent.mkdir()
            model.parent.mkdir(parents=True)
            world.write_text(
                '<sdf><world name="test">'
                '<include><uri>model://ground_plane</uri></include>'
                '<include><uri>model://sun</uri></include>'
                '<include><uri>model://turtlebot3_world</uri></include>'
                '</world></sdf>', encoding='utf-8')
            model.write_text(
                '<sdf><model name="burger"><pose>0 0 0 0 0 0</pose>'
                '<plugin name="drive" filename="libgazebo_ros_diff_drive.so"/>'
                '</model></sdf>', encoding='utf-8')
            output = share / 'trial.world'
            scene.make_world(share, [0.005, -0.005], output)
            result = ElementTree.parse(output).find('world')
            self.assertEqual([u.text for u in result.findall('include/uri')],
                             ['model://turtlebot3_world'])
            floor = result.find("model[@name='floor']")
            self.assertEqual(floor.findtext('static'), 'true')
            self.assertEqual(floor.findtext('link/collision/geometry/plane/normal'), '0 0 1')
            burger, = result.findall("model[@name='burger']")
            self.assertEqual(burger.find('plugin').get('filename'), 'libgazebo_ros_diff_drive.so')
            pose = [float(v) for v in burger.findtext('pose').split()]
            self.assertEqual(pose, [-1.995, -0.505, 0.01, 0, 0, 0])
            self.assertEqual(ElementTree.parse(model).findtext('model/pose'), '0 0 0 0 0 0')

    def test_burger_navigation_overrides(self):
        """Limit speed and spacing without replacing plugin choices or unrelated settings."""
        with TemporaryDirectory() as folder:
            defaults = Path(folder) / 'defaults.yaml'
            output = Path(folder) / 'params.yaml'
            defaults.write_text(
                'local_costmap: {local_costmap: {ros__parameters: {robot_radius: 0.22}}}\n'
                'global_costmap: {global_costmap: {ros__parameters: {robot_radius: 0.22}}}\n'
                'controller_server:\n'
                '  ros__parameters:\n'
                '    general_goal_checker: {xy_goal_tolerance: 0.25}\n'
                '    FollowPath: {max_vel_x: 0.26, plugin: dwb_core::DWBLocalPlanner}\n'
                '    progress_checker: {movement_time_allowance: 10.0}\n'
                'planner_server:\n'
                '  ros__parameters:\n'
                '    GridBased: {allow_unknown: true, tolerance: 0.5}\n', encoding='utf-8')
            original = defaults.read_bytes()
            scene.make_params(defaults, output)
            params = yaml.safe_load(output.read_text(encoding='utf-8'))
            self.assertEqual(defaults.read_bytes(), original)
            for key in ('local_costmap', 'global_costmap'):
                self.assertEqual(params[key][key]['ros__parameters']['robot_radius'], 0.15)
            controller = params['controller_server']['ros__parameters']
            self.assertEqual(controller['general_goal_checker'],
                             {'xy_goal_tolerance': 0.10, 'yaw_goal_tolerance': 0.20})
            self.assertEqual(controller['FollowPath'], {
                'plugin': 'dwb_core::DWBLocalPlanner', 'xy_goal_tolerance': 0.10,
                'max_vel_x': 0.20, 'max_speed_xy': 0.20,
            })
            self.assertEqual(controller['progress_checker'],
                             {'movement_time_allowance': 10.0, 'required_movement_radius': 0.15})
            planner = params['planner_server']['ros__parameters']['GridBased']
            self.assertEqual(planner, {'allow_unknown': False, 'tolerance': 0.05})
            scene.make_params(defaults, output, 0.03)
            strict = yaml.safe_load(output.read_text(encoding='utf-8'))
            for plugin in ('general_goal_checker', 'FollowPath'):
                controller[plugin]['xy_goal_tolerance'] = 0.03
            self.assertEqual(strict, params)
            with self.assertRaises(ValueError):
                scene.make_params(defaults, output, 0)
