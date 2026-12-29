"""Prepare the nine-pillar world and fixed navigation settings for the Burger."""

from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

from my_robot.map_report import load_map
from my_robot.viewpoints import plan_views

MAP = Path('maps/my_map_trinary.yaml').resolve()
OFFSET = (2.0, 0.5)  # world-referenced odom to saved map, metres
START = (25, 50)


def candidate(limit):
    """Select the same cell as the offline budget experiment."""
    grid = load_map(MAP)
    plan = plan_views(grid, START, 0.15, 0.60, limit)
    if not plan.path:
        raise ValueError('No reachable observation point for this budget')
    goal = plan.path[-1]
    return {
        'budget_m': limit, 'grid_path_m': (len(plan.path) - 1) * grid.resolution,
        'start': grid.map_xy(plan.path[0]), 'target': grid.map_xy(goal),
        'cell': [goal % grid.width, goal // grid.width], 'visible': len(plan.visible[goal]),
    }


def make_world(share, start, output):
    """Use the installed ROBOTIS world, adding the Burger before starting gzserver."""
    tree = ET.parse(share / 'worlds/turtlebot3_world.world')
    world = tree.find('world')
    # Use a local plane. Neither lighting nor the online Gazebo model database is needed.
    for include in world.findall('include'):
        if include.findtext('uri') in ('model://sun', 'model://ground_plane'):
            world.remove(include)
    world.append(ET.fromstring("""
      <model name="floor"><static>true</static><link name="floor">
        <collision name="plane"><geometry><plane><normal>0 0 1</normal>
          <size>100 100</size></plane></geometry></collision>
      </link></model>"""))
    burger = ET.parse(share / 'models/turtlebot3_burger/model.sdf').find('model')
    x, y = (a - b for a, b in zip(start, OFFSET))
    burger.find('pose').text = f'{x} {y} 0.01 0 0 0'
    world.append(burger)
    tree.write(output, encoding='utf-8', xml_declaration=True)


def make_params(defaults, output, xy_tolerance=0.10):
    """Change motion limits, footprint and goal checks explicitly for this experiment."""
    if xy_tolerance not in (0.03, 0.10):
        raise ValueError('Choose the 0.03 or 0.10 metre trial condition')
    params = yaml.safe_load(defaults.read_text(encoding='utf-8'))
    for name in ('local_costmap', 'global_costmap'):
        params[name][name]['ros__parameters']['robot_radius'] = 0.15
    controller = params['controller_server']['ros__parameters']
    controller['general_goal_checker'].update(xy_goal_tolerance=xy_tolerance, yaw_goal_tolerance=0.20)
    controller['FollowPath'].update(xy_goal_tolerance=xy_tolerance, max_vel_x=0.20, max_speed_xy=0.20)
    controller['progress_checker'].update(required_movement_radius=0.15)
    params['planner_server']['ros__parameters']['GridBased'].update(
        allow_unknown=False, tolerance=0.05)
    output.write_text(yaml.safe_dump(params, sort_keys=False), encoding='utf-8')
