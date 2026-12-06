import math
from pathlib import Path
import runpy

from launch import LaunchContext
from launch.actions import IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
import pytest

ROOT = Path(__file__).resolve().parents[3]


@pytest.mark.parametrize('enabled', ['true', 'false'])
def test_task_and_supervisor_receive_same_motion_choice(enabled):
    task = runpy.run_path(str(ROOT / 'src/competition_bringup/launch/competition_task.launch.py'))
    description = task['generate_launch_description']()
    context = LaunchContext()
    context.launch_configurations['enable_motion'] = enabled
    include = next(e for e in description.entities if isinstance(e, IncludeLaunchDescription))
    flag = dict(include.launch_arguments)['enable_motion']
    assert perform_substitutions(context, normalize_to_list_of_substitutions(flag)) == enabled
    pusher = next(e for e in description.entities if isinstance(e, Node))
    assert pusher.condition.evaluate(context) == (enabled == 'true')


def test_rotated_cube_can_cross_zone_edge_even_if_center_passes_old_score():
    monitor = runpy.run_path(str(ROOT / 'scripts/competition_trial_monitor.py'))
    q = {'z': math.sin(math.pi/8), 'w': math.cos(math.pi/8)}
    hx, hy = monitor['footprint_half_extents'](q)
    assert (hx, hy) == pytest.approx((.09 * math.sqrt(2),) * 2)
    assert .19 + .09 < .30 < .19 + hx
