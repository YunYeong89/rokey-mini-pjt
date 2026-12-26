from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
CONFIG = yaml.safe_load((ROOT / 'config/nav2_rc.yaml').read_text())


def params(node):
    return CONFIG[node]['ros__parameters']


def test_speed_limit_and_no_reverse():
    follow = params('controller_server')['FollowPath']
    smoother = params('velocity_smoother')
    assert follow['max_vel_x'] == follow['max_speed_xy'] == 0.15
    assert follow['min_vel_x'] == 0.0
    assert smoother['max_velocity'][0] == 0.15
    assert smoother['min_velocity'][0] == 0.0


def test_backup_removed_everywhere():
    behavior = params('behavior_server')
    assert 'backup' not in behavior and 'backup' not in behavior['behavior_plugins']
    trees = list((ROOT / 'behavior_trees').glob('*.xml'))
    assert len(trees) == 2
    for tree in trees:
        assert '<BackUp' not in tree.read_text()
        assert '<Spin' in tree.read_text()
