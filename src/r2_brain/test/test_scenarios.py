"""Run tester scenarios headless and check the tree's decisions.

No ROS needed: r2_brain.tester stubs rclpy. Each scenario runs in real time,
so this file takes ~30 s.
"""
import dataclasses

import pytest

py_trees = pytest.importorskip('py_trees')
pytest.importorskip('rich')
tester = pytest.importorskip('r2_brain.tester')


def _run(name, duration_s=None):
    py_trees.blackboard.Blackboard.clear()
    sc = tester.SCENARIOS[name]
    if duration_s is not None:
        sc = dataclasses.replace(sc, duration_s=duration_s)
    t = tester.Tester(sc, dashboard=False, tick_hz=30.0, sim_place_delay_s=0.5)
    t.run()
    return t._node.cmd_log


def _placements(cmds):
    return [c for c in cmds if 'PLACE' in str(c.get('cmd', '')).upper()]


def test_attack_basic_places_whole_inventory():
    cmds = _run('attack_basic', duration_s=10.0)
    assert len(_placements(cmds)) >= len(tester.SCENARIOS['attack_basic'].initial_inventory)


def test_win_diagonal_places_middle_slot():
    cmds = _run('win_diagonal', duration_s=6.0)
    placed = _placements(cmds)
    assert placed, 'tree never placed a KFS'
    assert any(str(c.get('slot', c.get('slot_num', ''))) == '5' for c in placed), placed
