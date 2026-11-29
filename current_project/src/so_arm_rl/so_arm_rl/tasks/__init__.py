"""작업 이름으로 작업 객체를 찾는다."""
from __future__ import annotations

from typing import Any

from so_arm_rl.tasks.base import BaseTask
from so_arm_rl.tasks.pick_place import PickPlaceTask
from so_arm_rl.tasks.stack import StackTask

_REGISTRY = {
    'pick_place': PickPlaceTask,
    'stack': StackTask,
}


def get_task(name: str, thresholds: dict | None = None, reward_weights: dict | None = None) -> BaseTask:
    if name not in _REGISTRY:
        raise KeyError(f'알 수 없는 작업: {name}. 가능: {sorted(_REGISTRY)}')
    return _REGISTRY[name](thresholds=thresholds, reward_weights=reward_weights)
