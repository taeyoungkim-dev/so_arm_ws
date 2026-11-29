"""학습·평가 스크립트 공통 유틸."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import yaml

_PKG_ROOT = Path(__file__).resolve().parents[1]


def pkg_root() -> Path:
    return _PKG_ROOT


def config_path(name: str) -> Path:
    path = _PKG_ROOT / 'config' / name
    if path.is_file():
        return path
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('so_arm_rl')) / 'config' / name


def load_yaml(path: str | Path) -> dict[str, Any]:
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


def runs_dir(run_name: str) -> Path:
    d = _PKG_ROOT / 'runs' / run_name
    d.mkdir(parents=True, exist_ok=True)
    return d


def write_json(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')


def evaluate_policy(env, model, seeds: list[int], *, deterministic: bool) -> dict:
    """시드별 에피소드 평가. model=None 이면 action_space.sample()."""
    rows = []
    for seed in seeds:
        obs, info = env.reset(seed=int(seed))
        ep_reward = 0.0
        last_phase = info.get('phase', 'approach')
        success = False
        obj_err = info.get('obj_err', None)
        while True:
            if model is None:
                action = env.action_space.sample()
            else:
                action, _ = model.predict(obs, deterministic=deterministic)
            obs, reward, terminated, truncated, info = env.step(action)
            ep_reward += float(reward)
            last_phase = info.get('phase', last_phase)
            obj_err = info.get('obj_err', obj_err)
            success = bool(info.get('success', False))
            if terminated or truncated:
                break
        rows.append({
            'seed': int(seed),
            'success': success,
            'last_phase': last_phase,
            'obj_err': obj_err,
            'ep_reward': ep_reward,
        })
    n_ok = sum(1 for r in rows if r['success'])
    return {'episodes': rows, 'success_count': n_ok, 'success_total': len(rows)}
