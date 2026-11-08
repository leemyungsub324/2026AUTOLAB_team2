"""mode_manager 테스트가 같이 쓰는 파라미터. 실제 값인 safe.yaml 을 그대로 읽는다."""
import pathlib

import yaml

from mode_manager.core.manager import ManagerParams

_SAFE_YAML = pathlib.Path(__file__).parents[2] / 'bringup' / 'config' / 'safe.yaml'


def make_params(**overrides):
    with open(_SAFE_YAML) as f:
        values = yaml.safe_load(f)['mode_manager']['ros__parameters']
    values.update(overrides)
    return ManagerParams(**values)
