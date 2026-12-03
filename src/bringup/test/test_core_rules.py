"""CLAUDE.md 규칙 1을 코드로 검사한다: core/ 는 numpy와 OpenCV만 쓴다."""
import ast
import pathlib
import sys

import pytest

SRC = pathlib.Path(__file__).parents[2]
CORE_FILES = sorted(
    path for package in ('perception', 'local_planner', 'control', 'mode_manager')
    for path in (SRC / package / package / 'core').glob('*.py'))
# 같은 레포의 core 는 서로 가져다 써도 된다.
ALLOWED_PROJECT = ('perception.core', 'local_planner.core', 'control.core', 'mode_manager.core')
ALLOWED_THIRD_PARTY = {'numpy', 'cv2'}


def imported_modules(path):
    for node in ast.walk(ast.parse(path.read_text(encoding='utf-8'))):
        if isinstance(node, ast.Import):
            yield from (alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            yield node.module


def test_core_files_exist():
    assert len(CORE_FILES) >= 10


@pytest.mark.parametrize('path', CORE_FILES, ids=lambda p: p.name)
def test_core_imports_only_numpy_opencv_and_stdlib(path):
    for module in imported_modules(path):
        top_level = module.split('.')[0]
        allowed = (
            module.startswith(ALLOWED_PROJECT)
            or top_level in ALLOWED_THIRD_PARTY
            or top_level in sys.stdlib_module_names)
        assert allowed, f'{path.name}: core에서 {module} 을 import 할 수 없다'
