"""ROS 도메인 설정이 launch, 스크립트, 문서에서 어긋나지 않는지 검사한다.

도메인이 하나라도 다르면 오류 없이 토픽만 안 보여서 원인을 찾기 어렵다.
"""
import pathlib
import re

import pytest

from bringup.domain import ROS_DOMAIN_ID

REPO = pathlib.Path(__file__).parents[3]
NOT_OURS = {'.git', 'bags', 'build', 'external', 'install', 'log'}
EXPORT = f'export ROS_DOMAIN_ID={ROS_DOMAIN_ID}'
SHELL_BLOCK = re.compile(r'```(?:bash|sh)\n(.*?)```', re.DOTALL)


def markdown_files():
    return sorted(
        path for path in REPO.rglob('*.md')
        if not NOT_OURS & set(path.relative_to(REPO).parts))


def test_domain_is_the_team_number():
    assert ROS_DOMAIN_ID == '2'


@pytest.mark.parametrize('launch_file', ['stack.launch.py', 'drivers.launch.py'])
def test_launch_files_set_the_domain(launch_file):
    text = (REPO / 'src' / 'bringup' / 'launch' / launch_file).read_text(encoding='utf-8')
    assert "SetEnvironmentVariable('ROS_DOMAIN_ID', ROS_DOMAIN_ID)" in text


@pytest.mark.parametrize('script', ['record_bag.sh', 'setup.sh'])
def test_scripts_use_the_same_domain(script):
    text = (REPO / 'scripts' / script).read_text(encoding='utf-8')
    assert EXPORT in text


def test_fullstack_guide_exists():
    assert (REPO / 'FULLSTACK.md').is_file()


@pytest.mark.parametrize('path', markdown_files(), ids=lambda p: p.name)
def test_docs_with_ros_commands_mention_the_domain(path):
    text = path.read_text(encoding='utf-8')
    if 'ros2 ' in text:
        assert EXPORT in text, f'{path.name}: ROS 명령이 있는데 {EXPORT} 가 없다'


@pytest.mark.parametrize('path', markdown_files(), ids=lambda p: p.name)
def test_every_shell_block_with_ros_commands_sets_the_domain(path):
    # 복사해서 바로 실행하는 명령 묶음이므로, 묶음마다 export 가 있어야 한다.
    for block in SHELL_BLOCK.findall(path.read_text(encoding='utf-8')):
        if 'ros2 ' in block:
            assert EXPORT in block, f'{path.name}: export 가 없는 명령 묶음:\n{block}'
