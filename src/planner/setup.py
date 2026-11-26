from glob import glob

from setuptools import find_packages, setup

package_name = 'planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Myungsub Lee',
    maintainer_email='leemyungsub@hanyang.ac.kr',
    description='글로벌 경로: 지도 → 레이스라인 (오프라인), 경로 발행, 측위 품질',
    license='MIT',
    entry_points={
        'console_scripts': [
            'plan_raceline = planner.plan_raceline:main',
            'global_path_node = planner.global_path_node:main',
            'loc_quality_node = planner.loc_quality_node:main',
        ],
    },
)
