from setuptools import find_packages, setup

package_name = 'local_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Myungsub Lee',
    maintainer_email='leemyungsub@hanyang.ac.kr',
    description='LiDAR 반응형 계획: gap, wall, dwa(+코스 기억) 목표점',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gap_planner_node = local_planner.gap_planner_node:main',
            'wall_planner_node = local_planner.wall_planner_node:main',
            'dwa_planner_node = local_planner.dwa_planner_node:main',
        ],
    },
)
