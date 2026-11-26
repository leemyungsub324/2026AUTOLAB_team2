from setuptools import find_packages, setup

package_name = 'control'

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
    description='wall follow, gap follow, lane follow 제어기',
    license='MIT',
    entry_points={
        'console_scripts': [
            'wall_follow_node = control.wall_follow_node:main',
            'gap_follow_node = control.gap_follow_node:main',
            'lane_follow_node = control.lane_follow_node:main',
            'track_follow_node = control.track_follow_node:main',
        ],
    },
)
