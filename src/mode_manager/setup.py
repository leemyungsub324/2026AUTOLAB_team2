from setuptools import find_packages, setup

package_name = 'mode_manager'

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
    description='주행 모드 선택과 AEB. /drive 를 내보내는 유일한 노드',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mode_manager_node = mode_manager.mode_manager_node:main',
            'joy_toggle = mode_manager.joy_toggle_node:main',
        ],
    },
)
