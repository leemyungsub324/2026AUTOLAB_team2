from setuptools import find_packages, setup

package_name = 'perception'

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
    description='스캔 정규화, 카메라 차선 검출, waypoint 모델 추론',
    license='MIT',
    entry_points={
        'console_scripts': [
            'scan_filter_node = perception.scan_filter_node:main',
            'lane_detector_node = perception.lane_detector_node:main',
            'lane_model_node = perception.lane_model_node:main',
            'exposure_node = perception.exposure_node:main',
        ],
    },
)
