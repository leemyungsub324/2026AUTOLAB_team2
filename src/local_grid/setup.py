from setuptools import find_packages, setup

package_name = 'local_grid'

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
    description='LiDAR와 카메라 테이프를 합친 360° 가상 스캔 (/scan_int)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'local_grid_node = local_grid.local_grid_node:main',
        ],
    },
)
