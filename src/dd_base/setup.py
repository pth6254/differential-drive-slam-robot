from glob import glob

from setuptools import find_packages, setup

package_name = 'dd_base'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/udev', glob('udev/*.rules')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pth6254',
    maintainer_email='117342307+pth6254@users.noreply.github.com',
    description='실차 베이스 드라이버 (Waveshare General Driver for Robots, ESP32)',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'base_driver = dd_base.base_driver:main',
            'serial_probe = dd_base.serial_probe:main',
            'ld_lidar = dd_base.ld_lidar:main',
            'yd_lidar = dd_base.yd_lidar:main',
        ],
    },
)
