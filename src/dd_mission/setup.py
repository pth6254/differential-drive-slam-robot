from setuptools import find_packages, setup

package_name = 'dd_mission'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/mission.yaml', 'config/mission_outdoor.yaml', 'config/mission_real.yaml',
                                                'config/parking.yaml', 'config/parking_real.yaml']),
        ('share/' + package_name + '/launch', ['launch/mission.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pth6254',
    maintainer_email='117342307+pth6254@users.noreply.github.com',
    description='dd 로봇 테이블 순회 미션 (실습 2~5)',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mission_action_client = dd_mission.mission_action_client:main',
            'mission_ui = dd_mission.mission_ui:main',
            'parking_controller = dd_mission.parking_controller:main',
            'record_table = dd_mission.record_table:main',
        ],
    },
)
