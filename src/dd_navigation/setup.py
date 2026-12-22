from setuptools import find_packages, setup

package_name = 'dd_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pth6254',
    maintainer_email='117342307+pth6254@users.noreply.github.com',
    description='Go-to-Goal P제어 이동 노드 (토픽 방식, action server/client)',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'go_to_goal_topic = dd_navigation.go_to_goal_topic:main',
            'go_to_goal_action_server = dd_navigation.go_to_goal_action_server:main',
            'go_to_goal_action_client = dd_navigation.go_to_goal_action_client:main',
            'zones = dd_navigation.zones:main',
        ],
    },
)
