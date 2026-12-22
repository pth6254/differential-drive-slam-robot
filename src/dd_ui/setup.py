from setuptools import find_packages, setup

package_name = 'dd_ui'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/web', ['web/index.html']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pth6254',
    maintainer_email='117342307+pth6254@users.noreply.github.com',
    description='브라우저로 실차를 조작하는 웹 화면',
    license='Apache-2.0',
    entry_points={'console_scripts': ['web_ui = dd_ui.web_ui:main']},
)
