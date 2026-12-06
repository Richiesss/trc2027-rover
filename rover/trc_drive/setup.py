from glob import glob

from setuptools import find_packages, setup

package_name = 'trc_drive'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', ['config/drive.yaml', 'config/teleop.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ryo Shimano',
    maintainer_email='richiesss@users.noreply.github.com',
    description='走行モード管理・駆動指令の選択と、速度指令 → 左右の車輪の目標速度・車輪オドメトリ（Jetson 側）',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'base_driver_node = trc_drive.base_driver_node:main',
            'cmd_selector_node = trc_drive.cmd_selector_node:main',
            'drive_mode_node = trc_drive.drive_mode_node:main',
        ],
    },
)
