from setuptools import find_packages, setup

package_name = 'trc_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ryo Shimano',
    maintainer_email='richiesss@users.noreply.github.com',
    description='シミュレーター（にせのセンサー・車体・フィールド）と、表示・試験用のノード',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'fake_sensors_node = trc_sim.fake_sensors_node:main',
            'path_publisher_node = trc_sim.path_publisher_node:main',
            'position_error_node = trc_sim.position_error_node:main',
            'scripted_driver_node = trc_sim.scripted_driver_node:main',
        ],
    },
)
