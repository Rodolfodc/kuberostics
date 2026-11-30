from glob import glob

from setuptools import find_packages, setup

package_name = 'vacuum_dock'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/strategies', glob('strategies/*.yaml')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Rodolfo Dalla Costa',
    maintainer_email='rodolfo.dalla.costa@hotmail.com',
    description='Docking: strategy selection, pose estimator, monitor, stub (spec 012)',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'dock_pose_estimator = vacuum_dock.dock_pose_estimator_node:main',
        'dock_monitor = vacuum_dock.dock_monitor_node:main',
        'dock_stub = vacuum_dock.dock_stub_node:main',
        'dock_strategy_check = vacuum_dock.strategy_check:main',
    ]},
)
