import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'vacuum_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.xml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Rodolfo Dalla Costa',
    maintainer_email='rodolfo.dalla.costa@hotmail.com',
    description='Launch files and configuration of the system',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'lifecycle_sequencer = vacuum_bringup.sequencer_node:main',
        'dummy_lifecycle_node = vacuum_bringup.dummy_lifecycle_node:main',
    ]},
)
