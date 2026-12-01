import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'go1_route_nav'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Gabriele Barletta',
    maintainer_email='gabriele.barletta03@gmail.com',
    description='Fixed-route navigation for the Unitree Go1 Air with Nav2 (stop & wait at obstacles)',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'route_follower = go1_route_nav.route_follower:main',
            'route_recorder = go1_route_nav.route_recorder:main',
        ],
    },
)
