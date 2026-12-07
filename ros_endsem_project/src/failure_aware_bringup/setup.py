import os
from glob import glob
from setuptools import setup

package_name = 'failure_aware_bringup'


def tree(d):
    return [(os.path.join('share', package_name, d), glob(os.path.join(d, '*.*')))]


setup(
    name=package_name,
    version='1.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ] + tree('launch') + tree('config') + tree('urdf') + tree('worlds') + tree('rviz') + tree('meshes'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='failure_aware',
    maintainer_email='dev@example.com',
    description='Bringup for the failure-aware myCobot 280 Pi system',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'build_world = failure_aware_bringup.world_builder:main',
            'check_srdf = failure_aware_bringup.check_srdf:main',
            'dashboard = failure_aware_bringup.dashboard:main',
            'verify_integration = failure_aware_bringup.verify_integration:main',
        ],
    },
)
