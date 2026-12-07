from setuptools import setup

package_name = 'failure_aware_monitors'
setup(
    name=package_name, version='1.1.0', packages=[package_name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                ('share/' + package_name, ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='failure_aware', maintainer_email='dev@example.com',
    description='Independent failure detectors: trajectory deviation and dynamic obstacles',
    license='Apache-2.0', tests_require=['pytest'],
    entry_points={'console_scripts': [
        'deviation_monitor_node = failure_aware_monitors.deviation_monitor_node:main',
        'dynamic_obstacle_monitor_node = failure_aware_monitors.dynamic_obstacle_monitor_node:main',
        'monitors_node = failure_aware_monitors.monitors_node:main',
    ]},
)
