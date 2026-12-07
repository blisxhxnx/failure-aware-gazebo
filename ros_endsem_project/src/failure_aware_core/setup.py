from setuptools import setup

package_name = 'failure_aware_core'
setup(
    name=package_name, version='1.1.0', packages=[package_name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                ('share/' + package_name, ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='failure_aware', maintainer_email='dev@example.com',
    description='Supervisor and shared utilities', license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'supervisor_node = failure_aware_core.supervisor_node:main',
        'run_task = failure_aware_core.run_task:main',
    ]},
)
