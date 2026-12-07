from setuptools import setup

package_name = 'failure_aware_sim_scenarios'
setup(
    name=package_name, version='1.1.0', packages=[package_name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                ('share/' + package_name, ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='failure_aware', maintainer_email='dev@example.com',
    description='Simulation-only gripper emulation and failure injection', license='Apache-2.0',
    entry_points={'console_scripts': [
        'suction_gripper_sim = failure_aware_sim_scenarios.suction_gripper_sim:main',
        'failure_injector = failure_aware_sim_scenarios.failure_injector:main',
        'scenario_runner = failure_aware_sim_scenarios.scenario_runner:main',
    ]},
)
