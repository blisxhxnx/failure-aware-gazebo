from setuptools import setup

package_name = 'failure_aware_benchmarks'
setup(
    name=package_name, version='1.1.0', packages=[package_name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                ('share/' + package_name, ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='failure_aware', maintainer_email='dev@example.com',
    description='Benchmarks: A* vs LPA* replanning, scenario metrics with/without recovery, plots',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'benchmark_runner = failure_aware_benchmarks.planning_benchmark:main',
        'plot_benchmarks = failure_aware_benchmarks.plot_benchmarks:main',
    ]},
)
