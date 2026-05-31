from setuptools import setup

package_name = 'griffin_wiping'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='anwin',
    maintainer_email='anwin@todo.todo',
    description='UR5 wiping assignment',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # This is how ROS2 finds your nodes
            # format: 'command_name = package.filename:main_function'
            'ik_reachability = griffin_wiping.ik_reachability:main',
            'ik_reachability_via_service = griffin_wiping.ik_reachability_via_service:main',
            'ik_service = griffin_wiping.ik_service:main',
            'coverage_planner = griffin_wiping.coverage_planner:main',
            'force_controller = griffin_wiping.force_controller:main',
        ],
    },
)