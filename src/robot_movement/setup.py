from setuptools import find_packages, setup

package_name = 'robot_movement'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', ['launch/manual_pick_demo.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='legionaire',
    maintainer_email='eniazi39@gmail.com',
    description='Manual direct-joint movement demo for the UR white chess robot.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'manual_pick_demo = robot_movement.manual_pick_demo:main',
        ],
    },
)
