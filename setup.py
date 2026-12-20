import os
from glob import glob
from setuptools import setup

package_name = 'rover_ball_tracker'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, package_name + '.ml',
              package_name + '.tf_model'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sam',
    maintainer_email='sfugarino2@gmail.com',
    description='Autonomous soccer ball locator using RealSense + MAVROS',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ball_detector = rover_ball_tracker.ball_detector_node:main',
            'rover_controller = rover_ball_tracker.rover_controller_node:main',
            'ball_detector_tf = rover_ball_tracker.tf_model.tf_ball_detector_node:main',
            'ball_detector_model = rover_ball_tracker.ml.model_ball_detector_node:main',
        ],
    },
)
