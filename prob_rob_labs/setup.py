from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'prob_rob_labs'

launch_files = glob('launch/*_launch.py') + \
    glob('launch/*_launch.xml') + \
    glob('launch/*.yaml') + \
    glob('launch/*.yml')

data_files=[
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
    (os.path.join('share', package_name, 'config'),
     glob('config/*.yaml') + glob('config/*.json')),
    (os.path.join('share', package_name, 'launch'), launch_files),
]

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(where='src', exclude=['test']),
    package_dir={'': 'src'},
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ilija Hadzic',
    maintainer_email='ih2435@columbia.edu',
    description='Prob Rob Labs',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'open_and_pass_door = open_and_pass_door.open_and_pass_door:main',
            'open_and_pass_doo = open_and_pass_doo.open_and_pass_doo:main',
            'gz_twist_publisher = gz_twist_publisher.gz_twist_publisher:main',
            'image_mean_feature_x = image_mean_feature_x.image_mean_feature_x:main',
            'flaky_door_opener = flaky_door_opener.flaky_door_opener:main',
            'gz_pose_publisher = gz_pose_publisher.gz_pose_publisher:main',
            'cmd_vel_noise_injector = cmd_vel_noise_injector.cmd_vel_noise_injector:main',
            'feature_mean_counter = feature_mean_counter.feature_mean_counter:main',
            'ekf_odom = ekf_odom.ekf_odom:main',
            'ekf_localization = ekf_localization.ekf_localization:main',
            'ekf_error = ekf_localization.ekf_error:main',
            'map_odom_tf = ekf_localization.map_odom_tf:main',
        ],
    }
)
