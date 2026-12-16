from glob import glob

from setuptools import setup

package_name = 'traffic_reactive'

setup(
    name=package_name,
    version='2.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.world')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/models/marin_bot', glob('models/marin_bot/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kelompok Marin Kitagawa',
    maintainer_email='marinkitagawa@example.com',
    description='Robot reaktif lampu lalu lintas & panah arah di Gazebo Harmonic (ROS 2 Jazzy)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'perception_node = traffic_reactive.perception_node:main',
            'behavior_node = traffic_reactive.behavior_node:main',
            'safety_node = traffic_reactive.safety_node:main',
            'traffic_light_controller = traffic_reactive.traffic_light_controller:main',
        ],
    },
)
