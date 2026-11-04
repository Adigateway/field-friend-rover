from setuptools import setup

package_name = 'gps_waypoints'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aditya',
    maintainer_email='adigateway@gmail.com',
    description='Record GPS waypoints by driving, then follow them autonomously',
    license='MIT',
    entry_points={
        'console_scripts': [
            'waypoint_recorder = gps_waypoints.waypoint_recorder:main',
            'waypoint_follower = gps_waypoints.waypoint_follower:main',
        ],
    },
)
