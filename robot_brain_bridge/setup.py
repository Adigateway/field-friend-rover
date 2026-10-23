from setuptools import setup

package_name = 'robot_brain_bridge'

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
    description='Reads the Zauberzeug Robot Brain (Lizard) status and publishes the e-stop to ROS 2',
    license='MIT',
    entry_points={
        'console_scripts': [
            'robot_brain_bridge = robot_brain_bridge.robot_brain_bridge:main',
        ],
    },
)
