from glob import glob
from setuptools import setup

package_name = 'odrive_motor_control'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='your name',
    maintainer_email='your@email.com',
    description='ODrive motor control node for Field Friend via USB',
    license='MIT',
    entry_points={
        'console_scripts': [
            'odrive_motor_controller = odrive_motor_control.odrive_motor_controller:main',
            'drive_distance = odrive_motor_control.drive_distance:main',
        ],
    },
)
