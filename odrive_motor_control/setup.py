from setuptools import setup

package_name = 'odrive_motor_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='your name',
    maintainer_email='your@email.com',
    description='ODrive motor control node for Field Friend via USB',
    license='MIT',
    entry_points={
        'console_scripts': [
            'odrive_motor_controller = odrive_motor_control.odrive_motor_controller:main',
        ],
    },
)

