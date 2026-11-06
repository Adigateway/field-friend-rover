from glob import glob

from setuptools import setup

package_name = 'vineyard_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    package_data={package_name: ['web/*.html']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aditya',
    maintainer_email='adigateway@gmail.com',
    description='Lightweight 2D vineyard simulator for developing navigation without the robot',
    license='MIT',
    entry_points={
        'console_scripts': [
            'sim_node = vineyard_sim.sim_node:main',
            'standalone = vineyard_sim.standalone:main',
            'make_vineyard = vineyard_sim.make_vineyard:main',
        ],
    },
)
