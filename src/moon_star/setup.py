import os
from glob import glob
from setuptools import setup

package_name = 'moon_star'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (os.path.join('share', package_name, 'models', 'deck_robot'), glob('models/deck_robot/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Asya Karatepe',
    maintainer_email='asya.krtp06@gmail.com',
    description='Moon and star drawing on a ship deck in Gazebo',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'crescent_node = moon_star.crescent_node:main',
            'star_node = moon_star.star_node:main',
        ],
    },
)
