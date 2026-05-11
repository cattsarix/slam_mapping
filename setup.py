from glob import glob

from setuptools import setup

package_name = 'slam_mapping'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='a',
    maintainer_email='yabttu@gmail.com',
    description='Live D435i RGB-D + IMU mapping with RTAB-Map.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': []},
)
