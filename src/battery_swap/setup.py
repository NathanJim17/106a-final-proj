from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'battery_swap'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'gui'),
            glob('gui/*.gif')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aditya Pawar',
    maintainer_email='apawar@berkeley.edu',
    description='Battery swap station package',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'main = battery_swap.main:main',
            'tf = battery_swap.static_tf_transform:main',
            'gui = battery_swap.gui:main',
        ],
    },
)
