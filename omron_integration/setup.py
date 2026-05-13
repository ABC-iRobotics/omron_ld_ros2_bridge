import os
from glob import glob
from setuptools import setup

package_name = 'omron_integration'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Ez a sor gondoskodik a launch fájl telepítéséről:
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        # Ezt az EGY SORT add hozzá ide:
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bozsi',
    maintainer_email='bozsi@todo.todo',
    description='Omron LD-90x Bridge for ROS 2',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Ez a sor adja ki a terminálos parancsot:
            'bridge_node = omron_integration.omron_bridge:main',
        ],
    },
)