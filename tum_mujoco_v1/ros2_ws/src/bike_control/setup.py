from glob import glob
from setuptools import find_packages, setup


package_name = 'bike_control'


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='autoliv',
    maintainer_email='autoliv@example.com',
    description='Fail-closed LQI balance controller for the self-balancing motorcycle.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'balance_controller_node = bike_control.balance_controller_node:main',
        ],
    },
)
