from setuptools import find_packages, setup


package_name = 'bike_drivers'


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='autoliv',
    maintainer_email='autoliv@example.com',
    description='No-motion hardware mock for motorcycle integration tests.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'integration_mock_node = bike_drivers.integration_mock_node:main',
        ],
    },
)
