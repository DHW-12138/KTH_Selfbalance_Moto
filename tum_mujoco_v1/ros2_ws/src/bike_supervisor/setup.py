from setuptools import find_packages, setup


package_name = 'bike_supervisor'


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
    description='Safety supervisor and operating-mode state machine.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'supervisor_node = bike_supervisor.supervisor_node:main',
        ],
    },
)
