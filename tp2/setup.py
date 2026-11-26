from setuptools import find_packages, setup

package_name = 'tp2'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='turtlebot',
    maintainer_email='todo@todo.todo',
    description='TP2 Braitenberg vehicles',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'braitenberg_vehicle = tp2.braitenberg_vehicle:main',
        ],
    },
)
