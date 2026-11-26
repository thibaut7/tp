from setuptools import setup

package_name = 'tp3_doorway_crossing'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/tp3_doorway_crossing']),
        ('share/tp3_doorway_crossing', ['package.xml']),
        ('share/tp3_doorway_crossing/launch', ['launch/tp3.launch.py']),
        ('share/tp3_doorway_crossing', ['README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TP3 Instructor',
    maintainer_email='instructor@example.org',
    description='TP3 ROS 2 practical',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'doorway_crossing = tp3_doorway_crossing.doorway_crossing:main',
        ],
    },
)
