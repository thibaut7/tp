from setuptools import setup

package_name = 'tp3_doorway_localizer'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/tp3_doorway_localizer']),
        ('share/tp3_doorway_localizer', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TP3 Instructor',
    maintainer_email='instructor@example.org',
    description='TP3 ROS 2 practical',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'doorway_localizer = tp3_doorway_localizer.doorway_localizer:main',
        ],
    },
)
