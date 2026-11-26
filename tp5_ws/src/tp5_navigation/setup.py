from setuptools import setup

package_name = 'tp5_navigation'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/tp5.launch.py']),
        ('share/' + package_name, ['README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TP5 Instructor',
    maintainer_email='instructor@example.org',
    description='Transient occupancy grid and A-star navigation',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'local_mapper = tp5_navigation.local_mapper:main',
            'planner = tp5_navigation.planner:main',
        ],
    },
)
