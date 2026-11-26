from setuptools import setup

package_name = 'tp5_mini_move_base'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TP5 Instructor',
    maintainer_email='instructor@example.org',
    description='Simple action pose controller for TP5',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mini_move_base = tp5_mini_move_base.mini_move_base:main',
        ],
    },
)
