from setuptools import setup
from glob import glob

package_name = 'research_bringup'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Odometry Research',
    maintainer_email='research@example.invalid',
    description='Simulation launch files for the odometry research project.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'motor_dynamics = research_bringup.motor_dynamics:main',
        'experiment_dashboard = research_bringup.experiment_dashboard:main',
    ]},
)
