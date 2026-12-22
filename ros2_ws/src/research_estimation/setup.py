from setuptools import setup

package_name = 'research_estimation'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Odometry Research',
    maintainer_email='research@example.invalid',
    description='Encoder odometry and independent Digital Twin nodes.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'encoder_odometry = research_estimation.encoder_odometry:main',
        'digital_twin = research_estimation.digital_twin:main',
        'fused_odometry = research_estimation.fused_odometry:main',
        'ekf_odometry = research_estimation.ekf_odometry:main',
        'calibration_decision_manager = research_estimation.calibration_decision_manager:main',
        'visual_odometry = research_estimation.visual_odometry:main',
    ]},
)
