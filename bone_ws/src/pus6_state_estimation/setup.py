from glob import glob
from setuptools import find_packages, setup

setup(
    name='pus6_state_estimation', version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/pus6_state_estimation']),
        ('share/pus6_state_estimation', ['package.xml']),
        ('share/pus6_state_estimation/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True, maintainer='lyapunov', maintainer_email='dev@example.com',
    description='Independent read-only dual IMU and 6PUS feedback recording.',
    license='MIT',
    entry_points={'console_scripts': [
        'collect = pus6_state_estimation.collector:main',
        'mock_sources = pus6_state_estimation.mock_sources:main',
        'read_only_feedback = pus6_state_estimation.read_only_feedback:main',
        'e0_runner = pus6_state_estimation.e0_runner:main',
    ]},
)
