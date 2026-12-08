from setuptools import find_packages, setup
from glob import glob

package_name = 'tms_robot_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/desktop', glob('desktop/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='khkoh',
    maintainer_email='khkoh23@gmail.com',
    description='Bringup launch files for Transcranial Magnetic Stimulation Robot',
    license='PolyForm-Noncommercial-1.0.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
          'tcp_pose_publisher = tms_robot_bringup.tcp_pose_publisher:main',
          'demo_operator = tms_robot_bringup.demo_operator:main',
          'hand_eye_calibration = tms_robot_bringup.hand_eye_calibration:main',
        ],
    },
)
