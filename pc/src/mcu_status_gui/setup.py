import glob
import os

from setuptools import setup

package_name = 'mcu_status_gui'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, package_name + '.ui'],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob.glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lyh',
    maintainer_email='lyh@example.com',
    description='下位机状态显示与键盘速度控制 GUI',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mcu_status_gui = mcu_status_gui.main:main',
        ],
    },
)
