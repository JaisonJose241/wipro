from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'retail_orchestrator'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
        data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jsn',
    maintainer_email='jaisonjose241@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'orchestrator = retail_orchestrator.orchestrator:main',
            'order_parser = retail_orchestrator.order_parser:main',
            'motion_server = retail_orchestrator.motion_server:main',
        ],
    },
)
