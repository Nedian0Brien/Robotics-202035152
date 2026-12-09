import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'final_project'


def share(folder, pattern='*'):
    return (os.path.join('share', package_name, folder), glob(os.path.join(folder, pattern)))


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        share('launch', '*.py'),
        share('config', '*.yaml'),
        share('config', '*.config'),
        share('worlds'),
        share('maps'),
        share('rviz'),
        share('behavior_trees', '*.xml'),
        share('models/turtlebot3_burger'),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='edu28',
    maintainer_email='parkmj9260@gmail.com',
    description='최종 프로젝트 시뮬레이션 패키지',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'simple_yaw_oa_recovery = final_project.simple_yaw_oa_recovery:main',
        ],
    },
)
