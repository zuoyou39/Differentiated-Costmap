from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'semantic_nav_launch'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 新增这一行，把launch下所有py启动文件安装进去
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        # 后续你放config yaml就解开下面这行
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'map'), glob('map/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robot39',
    maintainer_email='robot39@todo.todo',
    description='semantic nav launch for slam and semantic costmap',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'goal_pose_bridge = semantic_nav_launch.goal_pose_bridge:main',
        ],
    },
)

