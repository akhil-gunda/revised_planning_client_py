from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'revised_planning_client_py'


setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*.yaml')),
        ),
        (
            os.path.join('share', package_name, 'robots'),
            glob(os.path.join('robots', '*.yaml')),
        ),
        (
            os.path.join('share', package_name, 'profiles'),
            glob(os.path.join('profiles', '*.yaml')),
        ),
        (
            os.path.join('share', package_name, 'scenes'),
            glob(os.path.join('scenes', '*.yaml')),
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py')),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yasmine',
    maintainer_email='yasmine.makkaoui@ipa.fraunhofer.de',
    description=(
        'Python structured planning client for the revised Tesseract planning '
        'server.'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'revised_planning_client = '
            'revised_planning_client_py.revised_planning_client:main',
            'modify_scene_client = '
            'revised_planning_client_py.modify_scene_client:main',
            'planning_web = '
            'revised_planning_client_py.planning_web.main:main',
            'trajectory_executor = '
            'revised_planning_client_py.trajectory_executor:main',
            'tf_target_client = '
            'revised_planning_client_py.tf_target_client:main',
            'tf_pose_publisher = '
            'revised_planning_client_py.tf_pose_publisher:main',
            'pose_target_client = '
            'revised_planning_client_py.pose_target_client:main',
            'joint_target_client = '
            'revised_planning_client_py.joint_target_client:main',
        ],
    },
)
