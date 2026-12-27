from setuptools import find_packages, setup

package_name = 'rokey_pjt'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hv-03',
    maintainer_email='ysm0066@gmail.com',
    description='ROS 2 depth camera viewer',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'depth_checker = rokey_pjt.depth_checker:main',
            'depth_checker_click = rokey_pjt.depth_checker_click:main',
            'nav_to_pose = rokey_pjt.nav_to_pose:main',
            'webcam_to_pose = rokey_pjt.webcam_to_pose:main',
            'nav_through_poses = rokey_pjt.nav_through_poses:main',
            'follow_waypoints = rokey_pjt.follow_waypoints:main',
            'sim_depth_checker = rokey_pjt.sim_depth_checker:main',
        ],
    },
)
