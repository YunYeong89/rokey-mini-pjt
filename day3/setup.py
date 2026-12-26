from setuptools import find_packages, setup

package_name = 'day3'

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
    maintainer='YunYeong89',
    maintainer_email='YunYeong89@users.noreply.github.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
        entry_points={
        'console_scripts': [
            'nav_to_pose = day3.nav_to_pose:main',
            'nav_through_poses = day3.nav_through_poses:main',
            'follow_waypoints = day3.follow_waypoints:main',
            'create_path = day3.create_path:main',
            'mail_delivery = day3.mail_delivery:main',
            'patrol_loop = day3.patrol_loop:main',
            '3_2_d_sim_nav_to_person = day3.3_2_d_sim_nav_to_person:main',
            '3_3_a_depth_checker = day3.3_3_a_depth_checker:main',
            '3_3_b_depth_to_3d = day3.3_3_b_depth_to_3d:main',
            '3_3_b_depth_to_3d_ts = day3.3_3_b_depth_to_3d_ts:main',
            '3_3_c_depth_to_nav_goal = day3.3_3_c_depth_to_nav_goal:main',
            '3_3_d_depth_to_nav_goal_ts = day3.3_3_d_depth_to_nav_goal_ts:main',
        ],
    },
)
