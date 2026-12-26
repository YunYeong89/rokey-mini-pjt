from glob import glob

from setuptools import find_packages, setup

package_name = 'rc_tracking'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/behavior_trees', glob('behavior_trees/*.xml')),
        ('share/' + package_name + '/maps', glob('maps/*')),
        ('share/' + package_name + '/models', glob('models/*.pt')),
        ('share/' + package_name + '/web', glob('web/*.html')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mu-01',
    maintainer_email='mu-01@example.com',
    description='RC car tracking for TurtleBot 4',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'camera_view = rc_tracking.camera_view:main',
        'external_point = rc_tracking.external_point:main',
        'web_control = rc_tracking.web_control:main',
        'yolo_detector = rc_tracking.yolo_detector:main',
    ]},
    extras_require={'test': ['pytest']},
)
