from glob import glob

from setuptools import find_packages, setup

package_name = 'person_follower'
share = 'share/' + package_name

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (share, ['package.xml']),
        (share + '/launch', glob('launch/*.launch.py')),
        (share + '/config', glob('config/*.yaml')),
        (share + '/worlds', glob('worlds/*')),
        (share + '/rviz', glob('rviz/*.rviz')),
        (share + '/weights', glob('weights/*')),
        (share + '/models/waffle_pi_follower', glob('models/waffle_pi_follower/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Parsa Yadollahi',
    maintainer_email='parsafarsani007@gmail.com',
    description='TurtleBot3 that finds a person with its camera and follows at a safe distance',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'detector_node = person_follower.detector_node:main',
            'follower_node = person_follower.follower_node:main',
        ],
    },
)
