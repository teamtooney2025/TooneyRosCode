from setuptools import find_packages, setup
from glob import glob
import os
package_name = 'tooney_2025'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'sounds'), glob('sounds/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nick',
    maintainer_email='nick@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'emotion_pub = tooney_2025.emotion_pub:main',
            'centroid_pub = tooney_2025.centroid_pub:main',
            'arduino_control = tooney_2025.arduino_control:main',
            'WonkEStart = tooney_2025.WonkEstart:main'
        ],
    },
)
