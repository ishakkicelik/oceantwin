from glob import glob

from setuptools import setup

package = 'oceantwin_ros'
setup(
    name=package,
    version='0.1.0',
    packages=[package],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package]),
                ('share/' + package, ['package.xml']),
                ('share/' + package + '/launch', glob('launch/*.py'))],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    license='MIT',
    author='Ismail Hakki Celik',
    zip_safe=False,
    description='ROS 2 interface of the OceanTwin simulator',
    entry_points={'console_scripts': ['simulator = oceantwin_ros.simulator:main']},
)
