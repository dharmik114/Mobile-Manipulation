from setuptools import setup

package_name = 'mobman_detection'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/detection.launch.py']),
        ('share/' + package_name + '/config', ['config/detection_params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'cube_detector = mobman_detection.cube_detector:main',
            'detection_visualizer = mobman_detection.detection_visualizer:main',
        ],
    },
)
