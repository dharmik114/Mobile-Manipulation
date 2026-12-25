from setuptools import setup

package_name = 'mobman_task_manager'
setup(
    name=package_name, version='0.1.0', packages=[package_name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                ('share/' + package_name, ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='you', maintainer_email='you@example.com',
    description='Task manager GUI', license='Apache-2.0',
    entry_points={'console_scripts': ['task_manager = mobman_task_manager.task_manager_gui:main']},
)
