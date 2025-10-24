from setuptools import setup

package_name = 'pandy_dual_arm_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/dual_arm_bringup.launch.py']),
        ('share/' + package_name + '/config', ['config/left_controllers.yaml','config/right_controllers.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hl',
    maintainer_email='1757853547@qq.com',
    description='Dual arm bringup launch files',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
        ],
    },
)
