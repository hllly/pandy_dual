from setuptools import setup

package_name = 'pandy_dual_arm_orchestrator'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hl',
    maintainer_email='1757853547@qq.com',
    description='Dual-arm coordination orchestrator and demos',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'dual_arm_orchestrator = pandy_dual_arm_orchestrator.sync_orchestrator:main',
            'dual_arm_demo = pandy_dual_arm_orchestrator.demo:main',
        ],
    },
)
