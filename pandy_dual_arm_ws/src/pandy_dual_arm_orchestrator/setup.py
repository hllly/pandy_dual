from setuptools import setup
setup(
    name='pandy_dual_arm_orchestrator',
    version='1.0.0',
    packages=['pandy_dual_arm_orchestrator'],
    data_files=[
        ('share/ament_index/resource_index/packages',['resource/pandy_dual_arm_orchestrator']),
        ('share/pandy_dual_arm_orchestrator', ['package.xml']),
        ('share/pandy_dual_arm_orchestrator/launch', ['launch/orchestrator.launch.py']),
        ('share/pandy_dual_arm_orchestrator/config', ['config/orchestrator.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Dual-arm coordination orchestrator and demos',
    license='Apache-2.0',
    entry_points={'console_scripts':[
        'dual_arm_orchestrator = pandy_dual_arm_orchestrator.sync_orchestrator:main',
        'dual_arm_demo = pandy_dual_arm_orchestrator.demo:main',
    ]},
)
