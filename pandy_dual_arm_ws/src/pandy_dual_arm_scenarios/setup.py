from setuptools import setup
setup(
  name='pandy_dual_arm_scenarios',
  version='1.0.0',
  packages=['pandy_dual_arm_scenarios'],
  data_files=[
    ('share/ament_index/resource_index/packages', ['resource/pandy_dual_arm_scenarios']),
    ('share/pandy_dual_arm_scenarios', ['package.xml']),
    ('share/pandy_dual_arm_scenarios/launch', ['launch/scenarios.launch.py']),
    ('share/pandy_dual_arm_scenarios/config', ['config/handover.yaml','config/twist.yaml','config/co_carry.yaml']),
  ],
  install_requires=['setuptools'],
  zip_safe=True,
  entry_points={'console_scripts':[
    'handover = pandy_dual_arm_scenarios.handover:main',
    'twist = pandy_dual_arm_scenarios.twist:main',
    'co_carry = pandy_dual_arm_scenarios.co_carry:main',
  ]},
)
