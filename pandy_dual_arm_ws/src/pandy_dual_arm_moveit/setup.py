from setuptools import setup
setup(
  name='pandy_dual_arm_moveit',
  version='1.0.0',
  packages=['pandy_dual_arm_moveit'],
  data_files=[
    ('share/ament_index/resource_index/packages', ['resource/pandy_dual_arm_moveit']),
    ('share/pandy_dual_arm_moveit', ['package.xml']),
    ('share/pandy_dual_arm_moveit/launch', ['launch/aggregator.launch.py']),
    ('share/pandy_dual_arm_moveit/config', ['config/both_arms_params.yaml']),
    ('share/pandy_dual_arm_moveit/templates', ['templates/srdf_minimal.xml']),
  ],
  install_requires=['setuptools'],
  zip_safe=True,
  entry_points={'console_scripts':[
    'srdf_gen = pandy_dual_arm_moveit.srdf_gen:main',
  ]},
)
