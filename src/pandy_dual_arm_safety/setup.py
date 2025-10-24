from setuptools import setup
setup(
  name='pandy_dual_arm_safety',
  version='0.1.0',
  packages=['pandy_dual_arm_safety'],
  data_files=[
    ('share/ament_index/resource_index/packages', ['resource/pandy_dual_arm_safety']),
    ('share/pandy_dual_arm_safety', ['package.xml']),
    ('share/pandy_dual_arm_safety/launch', ['launch/safety.launch.py']),
    ('share/pandy_dual_arm_safety/config', ['config/safety.yaml']),
  ],
  install_requires=['setuptools'],
  zip_safe=True,
  maintainer='hl',
  maintainer_email='1757853547@qq.com',
  description='Dual-arm safety guards',
  license='Apache-2.0',
  entry_points={'console_scripts':[
    'zone_guard = pandy_dual_arm_safety.zone_guard:main',
    'ft_guard = pandy_dual_arm_safety.ft_guard:main',
  ]},
)
