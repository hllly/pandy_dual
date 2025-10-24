from setuptools import setup
setup(
  name='pandy_dual_arm_sim',
  version='1.0.0',
  packages=['pandy_dual_arm_sim'],
  data_files=[
    ('share/ament_index/resource_index/packages', ['resource/pandy_dual_arm_sim']),
    ('share/pandy_dual_arm_sim', ['package.xml']),
    ('share/pandy_dual_arm_sim/launch', ['launch/dual_ign.launch.py'])
  ],
  install_requires=['setuptools'],
  zip_safe=True,
)
