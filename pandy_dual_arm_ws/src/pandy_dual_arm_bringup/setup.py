from setuptools import setup
setup(
  name='pandy_dual_arm_bringup',
  version='1.0.0',
  packages=['pandy_dual_arm_bringup'],
  data_files=[
    ('share/ament_index/resource_index/packages',['resource/pandy_dual_arm_bringup']),
    ('share/pandy_dual_arm_bringup', ['package.xml']),
    ('share/pandy_dual_arm_bringup/launch', ['launch/dual_arm_from_user.launch.py','launch/dual_arm_all_in_one.launch.py']),
  ],
  install_requires=['setuptools'],
  zip_safe=True,
)
