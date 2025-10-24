from .common import *
import os

def main():
    rclpy.init(); n=Scenario('co_carry', default_cfg=os.path.join(os.path.dirname(__file__),'..','share','pandy_dual_arm_scenarios','config','co_carry.yaml'))
    n.destroy_node(); rclpy.shutdown()
