from .common import *
import os

def main():
    rclpy.init(); n=Scenario('twist', default_cfg=os.path.join(os.path.dirname(__file__),'..','share','pandy_dual_arm_scenarios','config','twist.yaml'))
    n.destroy_node(); rclpy.shutdown()
