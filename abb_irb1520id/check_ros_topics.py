#!/usr/bin/env python3
"""Check live measured joints and RViz scene while run_ros.sh --rviz is running."""
from pathlib import Path
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import JointState
from visualization_msgs.msg import MarkerArray
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def main():
    rclpy.init()
    node=Node('abb_simulation_topic_check')
    found={}
    def joints(msg):
        found['joints_ok']=(msg.name==[f'joint_{i}' for i in range(1,7)]
                            and len(msg.position)==6 and len(msg.velocity)==6
                            and all(math.isfinite(v) for v in msg.position+msg.velocity))
        found['joint_state_publishers']=node.count_publishers('/joint_states')
    def markers(msg): found['scene_ok']=len(msg.markers)==3
    def description(msg): found['description_ok']='abb_irb1520id_demo' in msg.data
    def transforms(msg):
        found['tf_ok']=found.get('tf_ok',False) or any(t.child_frame_id=='link_6' for t in msg.transforms)
    node.create_subscription(JointState,'joint_states',joints,10)
    node.create_subscription(MarkerArray,'welding_scene',markers,10)
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String,'robot_description',description,qos)
    node.create_subscription(TFMessage,'tf',transforms,10)
    deadline=time.monotonic()+10
    keys=['joints_ok','scene_ok','description_ok','tf_ok']
    try:
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            if all(found.get(k,False) for k in keys): break
        found['passed']=all(found.get(k,False) for k in keys) and found.get('joint_state_publishers')==1
        path=Path(__file__).resolve().parent/'results/ros_topics_check.json'
        path.write_text(json.dumps(found,indent=2));print(json.dumps(found,indent=2))
        return 0 if found['passed'] else 1
    finally: node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__': raise SystemExit(main())
