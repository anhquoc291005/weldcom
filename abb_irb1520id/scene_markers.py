#!/usr/bin/env python3
"""Publish the same fixture as the MuJoCo and MoveIt scenes, without joint replay."""
from pathlib import Path
import json
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point


def main():
    rclpy.init()
    node=Node('abb_welding_scene')
    scene=json.loads((Path(__file__).resolve().parent/'generated/scene.json').read_text())
    publisher=node.create_publisher(MarkerArray,'welding_scene',10)
    def publish():
        markers=[]
        for index,(center,size,color) in enumerate([
            (scene['table']['center'],scene['table']['size'],(.24,.28,.33)),
            (scene['work_origin_m'],scene['plate_size_m'],(.38,.52,.63))]):
            m=Marker();m.header.frame_id='world';m.header.stamp=node.get_clock().now().to_msg()
            m.ns='abb_scene';m.id=index;m.type=Marker.CUBE;m.action=Marker.ADD
            m.pose.position=Point(x=float(center[0]),y=float(center[1]),z=float(center[2]));m.pose.orientation.w=1.
            m.scale.x,m.scale.y,m.scale.z=size;m.color.r,m.color.g,m.color.b=color;m.color.a=1.
            markers.append(m)
        m=Marker();m.header.frame_id='world';m.header.stamp=node.get_clock().now().to_msg()
        m.ns='abb_scene';m.id=2;m.type=Marker.LINE_STRIP;m.action=Marker.ADD
        m.pose.orientation.w=1.;m.scale.x=.003;m.color.r=1.;m.color.g=.2;m.color.a=1.
        m.points=[Point(x=float(p[0]),y=float(p[1]),z=float(p[2]+.001)) for p in scene['seam_endpoints_world_m']]
        markers.append(m);publisher.publish(MarkerArray(markers=markers))
    node.create_timer(.5,publish)
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__': main()
