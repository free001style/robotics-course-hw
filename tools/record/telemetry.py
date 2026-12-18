#!/usr/bin/env python3
"""Sample the live ROS graph at odometry rate. No commands are sent."""
import csv
import math
import sys
import signal
import time
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data

active = True


def stop(signum, frame):
    global active
    active = False


rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)
n = rclpy.create_node('lab_telemetry')
q = {}
latest = [None]
n.create_subscription(JointState, '/joint_states', lambda s: q.update(zip(s.name,s.position)), qos_profile_sensor_data)
n.create_subscription(Odometry, '/odom', lambda m: latest.__setitem__(0,m), qos_profile_sensor_data)
joints = [f'j{i}' for i in range(1,7)]
with open(sys.argv[1],'w',buffering=1) as log:
    csvlog = csv.writer(log)
    csvlog.writerow(['sim_s','x_m','y_m','z_m','speed_mps','tilt_deg','yaw_deg',*joints])
    end=time.monotonic()+120
    last=-1
    while active and rclpy.ok() and time.monotonic()<end:
        rclpy.spin_once(n,timeout_sec=.15)
        m=latest[0]
        if m is None or not all(j in q for j in joints):
            continue
        t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if t-last<.045:
            continue
        last=t
        p=m.pose.pose.position
        v=m.twist.twist.linear
        r=m.pose.pose.orientation
        tilt=math.degrees(math.acos(max(-1,min(1,1-2*(r.x*r.x+r.y*r.y)))))
        yaw=math.degrees(math.atan2(2*(r.w*r.z+r.x*r.y),1-2*(r.y*r.y+r.z*r.z)))
        csvlog.writerow([f'{x:.6f}' for x in (t,p.x,p.y,p.z,math.hypot(v.x,v.y),tilt,yaw,*(q[j] for j in joints))])
n.destroy_node()
rclpy.shutdown()
