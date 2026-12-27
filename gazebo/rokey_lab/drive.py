#!/usr/bin/env python3
"""Gazebo-only undocking and Nav2 test. Run via run.sh drive."""
import argparse
import csv
import math
import os
import time
from pathlib import Path

import gz.transport13 as gz
from gz.msgs10.pose_v_pb2 import Pose_V
import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data as sensor, QoSProfile, DurabilityPolicy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path as Plan
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
from irobot_create_msgs.action import Undock
from irobot_create_msgs.msg import DockStatus, HazardDetectionVector
from lifecycle_msgs.srv import GetState
from tf2_ros import Buffer, TransformListener, TransformException

ROOT = Path(__file__).resolve().parent
TARGET = (1.641, -1.263, -123.2)   # map, m, m, degrees

def yaw(q):
    return math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))

def error(a,b):
    return (math.dist(a[:2],b[:2]),abs((a[2]-b[2]+180)%360-180))

def fmt(p):
    return '(%+.3f, %+.3f, %+.1f deg)' % tuple(p)

class Test:
    def __init__(self, args):
        self.args = args
        self.node = n = rclpy.create_node('lab_drive',namespace='robot3',
            cli_args=['--ros-args','-r','/tf:=tf','-r','/tf_static:=tf_static'],
            parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.tf = Buffer()
        self.listener = TransformListener(self.tf,n)
        self.truth = self.estimate = self.amcl = self.docked = self.speed = None
        self.last_truth = self.last_odom = self.last_scan = self.last_sample = 0
        self.phase = 'ready'
        self.plan_count = self.recoveries = 0
        self.hazards = set()
        self.rows = []
        self.active = None
        self.gz = gz.Node()
        self.gz.subscribe(Pose_V,'/world/rokey_lab/dynamic_pose/info',self.world)
        n.create_subscription(DockStatus,'dock_status',lambda m:setattr(self,'docked',m.is_docked),sensor)
        n.create_subscription(HazardDetectionVector,'hazard_detection',self.hazard,sensor)
        n.create_subscription(LaserScan,'scan',lambda m:setattr(self,'last_scan',time.monotonic()),sensor)
        n.create_subscription(Odometry,'odom',self.odom,sensor)
        n.create_subscription(Plan,'plan',self.plan,sensor)
        n.create_subscription(PoseWithCovarianceStamped,'amcl_pose',self.localization,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.nav = ActionClient(n,NavigateToPose,'navigate_to_pose')
        self.undock = ActionClient(n,Undock,'undock')
        n.create_timer(.1,self.sample)

    def world(self,msg):
        for p in msg.pose:
            if p.name == 'robot3/turtlebot4':
                self.truth = (p.position.x,p.position.y,yaw(p.orientation))
                self.last_truth = time.monotonic()
                break

    def localization(self,msg):
        p = msg.pose.pose
        self.amcl = (p.position.x,p.position.y,yaw(p.orientation))

    def hazard(self,msg):
        self.hazards.update(d.type for d in msg.detections if d.type in (1,2,3,4))

    def plan(self,msg):
        if msg.poses:
            self.plan_count += 1

    def odom(self,msg):
        self.last_odom = time.monotonic()
        self.speed = (msg.twist.twist.linear.x,msg.twist.twist.angular.z)

    def now(self):
        return self.node.get_clock().now().nanoseconds*1e-9

    def sample(self):
        try:
            t = self.tf.lookup_transform('map','base_link',rclpy.time.Time()).transform
        except TransformException:
            return
        self.estimate = (t.translation.x,t.translation.y,yaw(t.rotation))
        if self.speed is None or self.truth is None:
            return
        self.rows.append((self.now(),self.phase,*self.truth,*self.estimate,*self.speed,self.plan_count))
        if self.now()-self.last_sample > 3:
            print('%6.1fs %s GZ %s TF %s v=%.3f w=%.3f' %
                (self.now(),self.phase,fmt(self.truth),fmt(self.estimate),*self.speed),flush=True)
            self.last_sample = self.now()

    def wait(self,condition,seconds,what):
        end = time.monotonic()+seconds
        while not condition():
            if time.monotonic()>end:
                raise RuntimeError('Timeout: '+what)
            rclpy.spin_once(self.node,timeout_sec=.1)

    def check(self):
        self.wait(lambda:self.rows and self.amcl and self.docked is not None and
                  self.nav.server_is_ready() and self.undock.server_is_ready(),75,
                  'Gazebo pose, TF, AMCL, dock_status and actions')
        for name in ('amcl','bt_navigator','controller_server','planner_server','collision_monitor'):
            c = self.node.create_client(GetState,name+'/get_state')
            self.wait(c.service_is_ready,8,name)
            end = time.monotonic()+25
            while True:
                f = c.call_async(GetState.Request())
                self.wait(f.done,5,name)
                if f.result().current_state.label=='active':
                    break
                if time.monotonic()>end:
                    raise RuntimeError('Not active: '+name)
                time.sleep(.2)
        self.wait(self.fresh,8,'fresh Gazebo data')
        if self.node.count_publishers('/clock')!=1:
            raise RuntimeError('Check simulation clock, Gazebo pose, scan and odometry')
        if error(self.truth,self.estimate)[0]>.25:
            raise RuntimeError('Localization differs from Gazebo by > 0.25m')
        print('AMCL + Nav2 active, docked=',self.docked,'AMCL',fmt(self.amcl),flush=True)

    def fresh(self):
        return time.monotonic()-min(self.last_truth,self.last_odom,self.last_scan)<2

    def feedback(self,msg):
        self.recoveries = max(self.recoveries,msg.feedback.number_of_recoveries)

    def action(self,client,goal,timeout,cancel=False):
        f = client.send_goal_async(goal,feedback_callback=self.feedback if client is self.nav else None)
        self.wait(f.done,8,'goal acceptance')
        h = f.result()
        if not h.accepted:
            raise RuntimeError('Goal rejected')
        self.active = h
        result = h.get_result_async()
        start = self.now()
        if cancel:
            self.wait(lambda:result.done() or (self.now()-start>1 and abs(self.speed[0])>.04),20,'motion before cancel')
            f = h.cancel_goal_async()
            self.wait(f.done,5,'cancel response')
            if not f.result().goals_canceling:
                raise RuntimeError('Cancel rejected')
        self.wait(result.done,timeout,self.phase)
        self.active = None
        r = result.result()
        print('%s status=%d sim=%.2fs %s' % (self.phase,r.status,self.now()-start,r.result),flush=True)
        if r.status != (GoalStatus.STATUS_CANCELED if cancel else GoalStatus.STATUS_SUCCEEDED):
            raise RuntimeError('Unexpected action result')
        return r.result

    def stopped(self):
        start = self.now()
        def settled():
            recent = [row for row in self.rows[-12:] if row[0]>self.now()-.9]
            return (self.now()-start>1.5 and self.fresh() and len(recent)>=6 and
                    all(abs(r[8])<.01 and abs(r[9])<.025 for r in recent)
                    and math.dist(recent[0][2:4],recent[-1][2:4])<.01)
        self.wait(settled,15,'verified stop')
        print('Stopped GZ',fmt(self.truth),'TF',fmt(self.estimate),'AMCL',fmt(self.amcl),flush=True)

    def run(self):
        self.check()
        if self.docked:
            self.phase = 'undock'
            self.action(self.undock,Undock.Goal(),60)
            self.wait(lambda:self.docked is False,6,'dock release')
            self.stopped()
        if not self.args.undock_only:
            self.phase = 'cancel' if self.args.cancel else 'navigate'
            target = self.args.goal
            print('Goal',fmt(target),flush=True)
            g = NavigateToPose.Goal()
            g.pose.header.frame_id = 'map'
            g.pose.header.stamp = self.node.get_clock().now().to_msg()
            p = g.pose.pose
            p.position.x,p.position.y = target[:2]
            p.orientation.z = math.sin(math.radians(target[2])/2)
            p.orientation.w = math.cos(math.radians(target[2])/2)
            self.action(self.nav,g,180,self.args.cancel)
            self.stopped()
            dist,angle = error(self.truth,target)
            if self.args.cancel:
                print('Canceled and stopped %.3fm before goal' % dist)
            else:
                print('Gazebo goal error %.3fm %.2fdeg; plans=%d recoveries=%d' %
                    (dist,angle,self.plan_count,self.recoveries))
            if not self.args.cancel and (dist>.16 or angle>15 or not self.plan_count):
                raise RuntimeError('Check actual arrival')
        if self.hazards:
            raise RuntimeError('Hazard types: '+str(self.hazards))
        print('PASS',flush=True)

    def close(self):
        if self.active and rclpy.ok():
            f = self.active.cancel_goal_async()
            rclpy.spin_until_future_complete(self.node,f,timeout_sec=3)
        if self.args.csv:
            with open(self.args.csv,'w',newline='') as f:
                out = csv.writer(f)
                out.writerow('sim_s phase gz_x gz_y gz_deg tf_x tf_y tf_deg odom_v odom_w plans'.split())
                out.writerows(self.rows)
        self.gz.unsubscribe('/world/rokey_lab/dynamic_pose/info')
        self.node.destroy_node()

if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--goal',nargs=3,type=float,default=TARGET,metavar=('X','Y','DEG'))
    parser.add_argument('--csv')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--undock-only',action='store_true')
    mode.add_argument('--cancel',action='store_true')
    options = parser.parse_args()
    if (os.getenv('GZ_IP')!='127.0.0.1' or os.getenv('ROS_DOMAIN_ID') in (None,'0','3')
            or os.getenv('RMW_IMPLEMENTATION')!='rmw_fastrtps_cpp'
            or os.getenv('FASTDDS_DEFAULT_PROFILES_FILE')!=str(ROOT/'loopback.xml')):
        parser.error('Use bash run.sh drive in the isolated lab simulation')
    if not all(math.isfinite(v) for v in options.goal):
        parser.error('Goal must be finite')
    rclpy.init()
    test = Test(options)
    try:
        test.run()
    finally:
        test.close()
        rclpy.try_shutdown()
