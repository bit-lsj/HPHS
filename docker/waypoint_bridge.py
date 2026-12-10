#!/usr/bin/env python3
"""Baseline glue for explore_lite: forwards the move_base global plan to the CMU local
planner as /way_point, exactly like HPHS' explorer.path_callback (15th pose of the plan,
or the goal itself when the plan is short)."""
import rospy
from nav_msgs.msg import Path
from geometry_msgs.msg import PointStamped
from move_base_msgs.msg import MoveBaseActionGoal

goal = [0.0, 0.0]

def goal_cb(m):
    goal[0] = m.goal.target_pose.pose.position.x
    goal[1] = m.goal.target_pose.pose.position.y

def plan_cb(p):
    w = PointStamped()
    w.header.frame_id = 'map'
    w.header.stamp = rospy.Time.now()
    w.point.z = 0.75
    if len(p.poses) > 15:
        w.point.x = p.poses[15].pose.position.x
        w.point.y = p.poses[15].pose.position.y
    else:
        w.point.x, w.point.y = goal
    pub.publish(w)

rospy.init_node('waypoint_bridge')
pub = rospy.Publisher('/way_point', PointStamped, queue_size=1)
rospy.Subscriber('/move_base/goal', MoveBaseActionGoal, goal_cb)
rospy.Subscriber('/move_base/NavfnROS/plan', Path, plan_cb)
rospy.spin()
