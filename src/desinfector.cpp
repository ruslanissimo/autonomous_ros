//
//  desinfector.cpp
//  A-MR_PROJECT
//
//  Created by Ruslan Shaiakhmetov on 21.11.2021.
//
//  © 2021 Ruslan Shaiakhmetov
//  All rights reserved.
//
#include <ros/ros.h>
#include <ros/console.h>
#include "nav_msgs/OccupancyGrid.h"
#include "geometry_msgs/PoseWithCovarianceStamped.h"
#include "geometry_msgs/Pose.h"
#include "geometry_msgs/Quaternion.h"
#include "geometry_msgs/Point.h"
#include "nav_msgs/MapMetaData.h"

// Move Base
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>

// Main library
#include "map_lib.h"



Map map_obst;
Map_sanitize map_sanitize;
move_base_msgs::MoveBaseGoal goal;

void map_handler_decorator(const nav_msgs::OccupancyGrid& msg) {
  map_obst.map_handler(msg);
  map_sanitize.map_handler(msg);
}

void pose_handler_decorator(const geometry_msgs::PoseWithCovarianceStamped& msg) {
  double siny_cosp = 2.0 * (msg.pose.pose.orientation.w * msg.pose.pose.orientation.z);
  double cosy_cosp = 1.0 - 2.0 * (msg.pose.pose.orientation.z * msg.pose.pose.orientation.z);
  double angle = std::atan2(siny_cosp, cosy_cosp);
  int x = (int)(20.0f * msg.pose.pose.position.x) + 200;
  int y = (int)(20.0f * msg.pose.pose.position.y) + 200;
  map_obst.pose_handler(x, y, -angle);
  map_sanitize.pose_handler(x, y, -angle);
  map_sanitize.trace(map_obst.map_gen());
}

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>
    MoveBaseClient;

int main(int argc, char** argv) {
  ros::init(argc, argv, "desinfector");
  // tell the action client that we want to spin a thread by default
  MoveBaseClient ac("move_base", true);
  // wait for the action server to come up
  while (!ac.waitForServer(ros::Duration(5.0))) {
    ROS_INFO("Waiting for the move_base action server to come up");
  }

  ros::NodeHandle n("~");
  ros::Subscriber sub_map = n.subscribe("/map", 100, map_handler_decorator);
  ros::Subscriber sub_pose =
      n.subscribe("/amcl_pose", 100, pose_handler_decorator);
  ros::Publisher pub_map =
      n.advertise<nav_msgs::OccupancyGrid>("/map_sanitize", 1000);

  ros::Rate loop_rate(map_sanitize.rate());

  ros::param::get("/UNKNOWN_PENALTY", UNKNOWN_PENALTY);
  ros::param::get("/THRESHOLD_RECT", THRESHOLD_RECT);
  ros::param::get("/THRESHOLD_OBST", THRESHOLD_OBST);
  ros::param::get("/EFFICIENCY_MAP", EFFICIENCY_MAP);
  ros::param::get("/MIN_AREA", MIN_AREA);
  ros::param::get("/SANITIZE_GAP", SANITIZE_GAP);

  ROS_INFO("Seting goal");
  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose.header.frame_id = "base_link";
  goal.target_pose.header.stamp = ros::Time(0);

  goal.target_pose.pose.position.x = 0.0f;
  goal.target_pose.pose.position.y = 0.0f;
  goal.target_pose.pose.position.z = 0.0f;
  goal.target_pose.pose.orientation.x = 0.0f;
  goal.target_pose.pose.orientation.y = 0.0f;
  goal.target_pose.pose.orientation.z = 0.0f;
  goal.target_pose.pose.orientation.w = INIT_ANGL;

  ac.sendGoal(goal);
  ac.waitForResult();

  while (ros::ok()) {
    ros::spinOnce();
    map_obst.map_proceed();
    if (map_obst.is_goal_ready()) {
      if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
        goal = map_obst.goal_gen();
        ROS_INFO("Sending goal");
        ac.sendGoal(goal);
        ac.waitForResult();
      }
      if (ac.getState() == actionlib::SimpleClientGoalState::ABORTED) {
        ROS_INFO("RESending goal");
        ac.sendGoal(goal);
        ac.waitForResult();
      }
    }
    double angle = map_obst.angle();
    ROS_INFO("Angle = %f", angle);
    map_sanitize.initial_clear();
    nav_msgs::OccupancyGrid msg = map_sanitize.map_gen();
    pub_map.publish(msg);
    loop_rate.sleep();
  }
  return 0;
}