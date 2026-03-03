//
//  navigator.cpp
//  A-MR_PROJECT
//
//  Created by Ruslan Shaiakhmetov on 21.11.2021.
//
//  © 2021 Ruslan Shaiakhmetov
//  All rights reserved.
//
#include <ros/ros.h>
#include <ros/console.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include "geometry_msgs/PoseWithCovarianceStamped.h"
#include "geometry_msgs/Pose.h"
#include "geometry_msgs/Point.h"
#include <iostream>
#include <fstream>
#include <string>

using namespace std;

float pose_x = 0.0f;
float pose_y = 0.0f;
double angle = 0.0;
bool pose_gotten = false;

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>
    MoveBaseClient;

void pose_handler(
    const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msgAMCL) {
  pose_x = msgAMCL->pose.pose.position.x;
  pose_y = msgAMCL->pose.pose.position.y;
  double siny_cosp = 2.0 * (msgAMCL->pose.pose.orientation.w * msgAMCL->pose.pose.orientation.z);
  double cosy_cosp = 1.0 - 2.0 * (msgAMCL->pose.pose.orientation.z * msgAMCL->pose.pose.orientation.z);
  angle = -std::atan2(siny_cosp, cosy_cosp);
  pose_gotten = true;
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "navigator");
  ros::NodeHandle n("~");
  // tell the action client that we want to spin a thread by default
  MoveBaseClient ac("move_base", true);

  // wait for the action server to come up
  while (!ac.waitForServer(ros::Duration(5.0))) {
    ROS_INFO("Waiting for the move_base action server to come up");
  }

  ros::Subscriber sub_pose = n.subscribe("/amcl_pose", 100, pose_handler);
  ros::Rate loop_rate(10);
  ros::spinOnce();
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
  goal.target_pose.pose.orientation.w = 0.1f;

  ac.sendGoal(goal);
  ac.waitForResult();

  // File
  ifstream File;
  File.open("/home/ruslan/Desktop/project/project/src/project/map/points.txt");
  while (ros::ok()) {
    if (!File.eof() &&
        ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED &&
        pose_gotten) {
      string temp;
      goal.target_pose.header.stamp = ros::Time(0);
      pose_gotten = false;
      File >> temp;
      double x_bar = stof(temp) - pose_x;
      File >> temp;
      double y_bar = stof(temp) - pose_y;
      goal.target_pose.pose.position.x = (float)(x_bar*cos(angle)-y_bar*sin(angle));
      goal.target_pose.pose.position.y = (float)(x_bar*sin(angle)+y_bar*cos(angle));
      ROS_INFO("Goal:%f and %f", x_bar+pose_x,
               y_bar+pose_y);
      ROS_INFO("Pose:%f and %f", pose_x, pose_y);
      ROS_INFO("Seting goal");
      ac.sendGoal(goal);
      ac.waitForResult();
    }
    if(ac.getState() == actionlib::SimpleClientGoalState::ABORTED){
      goal.target_pose.header.stamp = ros::Time(0);
      ac.sendGoal(goal);
      ac.waitForResult();
    }
    ros::spinOnce();
    loop_rate.sleep();
  }
  return 0;
}