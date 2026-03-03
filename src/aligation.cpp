//
//  aligation.cpp
//  A-MR_PROJECT
//
//  Created by Ruslan Shaiakhmetov on 30.11.2021.
//
//  © 2021 Ruslan Shaiakhmetov
//  All rights reserved.
//
#include <ros/ros.h>
#include <ros/console.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Vector3.h>

int main(int argc, char** argv) {
  ros::init(argc, argv, "aligator");
  ros::NodeHandle n("~");
  ros::Rate loop_rate(10);
  ros::Publisher vel_con = n.advertise<geometry_msgs::Twist>("/cmd_vel", 1000);
  ROS_INFO("Initialization.");  
  while (ros::ok()) {
    static int counter = 0;
    enum state_t { INCREASE, WAIT_HS, SLOWDOWN, WAIT_LS, STOP } state;
    switch (state) {
      case INCREASE:  // Push button in order to reach max vel
      {
        static float increase_counter = 0.0f;
        increase_counter += 0.1f;
        if(increase_counter>2.8f){
          state = WAIT_HS;
          break;
        }
        geometry_msgs::Twist msg;
        msg.angular.z = increase_counter;
        msg.angular.y = 0.0f;
        msg.angular.x = 0.0f;
        msg.linear.z = 0.0f;
        msg.linear.y = 0.0f;
        msg.linear.x = 0.0f;
        vel_con.publish(msg);
        ROS_INFO("Sending increase conf.");
        break;
      }
      case WAIT_HS:  // Wait some time
      {
        if (++counter > 340) state = SLOWDOWN;
        ROS_INFO("Wait high speed term");
        break;
      }
      case SLOWDOWN:  // Decrease the speeed
      {
        static float increase_counter = 2.8f;
        increase_counter -= 0.1f;
        if(increase_counter<1.0f){
          state = WAIT_LS;
          break;
        }
        geometry_msgs::Twist msg;
        msg.angular.z = increase_counter;
        msg.angular.y = 0.0f;
        msg.angular.x = 0.0f;
        msg.linear.z = 0.0f;
        msg.linear.y = 0.0f;
        msg.linear.x = 0.0f;
        vel_con.publish(msg);
        ROS_INFO("Sending decrese conf.");
        break;
      }
      case WAIT_LS:  // Wait some time
      {
        if (++counter > 680) state = STOP;
        ROS_INFO("Wait low speed term");
        break;
      }
      case STOP:  // Shutdown
      {
        static float increase_counter = 2.8f;
        increase_counter -= 0.1f;
        if(increase_counter<=0.0f){
          ros::shutdown();
          break;
        }
        geometry_msgs::Twist msg;
        msg.angular.z = increase_counter;
        msg.angular.y = 0.0f;
        msg.angular.x = 0.0f;
        msg.linear.z = 0.0f;
        msg.linear.y = 0.0f;
        msg.linear.x = 0.0f;
        vel_con.publish(msg);
        ROS_INFO("Sending decrese conf.");
        break;
      }
    }
    ros::spinOnce();
    loop_rate.sleep();
  }
  return 0;
}