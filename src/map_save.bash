#!/bin/bash

rosrun map_server map_saver -f /home/ruslan/Desktop/project/project/src/project/map/explored
rosnode kill explore
rosnode kill turtlebot3_slam_gmapping
rosnode kill map_server