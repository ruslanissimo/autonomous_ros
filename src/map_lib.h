//
//  map_lib.h
//  A-MR_PROJECT
//
//  Created by Ruslan Shaiakhmetov on 30.11.2021.
//   
//  © 2021 Ruslan Shaiakhmetov
//  All rights reserved.
//
#include <ros/ros.h>
#include <ros/console.h>
#include "nav_msgs/OccupancyGrid.h"
#include "geometry_msgs/PoseWithCovarianceStamped.h"
#include "geometry_msgs/Pose.h"
#include "geometry_msgs/Point.h"
#include "nav_msgs/MapMetaData.h"

// Move Base
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>

#define MAX_INT 2147483647
#define INIT_ANGL 0.1f

// For random numbers
#include <random>
#include <queue>
#include <limits.h>
#include <float.h>

int SANITIZE_GAP = 6;
int UNKNOWN_PENALTY = 30;
int THRESHOLD_RECT = 90;
int THRESHOLD_OBST = 90;
float EFFICIENCY_MAP = 0.5f;
int MIN_AREA = 2000;
bool lamp=true;

/* Area type represent potential square of sanitizing
    it contains 4 variables in rigid order:
    int x_lower, int x_upper, int y_lower, int y_upper */
typedef std::vector<int> area_t;

class Map_sanitize {
 protected:
  nav_msgs::OccupancyGrid map;
  bool map_exist;
  bool plan_exist;
  bool pose_gotten;

  struct point_t {
    int x, y;
    area_t *parent;
    bool active;
    double angle;
  } pose;

 private:
  double square_dist_to(int x, int y);
  const int rate_val = 10;

 public:
  Map_sanitize();
  void map_handler(nav_msgs::OccupancyGrid map_in);
  void pose_handler(int x, int y, double angle);
  void trace(nav_msgs::OccupancyGrid obst);
  void initial_clear();
  int rate();
  nav_msgs::OccupancyGrid map_gen();
};

class Map : public Map_sanitize {
 private:
  typedef std::vector<point_t> path_t;

  std::vector<area_t> rectangles;
  std::queue<point_t> path;

  // Rectangular methods
  int map_processing(area_t rectangle);
  bool is_feasible(area_t rectangle);
  area_t select_point();
  area_t expand_rect(area_t previous);
  bool is_overlap(area_t one, area_t another);
  int rect_area(area_t rect);
  float set_rectangles();
  path_t area_corners(area_t rect);
  point_t area_center(area_t rect);
  void path_gen();
  void rect_sort();
  double p2p_dist(Map_sanitize::point_t one, Map_sanitize::point_t another);

 public:
  Map();
  void map_proceed();
  bool is_goal_ready();
  move_base_msgs::MoveBaseGoal goal_gen();
  double angle();
};