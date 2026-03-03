//
//  map_lib.cpp
//  A-MR_PROJECT
//
//  Created by Ruslan Shaiakhmetov on 30.11.2021.
//
//  © 2021 Ruslan Shaiakhmetov
//  All rights reserved.
//
#include "map_lib.h"

Map_sanitize::Map_sanitize() {
  pose.x = 0;
  pose.y = 0;
  map_exist = false;
  plan_exist = false;
  pose_gotten = false;
}
void Map_sanitize::map_handler(nav_msgs::OccupancyGrid map_in) {
  if (map_exist) return;
  map = map_in;
  map_exist = true;
  plan_exist = false;
}
void Map_sanitize::pose_handler(int x, int y, double angle) {
  pose.x = x;
  pose.y = y;
  pose.angle = angle;
  pose_gotten = true;
  pose.parent = nullptr;
}

void Map_sanitize::trace(nav_msgs::OccupancyGrid obst) {
  if (map_exist&&lamp) {
    const int win_size = 20;
    const double power = 0.0001;
    const double delta = 1.0/(double)rate_val;
    const double threshold = 0.01;
    for(int x=pose.x-(win_size/2); x<pose.x+(win_size/2); x++){
      for(int y=pose.y-(win_size/2); y<pose.y+(win_size/2); y++){
        double distance = square_dist_to(x, y);
        if(x>=0&&x<map.info.height&&y>=0&&y<map.info.width&&distance>=0.01){
          if(obst.data[x+(y*obst.info.width)] != -1 || obst.data[x+(y*obst.info.width)] < THRESHOLD_OBST){
            double value = power*delta/distance;
            //from joules to 0-100 range
            value *= 100.0/threshold;
            map.data[x+(y*map.info.width)] += (int)value;
            if (map.data[x+(y*map.info.width)] > 100 || map.data[x+(y*map.info.width)] < 0)
              map.data[x+(y*map.info.width)] = 100;
          }
        }
      }
    }
    //map.data[pose.x + (pose.y * map.info.width)] = 100;
  }
}

int Map_sanitize::rate(){
  return rate_val;
}

nav_msgs::OccupancyGrid Map_sanitize::map_gen() {
  return map;
}
void Map_sanitize::initial_clear() {
  if (!plan_exist) {
    for (int i = 0; i < map.info.width * map.info.height; i++) map.data[i] = 0;
    plan_exist = true;
  }
}
double Map_sanitize::square_dist_to(int x, int y){
  int diff_x = x-pose.x;
  int diff_y = y-pose.y;
  double result = (double)(diff_x*diff_x)+(double)(diff_y*diff_y);
  //from ceils to meters
  result *= 0.05*0.05;
  return result;
}

int Map::map_processing(area_t rectangle) {
  int x_lower = rectangle[0];
  int x_upper = rectangle[1];
  int y_lower = rectangle[2];
  int y_upper = rectangle[3];
  if (x_upper < x_lower || x_upper > map.info.width || y_upper < y_lower ||
      y_upper > map.info.height)
    return INT_MAX;
  int cost = 0;
  for (int y = y_lower; y < y_upper; y++) {
    for (int x = x_lower; x < x_upper; x++) {
      int cell_value = map.data[x + (y * map.info.width)];
      if (cell_value != -1) {
        cost += cell_value;
      } else {
        cost += UNKNOWN_PENALTY;
      }
    }
  }
  if (cost < 0) return INT_MAX;
  return cost;
}

bool Map::is_feasible(area_t rectangle) {
  for (area_t each : rectangles)
    if (is_overlap(rectangle, each)) return false;
  int cost = map_processing(rectangle);
  return cost < THRESHOLD_RECT;
}

area_t Map::select_point() {
  area_t candidate;
  int cost = INT_MAX;
  while (cost > THRESHOLD_RECT) {
    candidate.clear();
    int x_rand = rand() % (map.info.width - 1);
    int y_rand = rand() % (map.info.height - 1);
    candidate = {x_rand, x_rand + 1, y_rand, y_rand + 1};
    cost = map_processing(candidate);
  }
  ROS_INFO("New initial point founded!");
  return candidate;
}

area_t Map::expand_rect(area_t previous) {
  if (!is_feasible(previous)) {
    area_t empty;
    return empty;
  }
  bool expandable = false;
  area_t next(previous);

  // x_lower
  if (next[0] > 0) {
    next[0]--;
    if (is_feasible(next))
      expandable = true;
    else
      next[0]++;
  }

  // x_upper
  if (next[1] < map.info.width) {
    next[1]++;
    if (is_feasible(next))
      expandable = true;
    else
      next[1]--;
  }

  // y_lower
  if (next[2] > 0) {
    next[2]--;
    if (is_feasible(next))
      expandable = true;
    else
      next[2]++;
  }

  // y_upper
  if (next[3] < map.info.height) {
    next[3]++;
    if (is_feasible(next))
      expandable = true;
    else
      next[3]--;
  }

  // Result
  if (expandable)
    return next;
  else {
    area_t empty;
    return empty;
  }
}

bool Map::is_overlap(area_t one, area_t another) {
  int left1 = one[0];
  int left2 = another[0];
  int right1 = one[1];
  int right2 = another[1];
  int bottom1 = one[2];
  int bottom2 = another[2];
  int top1 = one[3];
  int top2 = another[3];

  // The first rectangle is under the second or vice versa
  if (top1 < bottom2 || top2 < bottom1) {
    return false;
  }
  // The first rectangle is to the left of the second or vice versa
  if (right1 < left2 || right2 < left1) {
    return false;
  }
  // Rectangles overlap
  return true;
}

int Map::rect_area(area_t rect) {
  int diff_x = rect[1] - rect[0];
  int diff_y = rect[3] - rect[2];
  return diff_x * diff_y;
}

float Map::set_rectangles() {
  int free_cells = 0;
  for (int y = 0; y < map.info.height; y++) {
    for (int x = 0; x < map.info.width; x++) {
      int cell_value = map.data[x + (y * map.info.width)];
      if (cell_value != -1 && cell_value < THRESHOLD_OBST) free_cells++;
    }
  }
  int covered_cells = 0;
  float efficiency = 0.0f;
  while (efficiency < EFFICIENCY_MAP) {
    area_t new_area = select_point();
    area_t improved(new_area);
    ROS_INFO("Start improvment.");
    // Expand the rectangle as far as it possible
    while (improved.size() != 0) {
      new_area = improved;
      improved = expand_rect(new_area);
    }
    if (rect_area(new_area) > MIN_AREA) {
      rectangles.push_back(new_area);
      covered_cells += rect_area(new_area);
      efficiency = (float)covered_cells / (float)free_cells;
      ROS_INFO("Found new %i rectangle!", (int)rectangles.size());
      ROS_INFO("Efficiency %f", efficiency);
    }
  }
}

Map::path_t Map::area_corners(area_t rect) {
  path_t output;
  for (int x = 0; x < 2; x++)
    for (int y = 2; y < 4; y++) {
      point_t corner;
      corner.x = rect[x];
      corner.y = rect[y];
      corner.parent = &rect;
      output.push_back(corner);
    }
  return output;
}

Map::point_t Map::area_center(area_t rect) {
  point_t result;
  result.x = (rect[0] + rect[1]) / 2;
  result.y = (rect[2] + rect[3]) / 2;
  result.parent = &rect;
  return result;
}

double Map::p2p_dist(Map_sanitize::point_t one, Map_sanitize::point_t another) {
  int diff_x = one.x-another.x;
  int diff_y = one.y-another.y;
  double result = sqrt((diff_x*diff_x)+(diff_y*diff_y));
  return result;
}

void Map::rect_sort() {
  std::vector<area_t> unsorted = rectangles;
  rectangles.clear();
  point_t departure = pose;
  
  while(unsorted.size() != rectangles.size()){
    double min = 100000.0;
    area_t candidate;
    for(area_t each : unsorted) {
      point_t destination = area_center(each);
      double distance = p2p_dist(departure, destination);
      if(distance<min) {
        bool valid = true;
        for(area_t every : rectangles)
          if(every == each) valid = false;
        if(valid) {
          min = distance;
          candidate = each;
        }
      }
    }
    rectangles.push_back(candidate);
    departure = area_center(candidate);
  }
}

void Map::path_gen() {
  // From the left bottom corner
  for (area_t each : rectangles) {
    for (int y = each[2] + SANITIZE_GAP; y < each[3] - SANITIZE_GAP; y += SANITIZE_GAP) {
      // Snake trajectory
      for (int x = each[0] + SANITIZE_GAP; x < each[1] - SANITIZE_GAP; x += SANITIZE_GAP) {
        point_t right = {x, y, &each, true, INIT_ANGL};
        path.push(right);
      }
    }
  }
  ROS_INFO("Path was generated");
}
Map::Map() {
  Map_sanitize();
  map_exist = false;
  plan_exist = false;
}

void Map::map_proceed() {
  if ((!plan_exist) && map_exist) {
    ROS_INFO("Map processing started");
    float ratio = set_rectangles();
    plan_exist = true;
    ROS_INFO("Map processing completed with efficiency %f", ratio);
    rect_sort();
    ROS_INFO("The sort get %i rectangulars", (int)rectangles.size());
    path_gen();
  }
}

bool Map::is_goal_ready() {
  return pose_gotten && map_exist && plan_exist && (!path.empty());
}

double Map::angle() {
  return pose.angle;
}

move_base_msgs::MoveBaseGoal Map::goal_gen() {
  ROS_INFO("Setting goal");
  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose.header.frame_id = "base_link";
  goal.target_pose.header.stamp = ros::Time(0);
  point_t current_point = path.front();
  path.pop();
  //lamp = current_point.active;
  double x_bar = (current_point.x - pose.x) * 0.05;
  double y_bar = (current_point.y - pose.y) * 0.05;
  goal.target_pose.pose.position.x = (float)(x_bar*cos(pose.angle)-y_bar*sin(pose.angle));
  goal.target_pose.pose.position.y = (float)(x_bar*sin(pose.angle)+y_bar*cos(pose.angle));
  goal.target_pose.pose.position.z = 0.0f;
  goal.target_pose.pose.orientation.x = 0.0f;
  goal.target_pose.pose.orientation.y = 0.0f;
  goal.target_pose.pose.orientation.z = 0.0f;
  goal.target_pose.pose.orientation.w = INIT_ANGL;
  ROS_INFO("Goal: x=%f, y=%f", goal.target_pose.pose.position.x,
           goal.target_pose.pose.position.y);
  ROS_INFO("Target: x=%i, y=%i", current_point.x, current_point.y);
  ROS_INFO("Pose: x=%i, y=%i", pose.x, pose.y);
  return goal;
}