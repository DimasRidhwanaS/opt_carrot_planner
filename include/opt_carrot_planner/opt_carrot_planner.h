#ifndef OPT_CARROT_PLANNER_H
#define OPT_CARROT_PLANNER_H

#include <ros/ros.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <costmap_2d/costmap_2d.h>
#include <nav_core/base_global_planner.h>
#include <geometry_msgs/PoseStamped.h>
#include <angles/angles.h>
#include <base_local_planner/world_model.h>
#include <base_local_planner/costmap_model.h>
#include <vector>
#include <cmath>

namespace opt_carrot_planner {

class OptCarrotPlanner : public nav_core::BaseGlobalPlanner {
public:
    OptCarrotPlanner();
    OptCarrotPlanner(std::string name, costmap_2d::Costmap2DROS* costmap_ros);
    
    void initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros);
    bool makePlan(const geometry_msgs::PoseStamped& start,
                  const geometry_msgs::PoseStamped& goal,
                  std::vector<geometry_msgs::PoseStamped>& plan);

private:
    enum PlannerMode {
        GO_TO_GOAL,
        FOLLOW_OBSTACLE
    };
    
    costmap_2d::Costmap2DROS* costmap_ros_;
    costmap_2d::Costmap2D* costmap_;
    bool initialized_;
    
    double step_size_;
    double obstacle_threshold_;
    int safe_distance_;
    
    // Helper functions
    bool isObstacle(unsigned int mx, unsigned int my);
    bool worldToMap(double wx, double wy, unsigned int& mx, unsigned int& my);
    void mapToWorld(unsigned int mx, unsigned int my, double& wx, double& wy);
    double distance(double x1, double y1, double x2, double y2);
    bool onMLine(unsigned int x, unsigned int y, 
                 const std::vector<std::pair<int, int>>& m_line, 
                 int tolerance);
    void getLinePoints(unsigned int x0, unsigned int y0, 
                      unsigned int x1, unsigned int y1,
                      std::vector<std::pair<int, int>>& line);
    void moveToward(unsigned int current_x, unsigned int current_y,
                   unsigned int goal_x, unsigned int goal_y,
                   int& next_x, int& next_y);
    void followBoundary(unsigned int x, unsigned int y,
                       int& next_x, int& next_y);
    bool isValid(int mx, int my);
};

}

#endif