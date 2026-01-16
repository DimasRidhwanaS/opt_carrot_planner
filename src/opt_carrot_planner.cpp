#include "opt_carrot_planner/opt_carrot_planner.h"
#include <pluginlib/class_list_macros.h>

PLUGINLIB_EXPORT_CLASS(opt_carrot_planner::OptCarrotPlanner, nav_core::BaseGlobalPlanner)

namespace opt_carrot_planner {

OptCarrotPlanner::OptCarrotPlanner() : 
    costmap_ros_(NULL), 
    costmap_(NULL),
    initialized_(false),
    step_size_(0.1),
    obstacle_threshold_(253),
    safe_distance_(3) {
}

OptCarrotPlanner::OptCarrotPlanner(std::string name, costmap_2d::Costmap2DROS* costmap_ros) :
    costmap_ros_(NULL), 
    costmap_(NULL),
    initialized_(false),
    step_size_(0.1),
    obstacle_threshold_(253),
    safe_distance_(3) {
    initialize(name, costmap_ros);
}

void OptCarrotPlanner::initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros) {
    if (!initialized_) {
        costmap_ros_ = costmap_ros;
        costmap_ = costmap_ros_->getCostmap();
        
        ros::NodeHandle private_nh("~/" + name);
        private_nh.param("step_size", step_size_, 0.1);
        private_nh.param("obstacle_threshold", obstacle_threshold_, 253.0);
        private_nh.param("safe_distance", safe_distance_, 3);
        
        initialized_ = true;
        ROS_INFO("OptCarrotPlanner initialized successfully");
    } else {
        ROS_WARN("OptCarrotPlanner has already been initialized");
    }
}

bool OptCarrotPlanner::makePlan(const geometry_msgs::PoseStamped& start,
                                const geometry_msgs::PoseStamped& goal,
                                std::vector<geometry_msgs::PoseStamped>& plan) {
    if (!initialized_) {
        ROS_ERROR("OptCarrotPlanner has not been initialized");
        return false;
    }
    
    plan.clear();
    
    // Convert start to map coordinates
    unsigned int start_mx, start_my;
    if (!worldToMap(start.pose.position.x, start.pose.position.y, start_mx, start_my)) {
        ROS_WARN("Start position is out of bounds, using closest valid point");
        start_mx = std::max(0, std::min((int)costmap_->getSizeInCellsX() - 1, 
                           (int)((start.pose.position.x - costmap_->getOriginX()) / costmap_->getResolution())));
        start_my = std::max(0, std::min((int)costmap_->getSizeInCellsY() - 1,
                           (int)((start.pose.position.y - costmap_->getOriginY()) / costmap_->getResolution())));
    }
    
    // Convert goal to map coordinates - allow goal outside bounds
    int goal_mx = (int)((goal.pose.position.x - costmap_->getOriginX()) / costmap_->getResolution());
    int goal_my = (int)((goal.pose.position.y - costmap_->getOriginY()) / costmap_->getResolution());
    
    // Generate M-line (straight line from start to goal)
    std::vector<std::pair<int, int>> m_line;
    getLinePoints(start_mx, start_my, goal_mx, goal_my, m_line);
    
    // Bug algorithm implementation
    int current_x = start_mx;
    int current_y = start_my;
    PlannerMode mode = GO_TO_GOAL;
    
    int hit_point_x = 0, hit_point_y = 0;
    int max_iterations = costmap_->getSizeInCellsX() * costmap_->getSizeInCellsY();
    int iterations = 0;
    
    while (iterations < max_iterations) {
        iterations++;
        
        // Add current position to plan (only if within bounds)
        if (isValid(current_x, current_y)) {
            double wx, wy;
            mapToWorld(current_x, current_y, wx, wy);
            geometry_msgs::PoseStamped pose;
            pose.header.stamp = ros::Time::now();
            pose.header.frame_id = costmap_ros_->getGlobalFrameID();
            pose.pose.position.x = wx;
            pose.pose.position.y = wy;
            pose.pose.position.z = 0.0;
            pose.pose.orientation.w = 1.0;
            plan.push_back(pose);
        }
        
        // Check if reached goal
        if (distance(current_x, current_y, goal_mx, goal_my) < 2.0) {
            ROS_INFO("Goal reached!");
            return true;
        }
        
        if (mode == GO_TO_GOAL) {
            // Try to move straight toward goal
            int next_x, next_y;
            moveToward(current_x, current_y, goal_mx, goal_my, next_x, next_y);
            
            // Only check for obstacles if next position is within bounds
            if (isValid(next_x, next_y) && isObstacle(next_x, next_y)) {
                // Hit obstacle - switch to follow mode
                mode = FOLLOW_OBSTACLE;
                hit_point_x = current_x;
                hit_point_y = current_y;
                ROS_DEBUG("Obstacle detected, switching to FOLLOW_OBSTACLE mode");
            } else {
                current_x = next_x;
                current_y = next_y;
            }
        } 
        else if (mode == FOLLOW_OBSTACLE) {
            // Follow obstacle boundary
            int next_x, next_y;
            followBoundary(current_x, current_y, next_x, next_y);
            current_x = next_x;
            current_y = next_y;
            
            // Check if back on M-line and closer to goal
            if (onMLine(current_x, current_y, m_line, 2)) {
                double current_dist = distance(current_x, current_y, goal_mx, goal_my);
                double hit_dist = distance(hit_point_x, hit_point_y, goal_mx, goal_my);
                
                if (current_dist < hit_dist) {
                    mode = GO_TO_GOAL;
                    ROS_DEBUG("Back on M-line, switching to GO_TO_GOAL mode");
                }
            }
        }
    }
    
    ROS_WARN("Max iterations reached without finding goal");
    return !plan.empty();
}

bool OptCarrotPlanner::isObstacle(unsigned int mx, unsigned int my) {
    if (!isValid(mx, my)) {
        return true;
    }
    
    // Check surrounding area for safety margin
    for (int dx = -safe_distance_; dx <= safe_distance_; dx++) {
        for (int dy = -safe_distance_; dy <= safe_distance_; dy++) {
            int check_x = mx + dx;
            int check_y = my + dy;
            
            if (isValid(check_x, check_y)) {
                unsigned char cost = costmap_->getCost(check_x, check_y);
                if (cost >= obstacle_threshold_) {
                    return true;
                }
            }
        }
    }
    return false;
}

bool OptCarrotPlanner::worldToMap(double wx, double wy, unsigned int& mx, unsigned int& my) {
    return costmap_->worldToMap(wx, wy, mx, my);
}

void OptCarrotPlanner::mapToWorld(unsigned int mx, unsigned int my, double& wx, double& wy) {
    costmap_->mapToWorld(mx, my, wx, wy);
}

double OptCarrotPlanner::distance(double x1, double y1, double x2, double y2) {
    return std::sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
}

bool OptCarrotPlanner::onMLine(unsigned int x, unsigned int y,
                               const std::vector<std::pair<int, int>>& m_line,
                               int tolerance) {
    for (const auto& point : m_line) {
        if (distance(x, y, point.first, point.second) < tolerance) {
            return true;
        }
    }
    return false;
}

void OptCarrotPlanner::getLinePoints(unsigned int x0, unsigned int y0,
                                     unsigned int x1, unsigned int y1,
                                     std::vector<std::pair<int, int>>& line) {
    // Bresenham's line algorithm
    int dx = std::abs((int)x1 - (int)x0);
    int dy = std::abs((int)y1 - (int)y0);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;
    
    int x = x0;
    int y = y0;
    
    while (true) {
        line.push_back(std::make_pair(x, y));
        
        if (x == x1 && y == y1) {
            break;
        }
        
        int e2 = 2 * err;
        if (e2 > -dy) {
            err -= dy;
            x += sx;
        }
        if (e2 < dx) {
            err += dx;
            y += sy;
        }
    }
}

void OptCarrotPlanner::moveToward(unsigned int current_x, unsigned int current_y,
                                  unsigned int goal_x, unsigned int goal_y,
                                  int& next_x, int& next_y) {
    int dx = (int)goal_x - (int)current_x;
    int dy = (int)goal_y - (int)current_y;
    double dist = std::sqrt(dx * dx + dy * dy);
    
    if (dist < 1.0) {
        next_x = goal_x;
        next_y = goal_y;
        return;
    }
    
    // Move one step toward goal
    double step = 1.0;
    next_x = current_x + (int)(dx / dist * step);
    next_y = current_y + (int)(dy / dist * step);
}

void OptCarrotPlanner::followBoundary(unsigned int x, unsigned int y,
                                      int& next_x, int& next_y) {
    // 8-connected neighbors, clockwise from right
    int dx[] = {1, 1, 0, -1, -1, -1, 0, 1};
    int dy[] = {0, 1, 1, 1, 0, -1, -1, -1};
    
    // Try each direction using right-hand rule
    for (int i = 0; i < 8; i++) {
        int test_x = x + dx[i];
        int test_y = y + dy[i];
        
        if (isValid(test_x, test_y) && !isObstacle(test_x, test_y)) {
            next_x = test_x;
            next_y = test_y;
            return;
        }
    }
    
    // If stuck, stay in place
    next_x = x;
    next_y = y;
}

bool OptCarrotPlanner::isValid(int mx, int my) {
    return (mx >= 0 && mx < (int)costmap_->getSizeInCellsX() &&
            my >= 0 && my < (int)costmap_->getSizeInCellsY());
}

}  // namespace opt_carrot_planner