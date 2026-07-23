#pragma once

#include "geometry_msgs/msg/pose2_d.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "mbot_interfaces/msg/pose2_d_array.hpp"
#include "obstacle_distance_grid.hpp"

#include <vector>
#include <unordered_map>
#include <queue>
// return the priority of a node in the A* algorithm, which is the sum of the g-cost (cost to reach this node from the start) and h-cost (heuristic cost to reach the goal from this node)
// 
struct AStarNode {
    int x, y;         // grid coordinates
    float cost;       // g-cost - cost to get here from the start.
    float priority;   // f-cost = g-cost + h-cost
    //if this operator is true
    //in the priority queue, the node with the lowest priority (f-cost) will be popped first
    bool operator>(const AStarNode& other) const {
        return priority > other.priority;
    }
};

class AStarPlanner {
public:
    AStarPlanner() = default;

    bool planPath(const ObstacleDistanceGrid& dist_grid,
                  const geometry_msgs::msg::Pose2D& start,
                  const geometry_msgs::msg::Pose2D& goal,
                  mbot_interfaces::msg::Pose2DArray& path);

private:
    float heuristic(int x1, int y1, int x2, int y2);

    std::vector<std::pair<int, int>> backtraceWaypoints(
        const std::unordered_map<int, int>& came_from, int goal_idx, int width);

    mbot_interfaces::msg::Pose2DArray smoothPath(
        const ObstacleDistanceGrid& dist_grid,
        const mbot_interfaces::msg::Pose2DArray& raw_path);

    bool isLineFree(const ObstacleDistanceGrid& dist_grid,
                    float x0, float y0,
                    float x1, float y1);

    int toIndex(int x, int y, int width) const { return y * width + x; }

    float inflation_radius_ = 0.22f;  // hard cutoff: no path closer than this to walls
    float proximity_cost_radius_ = 0.45f; // soft penalty zone radius
    float proximity_cost_weight_ = 3.0f;  // penalty weight for cells near walls
};
