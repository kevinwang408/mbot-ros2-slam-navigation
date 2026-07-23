#include "frontier_explorer.hpp"
#include <queue>
#include <map>
#include <limits>
#include "rclcpp/rclcpp.hpp"

std::optional<geometry_msgs::msg::Pose2D> FrontierExplorer::selectGoal(
    const geometry_msgs::msg::Pose2D &robot_pose,
    const ObstacleDistanceGrid &dist_grid)
{
    // Convert robot pose to grid coordinates
    int robot_gx = static_cast<int>((robot_pose.x - dist_grid.getOrigin().position.x) / dist_grid.getResolution());
    int robot_gy = static_cast<int>((robot_pose.y - dist_grid.getOrigin().position.y) / dist_grid.getResolution());

    // Detect frontier cells
    auto raw_frontiers = detectFrontiers(robot_gx, robot_gy, dist_grid);

    if (raw_frontiers.empty()) {
        RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "No frontiers found");
        return std::nullopt;
    }

    RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "Found %zu frontier points", raw_frontiers.size());

    // Cluster frontiers by distance
    auto clustered = clusterFrontiers(raw_frontiers);

    // Pick the closest frontier cluster
    double closest_distance = std::numeric_limits<double>::max();
    geometry_msgs::msg::Point best_frontier;

    for (const auto& centroid : clustered) {
        double dx = centroid.x - robot_pose.x;
        double dy = centroid.y - robot_pose.y;
        double distance = std::sqrt(dx * dx + dy * dy);

        // Skip if too close to robot
        if (distance < min_frontier_distance) {
            continue;
        }

        // Skip if goal is too close to an obstacle
        int goal_gx = static_cast<int>((centroid.x - dist_grid.getOrigin().position.x) / dist_grid.getResolution());
        int goal_gy = static_cast<int>((centroid.y - dist_grid.getOrigin().position.y) / dist_grid.getResolution());
        if (dist_grid.isCellInGrid(goal_gx, goal_gy) &&
            dist_grid.getDistance(goal_gx, goal_gy) < robot_clearance) {
            continue;
        }

        if (distance < closest_distance) {
            closest_distance = distance;
            best_frontier = centroid;
        }
    }

    // Check if we found a valid frontier
    if (closest_distance == std::numeric_limits<double>::max()) {
        RCLCPP_INFO(rclcpp::get_logger("frontier_explorer"), "No valid frontiers (all too close)");
        return std::nullopt;
    }

    // Calculate heading toward the frontier
    double dx = best_frontier.x - robot_pose.x;
    double dy = best_frontier.y - robot_pose.y;
    double approach_angle = std::atan2(dy, dx);

    geometry_msgs::msg::Pose2D goal;
    goal.x = best_frontier.x;
    goal.y = best_frontier.y;
    goal.theta = approach_angle;

    return goal;
}

std::vector<geometry_msgs::msg::Point> FrontierExplorer::detectFrontiers(
    int robot_gx, int robot_gy,
    const ObstacleDistanceGrid &dist_grid)
{
    int width = dist_grid.getWidth();
    int height = dist_grid.getHeight();
    std::vector<geometry_msgs::msg::Point> frontier_points;

    // TODO: How would you define and find frontiers
    // use isFrontierCell()
    (void)robot_gx; (void)robot_gy;
    // scan the grid and find all frontier cells, convert them to world coordinates and add to frontier_points
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            if (isFrontierCell(x, y, dist_grid)) {
                frontier_points.push_back(gridToWorld(x, y, dist_grid));
            }
        }
    }

    return frontier_points;
}

// input all the frontier points
// return the centroids of clusters of frontier points
std::vector<geometry_msgs::msg::Point> FrontierExplorer::clusterFrontiers(
    const std::vector<geometry_msgs::msg::Point> &frontiers)
{
    if (frontiers.empty()) return {};
    
    std::vector<geometry_msgs::msg::Point> centroids;

    // TODO: we cluster frontiers to centroids and return the vector
    // Greedy clustering: each point joins the nearest existing cluster within
    // max_cluster_link_distance; otherwise starts a new cluster.
    // cluster act as a 2D array
    // index and store the points in that cluster
    std::vector<std::vector<geometry_msgs::msg::Point>> clusters;
    
    for (const auto& pt : frontiers) {
        int best_cluster = -1;
        double best_dist = max_cluster_link_distance;

        for (int i = 0; i < static_cast<int>(clusters.size()); ++i) {
            const auto& c = clusters[i].back();
            double dx = pt.x - c.x;
            double dy = pt.y - c.y;
            double d = std::sqrt(dx * dx + dy * dy);
            if (d <= best_dist) {
                best_dist = d;
                best_cluster = i;
            }
        }
        // Add to best cluster or start new one
        // if find the best cluster within distance
        // add to that cluster, otherwise start a new cluster with this point
        if (best_cluster >= 0) {
            clusters[best_cluster].push_back(pt);
        } else {
            clusters.push_back({pt});
        }
    }
    // find the centroid of each cluster and add to centroids
    for (const auto& cluster : clusters) {
        geometry_msgs::msg::Point centroid;
        centroid.z = 0.0;
        for (const auto& p : cluster) {
            centroid.x += p.x;
            centroid.y += p.y;
        }
        centroid.x /= cluster.size();
        centroid.y /= cluster.size();
        centroids.push_back(centroid);
    }

    return centroids;
}

bool FrontierExplorer::isFrontierCell(int x, int y, const ObstacleDistanceGrid &dist_grid)
{
    // Must be in bounds
    if (!dist_grid.isCellInGrid(x, y)) {
        return false;
    }

    // Must be a free cell: not unknown (-1) and not occupied (>= 50)
    int8_t occ = dist_grid.getOccupancy(x, y);
    if (occ < 0 || occ >= 50) {
        return false;
    }

    // Must be adjacent to unknown cell (8-connectivity)
    const int dx[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    const int dy[8] = {0, 0, -1, 1, -1, 1, -1, 1};

    for (int i = 0; i < 8; ++i) {
        int nx = x + dx[i];
        int ny = y + dy[i];
        if (!dist_grid.isCellInGrid(nx, ny)) {
            return true;  // Map boundary = potentially unexplored
        }
        if (dist_grid.getOccupancy(nx, ny) == -1) {
            return true;  // Adjacent to unknown
        }
    }

    return false;
}

geometry_msgs::msg::Point FrontierExplorer::gridToWorld(
    int x, int y,
    const ObstacleDistanceGrid &dist_grid)
{
    geometry_msgs::msg::Point pt;
    pt.x = dist_grid.getOrigin().position.x + (x + 0.5) * dist_grid.getResolution();
    pt.y = dist_grid.getOrigin().position.y + (y + 0.5) * dist_grid.getResolution();
    pt.z = 0.0;
    return pt;
}
