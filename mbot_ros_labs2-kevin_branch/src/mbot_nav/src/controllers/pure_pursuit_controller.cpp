#include "controllers/pure_pursuit_controller.hpp"
#include <algorithm>
#include <cmath>

void PurePursuitController::setPlan(
    const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
    double /*current_x*/, double /*current_y*/)
{
    path_ = waypoints;
}

geometry_msgs::msg::Twist PurePursuitController::computeVelocityCommands(double x, double y, double theta)
{
    geometry_msgs::msg::Twist cmd;
    if (path_.empty()) return cmd;
    // TODO
    // There are parameters defined in pure_pursuit_controller.hpp
    // You don't have to use all of them, treat them as hints

    // Check distance to the final goal
    double dx = path_.back().x - x;
    double dy = path_.back().y - y;
    double dist_to_goal = std::sqrt(dx * dx + dy * dy);
    
    if (dist_to_goal < goal_threshold) {
        // Close enough to goal — correct final heading, then stop
        double heading_error = wrapToPi(path_.back().theta - theta);
        if (std::fabs(heading_error) < heading_threshold) {
            path_.clear();  // goal reached
            return cmd;
        }
        cmd.angular.z = std::clamp(angular_gain * heading_error,
                                   -angular_speed_limit, angular_speed_limit);
        return cmd;
    }

    // Find the lookahead point on the path
    double lx, ly;
    if (!findLookaheadPoint(x, y, lx, ly)) {
        // Only the final waypoint remains — drive directly toward it
        lx = path_.back().x;
        ly = path_.back().y;
    }

    // Transform lookahead point into robot-local coordinates
    double dx_l = lx - x;
    double dy_l = ly - y;
    double local_x =  std::cos(theta) * dx_l + std::sin(theta) * dy_l;
    double local_y = -std::sin(theta) * dx_l + std::cos(theta) * dy_l;

    // If the lookahead point is behind the robot, rotate in place first
    if (local_x < 0.0) {
        double angle_to_target = std::atan2(local_y, local_x);
        cmd.angular.z = std::clamp(angular_gain * angle_to_target,
                                   -angular_speed_limit, angular_speed_limit);
        return cmd;
    }

    // Pure pursuit curvature: κ = 2·y_local / L²
    // calculate curvature and convert to angular velocity
    double L_sq = local_x * local_x + local_y * local_y;
    double curvature = (L_sq > 1e-6) ? 2.0 * local_y / L_sq : 0.0;

    cmd.linear.x = linear_speed;
    cmd.angular.z = std::clamp(linear_speed * curvature,
                               -angular_speed_limit, angular_speed_limit);

    return cmd;
}

bool PurePursuitController::findLookaheadPoint(
    double x, double y, double& target_x, double& target_y)
{
    // Need at least 2 points to form a segment
    if (path_.size() <= 1) return false;
    // TODO: Implement the lookahead point calculation
    // Pop passed waypoints: if the robot's projection onto the first segment
    // is beyond the segment end, the robot has passed it — discard the front point.
    while (path_.size() > 2) {
        // 0 is the first point, 1 is the second point. Check if projection of (x,y) onto segment 0-1 is beyond point 1.
        double seg_x = path_[1].x - path_[0].x;
        double seg_y = path_[1].y - path_[0].y;
        double seg_len_sq = seg_x * seg_x + seg_y * seg_y;
        // to small segment length — treat as passed and pop
        if (seg_len_sq < 1e-9) {
            path_.erase(path_.begin());
            continue;
        }
        // projection parameter t of (x,y) onto segment 0-1: t=0 at point 0, t=1 at point 1
        double t = ((x - path_[0].x) * seg_x + (y - path_[0].y) * seg_y) / seg_len_sq;
        if (t > 1.0) {
            path_.erase(path_.begin());
        } else {
            break;
        }
    }

    if (path_.size() <= 1) return false;

    // Search each path segment for the intersection with the lookahead circle
    // (circle centred at (x,y) with radius lookahead_distance).
    for (size_t i = 0; i + 1 < path_.size(); ++i) {
        // the end point of the segment must be outside the lookahead circle, otherwise we would have popped it
        double seg_x = path_[i + 1].x - path_[i].x;
        double seg_y = path_[i + 1].y - path_[i].y;
        // the start point of the segment 
        double off_x = path_[i].x - x;
        double off_y = path_[i].y - y;

        double a = seg_x * seg_x + seg_y * seg_y;
        double b = 2.0 * (off_x * seg_x + off_y * seg_y);
        double c = off_x * off_x + off_y * off_y
                   - lookahead_distance * lookahead_distance;
        double disc = b * b - 4.0 * a * c;

        if (disc >= 0.0 && a > 1e-9) {
            double sqrt_disc = std::sqrt(disc);
            // Take the farther intersection (more progress along the path)
            double t = (-b + sqrt_disc) / (2.0 * a);
            if (t >= 0.0 && t <= 1.0) {
                target_x = path_[i].x + t * seg_x;
                target_y = path_[i].y + t * seg_y;
                return true;
            }
        }
    }

    // No segment intersection — all remaining points are inside the circle.
    // Aim at the farthest point on the path.
    target_x = path_.back().x;
    target_y = path_.back().y;
    return true;
}
