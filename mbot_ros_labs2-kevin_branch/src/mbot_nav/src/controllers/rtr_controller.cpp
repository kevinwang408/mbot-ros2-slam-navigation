#include "controllers/rtr_controller.hpp"
#include <rclcpp/rclcpp.hpp>
#include <algorithm>  // std::clamp

// set the path
void RTRController::setPlan(const std::vector<geometry_msgs::msg::Pose2D>& waypoints,
                            double current_x, double current_y)
{
    if (waypoints.empty()) return;
    // goal queue should be the container which stores the waypoints that the robot will follow
    goal_queue_.clear();
    resetPID();
    for (const auto& p : waypoints) goal_queue_.push_back(p);

    // Skip waypoints already within reach
    while (!goal_queue_.empty()) {
        const auto& front = goal_queue_.front();
        double dx = front.x - current_x;
        double dy = front.y - current_y;
        // if the distance between the current position and the front of the queue is smaller than the threshold, pop it out
        if (std::sqrt(dx*dx + dy*dy) < dist_thresh_) {
            goal_queue_.erase(goal_queue_.begin());
        } else {
            break;
        }
    }
    // get the first goal
    if (!goal_queue_.empty()) {
        goal_x_       = goal_queue_.front().x;
        goal_y_       = goal_queue_.front().y;
        goal_theta_   = goal_queue_.front().theta;
        goal_queue_.erase(goal_queue_.begin());
        goal_received_ = true;
    } else {
        goal_received_ = false;
    }
}
// compute velocity commands based on current pose and goal
// x and y are the current position, theta is the current orientation
geometry_msgs::msg::Twist RTRController::computeVelocityCommands(double x, double y, double theta)
{
    geometry_msgs::msg::Twist cmd;
    // empty cmd by default, if no goal received, the robot will stop
    if (!goal_received_) return cmd;

    double dx           = goal_x_ - x;
    double dy           = goal_y_ - y;
    double target_angle = std::atan2(dy, dx);
    // distance error and angle error
    double dist_error     = std::sqrt(dx*dx + dy*dy);
    double angle_error  = wrapToPi(target_angle - theta);
    const bool is_intermediate = !goal_queue_.empty();
    const double reach_thresh = is_intermediate ? waypoint_dist_thresh_ : dist_thresh_;
    //double ang_error_last_ = 0.0;

    if (dist_error > reach_thresh && std::fabs(angle_error) > rotate_thresh_) {
        // STATE 1: rotate toward target
        if (last_state_ != State::ROTATE) {
            ang_error_last_ = angle_error;  // seed D-term to avoid derivative kick
            ang_error_sum_ = 0.0;
            last_state_ = State::ROTATE;
        }
        //for ki
        ang_error_sum_ += angle_error * dt_;
        ang_error_sum_ = std::clamp(ang_error_sum_, -integral_limit_, integral_limit_);
        double angle_error_derivative = (angle_error - ang_error_last_) / dt_;
        cmd.linear.x = 0.0;
        cmd.angular.z = Kp_ang * angle_error + Ki_ang * ang_error_sum_ + Kd_ang * angle_error_derivative;
        ang_error_last_ = angle_error;
    }
    else if (dist_error > reach_thresh) {
        // STATE 2: drive forward with heading correction
        if (last_state_ != State::TRANSLATE) {
            lin_error_last_ = dist_error;   // seed D-term
            ang_error_last_ = angle_error;
            lin_error_sum_ = 0.0;
            last_state_ = State::TRANSLATE;
        }
        double lin_error_derivative = (dist_error - lin_error_last_) / dt_;
        double angle_error_derivative = (angle_error - ang_error_last_) / dt_;
        lin_error_sum_ += dist_error * dt_;
        lin_error_sum_ = std::clamp(lin_error_sum_, -integral_limit_, integral_limit_);
        cmd.linear.x = Kp_lin * dist_error + Ki_lin * lin_error_sum_ + Kd_lin * lin_error_derivative;
        // Slow down aggressively if heading still needs correction.
        double heading_scale = 1.0;
        if (std::fabs(angle_error) > heading_slowdown_thresh_) {
            heading_scale = std::clamp(1.0 - (std::fabs(angle_error) - heading_slowdown_thresh_) /
                                                 (rotate_thresh_ - heading_slowdown_thresh_),
                                       0.2, 1.0);
        }

        double max_speed = std::clamp(dist_error * 1.2, 0.0, 0.16) * heading_scale;
        cmd.linear.x = std::clamp(cmd.linear.x, 0.0, max_speed);
        // Keep heading corrections modest while translating to avoid swinging past the path.
        cmd.angular.z = std::clamp(Kp_ang * angle_error + 0.5 * Kd_ang * angle_error_derivative,
                                   -0.35, 0.35);
        lin_error_last_ = dist_error;
        ang_error_last_ = angle_error;
    }
    else if (!goal_queue_.empty()) {
        // Switch to the next waypoint immediately instead of creeping forward past the current one.
        loadNextGoal();
        resetPID();
        return computeVelocityCommands(x, y, theta);
    }
    else {
        // STATE 3: rotate to final orientation
        if (last_state_ != State::FINAL_ROTATE) {
            ang_error_last_ = wrapToPi(goal_theta_ - theta);  // seed D-term
            ang_error_sum_ = 0.0;
            last_state_ = State::FINAL_ROTATE;
        }
        double final_angle_error = wrapToPi(goal_theta_ - theta);
        double final_angle_error_derivative = (final_angle_error - ang_error_last_) / dt_;
        cmd.linear.x = 0.0;
        cmd.angular.z = Kp_ang * final_angle_error + Kd_ang * final_angle_error_derivative;
        ang_error_last_ = final_angle_error;
        
    }

    // Safety limits
    // slow mode
    // cmd.linear.x  = std::clamp(cmd.linear.x,  -0.2, 0.2);
    // cmd.angular.z = std::clamp(cmd.angular.z, -0.75, 0.75);
    // orig mode
    cmd.linear.x  = std::clamp(cmd.linear.x,  -0.3, 0.3);
    cmd.angular.z = std::clamp(cmd.angular.z, -1.0, 1.0);
    // fast mode
    // cmd.linear.x  = std::clamp(cmd.linear.x,  -0.8, 0.8);
    // cmd.angular.z = std::clamp(cmd.angular.z, -3.14, 3.14);

    double final_angle_error = wrapToPi(goal_theta_ - theta);

    // For intermediate waypoints: skip as soon as close enough (no need to align heading)
    if (is_intermediate && dist_error < reach_thresh) {
        loadNextGoal();
        resetPID();
    }
    // For final waypoint: must also align heading
    else if (!is_intermediate && dist_error < reach_thresh && std::fabs(final_angle_error) < angle_thresh_) {
        loadNextGoal();
        resetPID();
    }
    // Overshoot detection for intermediate waypoints: already passed it, skip
    else if (is_intermediate && dist_error < 0.3) {
        const double heading_x = std::cos(theta);
        const double heading_y = std::sin(theta);
        // If the waypoint lies behind the robot while already close, treat it as passed.
        if (dx * heading_x + dy * heading_y < 0.0) {
            loadNextGoal();
            resetPID();
        }
    }
    return cmd;
}

void RTRController::resetPID()
{
    lin_error_sum_ = lin_error_last_ = 0.0;
    ang_error_sum_ = ang_error_last_ = 0.0;
    last_state_ = State::IDLE;
}

void RTRController::loadNextGoal()
{
    if (!goal_queue_.empty()) {
        goal_x_     = goal_queue_.front().x;
        goal_y_     = goal_queue_.front().y;
        goal_theta_ = goal_queue_.front().theta;
        goal_queue_.erase(goal_queue_.begin());
        RCLCPP_INFO(rclcpp::get_logger("rtr_controller"), "Moving to next goal at %.2f %.2f", goal_x_, goal_y_);
    } else {
        goal_received_ = false;
    }
}
