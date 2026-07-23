#include "common/moving_laser_scan.hpp"
#include "common/utils.hpp"
#include <cmath>

// Linear interpolation for geometry_msgs::msg::Point
// get geometry information
inline geometry_msgs::msg::Point linearInterpolatePoint(const geometry_msgs::msg::Point& a,
                                           const geometry_msgs::msg::Point& b,
                                           float t)
{
    //0<t<1
    geometry_msgs::msg::Point out;
    out.x = a.x + t * (b.x - a.x);
    out.y = a.y + t * (b.y - a.y);
    out.z = a.z + t * (b.z - a.z);
    return out;
}


MovingLaserScan::MovingLaserScan(const sensor_msgs::msg::LaserScan& scan,
                                 const Pose& start_pose,
                                 const Pose& end_pose)
{
    deskewScan(scan, start_pose, end_pose);
}

void MovingLaserScan::deskewScan(const sensor_msgs::msg::LaserScan& scan,
                                     const Pose& start_pose,
                                     const Pose& end_pose)
{
    const size_t num_rays = scan.ranges.size();
    rays_.clear();
    rays_.reserve(num_rays);

    // Extract yaw from quaternions (world-frame base yaw at scan start/end)
    const double yaw_start = yawFromQuaternion(start_pose.orientation);
    const double yaw_end = yawFromQuaternion(end_pose.orientation);
    
    // TODO: Calculate how much the robot body has rotated in total - delta_yaw
    (void)yaw_start; (void)yaw_end;
    double delta_yaw = yaw_end - yaw_start;
    while (delta_yaw > M_PI) delta_yaw -= 2.0 * M_PI;
    while (delta_yaw < -M_PI) delta_yaw += 2.0 * M_PI;
    // Iterate over all beams
    for (size_t i = 0; i < num_rays; ++i)
    {
        const float range = scan.ranges[i];

        // Drop garbage / under-range / out-of-range
        if (std::isnan(range) || range < scan.range_min || range > scan.range_max) {
            continue;
        }

        // TODO: Calculate how much this ray has rotated - delta_lidar
        // Hint: To calculate delta_lidar, check LiDAR Scan’s ROS message type “sensor_msgs/LaserScan” 
        // time period
        float t = 0.0f;
        if (num_rays > 1) {
            t = static_cast<float>(i) / static_cast<float>(num_rays - 1);
        }
        double delta_lidar = scan.angle_min + static_cast<double>(i) * scan.angle_increment;

        // TODO: ray.theta = delta_lidar + a fraction of delta_yaw

        InterpolatedRay ray;
        // ray.origin = ?  // Hint: use linearInterpolatePoint()
        // ray.theta  = ? 
        // ray.range  = ?  // Does range change?
        ray.origin = linearInterpolatePoint(start_pose.position, end_pose.position, t);
        ray.theta = yaw_start + delta_lidar + t * delta_yaw;
        ray.range = range;
        rays_.push_back(ray);
    }
}