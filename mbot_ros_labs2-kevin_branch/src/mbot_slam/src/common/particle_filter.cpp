#include "common/particle_filter.hpp"
#include "common/utils.hpp"
#include "common/moving_laser_scan.hpp"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <rclcpp/rclcpp.hpp>

// Constructor
ParticleFilter::ParticleFilter()
: num_particles_(NUM_PARTICLES),
  action_model_(),
  sensor_model_()
{
    particle_cloud_.particles.resize(num_particles_);

    std::random_device seed_source;
    random_gen = std::mt19937(seed_source());
}
// initialize the particle filter with the initial pose and odometry reading
void ParticleFilter::initialize(const geometry_msgs::msg::Pose& pose,
                                const nav_msgs::msg::Odometry& odom)
{
    global_localization_ = false;
    //weight = 1/400 for every particle, uniform distribution
    const double w = 1.0 / static_cast<double>(num_particles_);
    RCLCPP_INFO(rclcpp::get_logger("particle_filter"), 
                "uniform weight initialization %f", w);
    for (auto& p : particle_cloud_.particles) {
        p.pose   = pose;
        p.weight = w;
    }
    pose_estimate_ = pose;
    action_model_.initialize(odom);
}

// Helper: sample a random pose inside a free cell on the map
geometry_msgs::msg::Pose ParticleFilter::sampleRandomFreePose(
    const nav_msgs::msg::OccupancyGrid& map)
{
    const auto& info = map.info;
    // Collect indices of all free cells (value == 0)
    std::vector<int> free_indices;
    free_indices.reserve(map.data.size() / 4);
    for (size_t i = 0; i < map.data.size(); ++i) {
        if (map.data[i] == 0) free_indices.push_back(static_cast<int>(i));
    }

    std::uniform_int_distribution<size_t> cell_dist(0, free_indices.size() - 1);
    std::uniform_real_distribution<double> subpixel(0.0, info.resolution);
    std::uniform_real_distribution<double> yaw_dist(-M_PI, M_PI);

    int idx = free_indices[cell_dist(random_gen)];
    int cy  = idx / info.width;
    int cx  = idx % info.width;

    geometry_msgs::msg::Pose pose;
    pose.position.x = info.origin.position.x + (cx + 0.5) * info.resolution + subpixel(random_gen);
    pose.position.y = info.origin.position.y + (cy + 0.5) * info.resolution + subpixel(random_gen);
    pose.position.z = 0.0;
    pose.orientation = quaternionFromYaw(yaw_dist(random_gen));
    return pose;
}

// Global localization: scatter particles uniformly over all free cells in the map
void ParticleFilter::initializeGlobal(const nav_msgs::msg::OccupancyGrid& map,
                                      const nav_msgs::msg::Odometry& odom)
{
    global_localization_ = true;
    const double w = 1.0 / static_cast<double>(num_particles_);
    RCLCPP_INFO(rclcpp::get_logger("particle_filter"),
                "Global localization: scattering %d particles over free space", num_particles_);
    // scatter the particles over the free space
    for (auto& p : particle_cloud_.particles) {
        p.pose   = sampleRandomFreePose(map);
        p.weight = w;
    }
    pose_estimate_ = particle_cloud_.particles[0].pose;
    action_model_.initialize(odom);
}

// Main update cycle
geometry_msgs::msg::Pose ParticleFilter::update(const nav_msgs::msg::Odometry&     odom,
                                                const sensor_msgs::msg::LaserScan& scan,
                                                const nav_msgs::msg::OccupancyGrid& map)
{
    // used to check if the robot has moved enough to warrant an update
    bool moved = action_model_.processOdometry(odom);
    if (moved) {
        // only update estimate pose if the robot has moved
        const nav2_msgs::msg::ParticleCloud parent_cloud = particle_cloud_;
        // use the action model to propagate particles based on odometry, then weight them based on the scan and map, then resample
        nav2_msgs::msg::ParticleCloud proposal  = action_model_.propagateParticles(particle_cloud_);
        // use the sensor model to weight the particles based on the scan and map
        nav2_msgs::msg::ParticleCloud posterior = sensor_model_.weightParticles(proposal, parent_cloud, scan, map);
        // compute the pose estimate as the weighted average of the particles, then resample the particles based on their weights
        pose_estimate_  = computeEstimatePose(posterior);
        particle_cloud_ = resampleParticles(posterior);

        // During global localization, inject random free-space particles to aid convergence
        if (global_localization_) {
            reinvigorateParticles(particle_cloud_, map);
        }
    }

    return pose_estimate_;
}
// resample the particles
// the higher weighted particles are more likely to be sampled, but all particles have a chance to be sampled
nav2_msgs::msg::ParticleCloud ParticleFilter::resampleParticles(const nav2_msgs::msg::ParticleCloud& cloud) const
{
    nav2_msgs::msg::ParticleCloud resampled;
    resampled.particles.reserve(num_particles_);

    std::uniform_real_distribution<double> unif(0.0, 1.0 / num_particles_);
    double random_offset = unif(random_gen);

    double step = 1.0 / num_particles_;
    // c = cumulative weight, i = index of particle with cumulative weight just greater than U
    double c = cloud.particles[0].weight;
    int i = 0;

    for (int m = 0; m < num_particles_; ++m) {
        double U = random_offset + m * step;
        // find out which particle corresponds to U
        while (U > c && i < num_particles_ - 1) {
            ++i;
            c += cloud.particles[i].weight;
        }
        nav2_msgs::msg::Particle p;
        p.pose   = cloud.particles[i].pose;
        p.weight = step;
        //push the particle with the corresponding weight into the resampled cloud
        resampled.particles.push_back(p);
    }

    return resampled;
}

// (Optional) Replace a fraction of low-quality particles with random poses
// to recover from catastrophic localization failure ("kidnapped robot").
void ParticleFilter::reinvigorateParticles(nav2_msgs::msg::ParticleCloud& cloud,
                                           const nav_msgs::msg::OccupancyGrid& map)
{
    // Replace the lowest-weight 5% of particles with random free-space poses
    static constexpr double REINVIG_FRACTION = 0.05;
    int n_replace = static_cast<int>(num_particles_ * REINVIG_FRACTION);
    if (n_replace == 0) return;

    // Sort ascending by weight to find the weakest particles
    std::vector<size_t> order(cloud.particles.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        return cloud.particles[a].weight < cloud.particles[b].weight;
    });

    const double new_w = 1.0 / static_cast<double>(num_particles_);
    for (int i = 0; i < n_replace; ++i) {
        auto& p = cloud.particles[order[i]];
        p.pose   = sampleRandomFreePose(map);
        p.weight = new_w;
    }
}

geometry_msgs::msg::Pose ParticleFilter::computeEstimatePose(const nav2_msgs::msg::ParticleCloud& cloud) const
{
    double x=0.0, y=0.0, cos_sum=0.0, sin_sum=0.0;
    // calculate the pose estimate as the weighted average of the particles
    for (const auto& p : cloud.particles) {
        const double w = p.weight;
        const double theta = yawFromQuaternion(p.pose.orientation);
        // add the pos and angle based on their weights
        x       += w * p.pose.position.x;
        y       += w * p.pose.position.y;
        cos_sum += w * std::cos(theta);
        sin_sum += w * std::sin(theta);
    }

    geometry_msgs::msg::Pose est;
    // est.position.x = ?
    // est.position.y = ?
    // est.orientation = quaternionFromYaw(?);
    est.position.x  = x;
    est.position.y  = y;
    est.orientation  = quaternionFromYaw(std::atan2(sin_sum, cos_sum));
    
    
    return est;
}