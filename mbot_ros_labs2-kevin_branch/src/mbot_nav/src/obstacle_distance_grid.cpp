#include "obstacle_distance_grid.hpp"
#include <limits>
#include <cmath>

ObstacleDistanceGrid::ObstacleDistanceGrid()
: width_(0), height_(0), resolution_(0.05f)
{}

void ObstacleDistanceGrid::computeDistFromMap(const nav_msgs::msg::OccupancyGrid &map)
{
    width_ = map.info.width;
    height_ = map.info.height;
    resolution_ = map.info.resolution;
    origin_ = map.info.origin;

    occupancy_ = map.data;
    distances_.assign(width_ * height_, std::numeric_limits<float>::max());

    computeDistances();
}

bool ObstacleDistanceGrid::isCellInGrid(int x, int y) const
{
    return (x >= 0 && x < width_ && y >= 0 && y < height_);
}
//distance_ store the closet distance from each cell to the nearest obstacle, which is calculated by computeDistances() function
float ObstacleDistanceGrid::getDistance(int x, int y) const
{
    if (!isCellInGrid(x, y)) return std::numeric_limits<float>::max();
    return distances_[y * width_ + x];
}

int8_t ObstacleDistanceGrid::getOccupancy(int x, int y) const
{
    if (!isCellInGrid(x, y)) return -1;  // unknown if out of bounds
    return occupancy_[y * width_ + x];
}

void ObstacleDistanceGrid::computeDistances()
{
    std::queue<GridCell> queue;

    // Step 1: Initialize queue with all occupied cells (value >= 50)
    // meaning that calculate from the obstacle cells
    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            int idx = y * width_ + x;
            if (occupancy_[idx] >= 50) {
                distances_[idx] = 0.0f;
                queue.emplace(x, y);
            }
        }
    }

    // TODO: here we calcualte the obstable distance map distances_ based on occupancy grid
    //       we will use this obstable distance map in path planning
    //       to quickly assign costs to cells along the path
    // BFS from all occupied cells, updating distances to the nearest obstacle
    const int dx[] = {1, -1, 0, 0};
    const int dy[] = {0, 0, 1, -1};
    // store the closet distance from each cell to the nearest obstacle, which is calculated by computeDistances() function
    while (!queue.empty()) {
        auto [cx, cy] = queue.front();
        queue.pop();

        for (int i = 0; i < 4; ++i) {
            int nx = cx + dx[i];
            int ny = cy + dy[i];
            if (!isCellInGrid(nx, ny)) continue;
            int n_idx = ny * width_ + nx;
            float new_dist = distances_[cy * width_ + cx] + resolution_;
            // if find the smaller dis, then update the distance and add this cell to the queue for further expansion
            if (new_dist < distances_[n_idx]) {
                distances_[n_idx] = new_dist;
                queue.emplace(nx, ny);
            }
        }
    }
}

