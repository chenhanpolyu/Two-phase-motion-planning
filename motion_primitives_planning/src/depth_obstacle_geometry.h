#ifndef DEPTH_OBSTACLE_GEOMETRY_H
#define DEPTH_OBSTACLE_GEOMETRY_H

#include "obstacle_geometry.h"
#include <tf/transform_datatypes.h>
#include <array>
#include <functional>
#include <unordered_set>
#include <vector>

namespace depth_obstacle_geometry {

using obstacle_geometry::Vector;

struct Intrinsics {
    float fx, fy, cx, cy;

    bool valid() const {
        return fx > 0.f && fy > 0.f && std::isfinite(fx) && std::isfinite(fy) &&
            std::isfinite(cx) && std::isfinite(cy);
    }

    bool project(std::size_t column, std::size_t row, float depth, float max_range, Vector& point) const {
        if (!std::isfinite(depth) || depth <= 0.f || depth > max_range) return false;
        point = {(static_cast<float>(column) - cx) * depth / fx,
                 (static_cast<float>(row) - cy) * depth / fy, depth};
        return obstacle_geometry::dot(point, point) <= max_range * max_range;
    }
};

inline Vector transform_point(const tf::Transform& to_from, const Vector& vector) {
    const auto out = to_from * tf::Vector3(vector.x, vector.y, vector.z);
    return {static_cast<float>(out.x()), static_cast<float>(out.y()), static_cast<float>(out.z())};
}

class BodyCloud {
public:
    BodyCloud() = default;

    BodyCloud(std::vector<Vector> samples, float aircraft_radius, float voxel_size)
        : occupied_radius_(aircraft_radius + .5f * std::sqrt(3.f) * voxel_size) {
        if (voxel_size > 0.f) {
            std::unordered_set<std::array<int, 3>, CellHash> occupied;
            for (const auto& point : samples) {
                const std::array<int, 3> cell{cell_coordinate(point.x, voxel_size),
                    cell_coordinate(point.y, voxel_size), cell_coordinate(point.z, voxel_size)};
                if (occupied.insert(cell).second) {
                    points_.push_back({(cell[0] + .5f) * voxel_size, (cell[1] + .5f) * voxel_size,
                                       (cell[2] + .5f) * voxel_size});
                }
            }
        } else {
            points_ = std::move(samples);
        }
        std::vector<obstacle_geometry::Entry> entries;
        entries.reserve(points_.size());
        for (std::size_t i = 0; i < points_.size(); ++i) {
            const auto point = points_[i].point();
            entries.emplace_back(obstacle_geometry::Box(point, point), i);
        }
        index_ = obstacle_geometry::Index(entries.begin(), entries.end());
    }

    const std::vector<Vector>& points() const { return points_; }

    bool check_segment(const Vector& from, const Vector& to, float margin, float& clearance) const {
        using namespace obstacle_geometry;
        const float reach = occupied_radius_ + margin * clearance + 0.0001f;
        const Box bounds{{std::min(from.x, to.x) - reach, std::min(from.y, to.y) - reach, std::min(from.z, to.z) - reach},
                         {std::max(from.x, to.x) + reach, std::max(from.y, to.y) + reach, std::max(from.z, to.z) + reach}};
        const Shape sphere{{0.f, 0.f, 0.f}, occupied_radius_, 0.f, margin, 0.f, 0.f, 0.f, true};
        for (auto it = index_.qbegin(bgi::intersects(bounds)); it != index_.qend(); ++it) {
            const auto& obstacle = points_[it->second];
            if (obstacle_geometry::check_segment(sphere, from - obstacle, to - obstacle, 0.f, true, clearance))
                return true;
        }
        return false;
    }

private:
    struct CellHash {
        std::size_t operator()(const std::array<int, 3>& cell) const {
            return std::hash<int>{}(cell[0]) * 73856093u ^ std::hash<int>{}(cell[1]) * 19349663u ^
                std::hash<int>{}(cell[2]) * 83492791u;
        }
    };

    static int cell_coordinate(float value, float size) {
        return static_cast<int>(std::floor(value / size));
    }

    float occupied_radius_ = 0.f;
    std::vector<Vector> points_;
    obstacle_geometry::Index index_;
};

}  // namespace depth_obstacle_geometry

#endif
