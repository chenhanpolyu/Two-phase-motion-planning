#ifndef OBSTACLE_GEOMETRY_H
#define OBSTACLE_GEOMETRY_H

#include <boost/geometry.hpp>
#include <boost/geometry/index/rtree.hpp>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

namespace obstacle_geometry {
namespace bg = boost::geometry;
namespace bgi = boost::geometry::index;

using Point = bg::model::point<float, 3, bg::cs::cartesian>;
using Box = bg::model::box<Point>;
using Entry = std::pair<Box, std::size_t>;
using Index = bgi::rtree<Entry, bgi::quadratic<16>>;

struct Vector {
    float x, y, z;

    Point point() const { return {x, y, z}; }
    Vector operator-(const Vector& other) const { return {x - other.x, y - other.y, z - other.z}; }
};

inline float dot(const Vector& a, const Vector& b) {
    return a.x*b.x + a.y*b.y + a.z*b.z;
}

struct Shape {
    Vector center;
    float radius, half_length, radial_margin, axial_margin;
    float axis_x = 0, axis_y = 0;
    bool sphere = false;

    Box bounds(float extra_x = 0, float extra_y = 0) const {
        constexpr float padding = 0.0001f;
        const float radial = radius + radial_margin + padding;
        const float axial = half_length + axial_margin + padding;
        const bool horizontal = axis_x != 0 || axis_y != 0;
        const float x = extra_x + (horizontal ? std::abs(axis_x)*axial + std::abs(axis_y)*radial : radial);
        const float y = extra_y + (horizontal ? std::abs(axis_y)*axial + std::abs(axis_x)*radial : radial);
        const float z = horizontal || sphere ? radial : axial;
        return {{center.x - x, center.y - y, center.z - z},
                {center.x + x, center.y + y, center.z + z}};
    }

    Vector local(const Vector& v) const {
        if (axis_x == 0 && axis_y == 0) return v;
        return {-axis_y*v.x + axis_x*v.y, v.z, axis_x*v.x + axis_y*v.y};
    }
};

inline bool check_point(const Shape& shape, const Vector& position, bool soft_margin, float& clearance) {
    const Vector p = shape.local(position);
    if (shape.sphere) {
        const float distance_sq = dot(p, p);
        const float limit = shape.radius + (soft_margin ? 0.f : shape.radial_margin);
        if (distance_sq <= limit*limit) return true;
        const float reach = shape.radius + clearance*shape.radial_margin;
        if (soft_margin && shape.radial_margin > 0 && distance_sq <= reach*reach)
            clearance = std::min(clearance, std::min(std::nextafter(1.f, 0.f),
                                 (std::sqrt(distance_sq) - shape.radius) / shape.radial_margin));
        return false;
    }
    const float axial_gap = std::abs(p.z) - shape.half_length;
    const float radial_sq = p.x*p.x + p.y*p.y;
    const float radius = shape.radius + shape.radial_margin;
    if (axial_gap > shape.axial_margin || radial_sq > radius*radius) return false;
    if (!soft_margin || (axial_gap <= 0 && radial_sq <= shape.radius*shape.radius)) return true;
    const float radial_fraction = shape.radial_margin > 0
        ? (std::sqrt(radial_sq) - shape.radius) / shape.radial_margin : 0.f;
    const float axial_fraction = shape.axial_margin > 0 ? axial_gap / shape.axial_margin : 0.f;
    // Exactly touching the outer boundary does not exceed the threshold.
    clearance = std::min(clearance, std::min(std::nextafter(1.f, 0.f), std::max(radial_fraction, axial_fraction)));
    return false;
}

inline Box segment_bounds(const Vector& from, const Vector& to) {
    Box bounds(from.point(), from.point());
    bg::expand(bounds, to.point());
    return bounds;
}

inline bool cylinder_intersects(const Vector& start, const Vector& step, float radius, float half_length) {
    float first = 0, last = 1;
    if (step.z == 0) {
        if (std::abs(start.z) > half_length) return false;
    } else {
        const float t1 = (-half_length - start.z) / step.z;
        const float t2 = ( half_length - start.z) / step.z;
        first = std::max(first, std::min(t1, t2));
        last = std::min(last, std::max(t1, t2));
        if (first > last) return false;
    }
    const float speed_sq = step.x*step.x + step.y*step.y;
    const float closest = speed_sq > 0
        ? std::max(first, std::min(last, -(start.x*step.x + start.y*step.y) / speed_sq))
        : first;
    const float x = start.x + closest*step.x;
    const float y = start.y + closest*step.y;
    return x*x + y*y <= radius*radius;
}

// The endpoints are relative to the obstacle's position at their respective times.
inline bool check_segment(const Shape& shape, const Vector& from, const Vector& to,
                          float radial_expansion, bool soft_margin, float& clearance) {
    const Vector start = shape.local(from);
    const Vector step = shape.local(to) - start;
    const float radius = shape.radius + radial_expansion;
    if (shape.sphere) {
        const float length_sq = dot(step, step);
        const float t = length_sq > 0 ? std::max(0.f, std::min(1.f, -dot(start, step) / length_sq)) : 0.f;
        const Vector closest{start.x + t*step.x, start.y + t*step.y, start.z + t*step.z};
        const float distance_sq = dot(closest, closest);
        const float limit = radius + (soft_margin ? 0.f : shape.radial_margin);
        if (distance_sq <= limit*limit) return true;
        const float reach = radius + clearance*shape.radial_margin;
        if (soft_margin && shape.radial_margin > 0 && distance_sq <= reach*reach)
            clearance = std::min(clearance, std::min(std::nextafter(1.f, 0.f),
                                 (std::sqrt(distance_sq) - radius) / shape.radial_margin));
        return false;
    }

    const auto intersects = [&](float fraction) {
        return cylinder_intersects(start, step, radius + fraction*shape.radial_margin,
                                   shape.half_length + fraction*shape.axial_margin);
    };
    if (!soft_margin) return intersects(1.f);
    if (intersects(0.f)) return true;
    if (!intersects(clearance)) return false;

    // Find the first expanded cylinder touched by the segment. Using the
    // lower bound slightly overestimates the clearance penalty.
    float low = 0, high = clearance;
    for (int i = 0; i < 8; ++i) {
        const float mid = (low + high) / 2;
        if (intersects(mid)) high = mid;
        else low = mid;
    }
    clearance = low;
    return false;
}
}

#endif
