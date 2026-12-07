#ifndef MOTION_PRIMITIVES_H
#define MOTION_PRIMITIVES_H

#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/MarkerArray.h>
#include <ros/ros.h>
#include <tf/transform_datatypes.h>
#include "depth_obstacles_ros.h"
#include "obstacle_geometry.h"
#include "px4_flight_envelope.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <numeric>
#include <string>
#include <tuple>
#include <vector>

#define Rad2Deg 0.017453292519943295f

class MotionPrimitives {
    using PlanningClock = std::chrono::steady_clock;

    struct CollisionTiming {
        PlanningClock::duration elapsed{};
        std::size_t checks = 0;
    };

public:
    struct waypoint {
        float d = 0, theata = 0, h = 0, V = 0;
    };
    typedef waypoint wp_t;

    struct primitive {
        float w_roll_c = 0, attack_c = 0, T_c = 0, t_way = 0;
        float gamma_c = 0;
        wp_t wp;
    };
    typedef primitive pr_t;

    // The Gazebo plugin uses custom odometry fields: V, gamma, sigma, T,
    // yaw rate. Its command fields are roll, attack angle and thrust.
    struct state {
        float V = 0, gamma = 0, sigma = 0, d_sigma = 0, T = 0, h = 0;
        float speed_integral = 0;
        float pos[2] = {0, 0};
        float q[4] = {1, 0, 0, 0};
        float roll = 0, attack = 0;
    };
    typedef state s_t;

    struct target {
        float pos[2] = {0, 0};
        float h = 5;
    };
    typedef target target_t;

    struct obstacle {
        float pos[2] = {0, 0};
        float r = 10, z = 0, height = 0;
    };
    typedef obstacle obs_t;

    struct sphere_obstacle {
        float x = 0, y = 0, z = 0, r = 5;
    };

    struct horizontal_obstacle {
        float x = 0, y = 0, z = 0, r = 4, length = 200, yaw = 0;
        float axis_x = 1, axis_y = 0;
    };

    struct dynamic_obstacle {
        float pos[2] = {0, 0}, current_pos[2] = {0, 0}, center[2] = {0, 0};
        float r = 5, z = 5, height = 10;
        std::string type;
        float velocity = 0, direction = 0, radius = 0, angular_velocity = 0, angle = 0;
        ros::Time last_update_time;
    };
    typedef dynamic_obstacle dyn_obs_t;

private:
    struct NearbyObstacle {
        obstacle_geometry::Shape shape;
        obstacle_geometry::Box bounds;
        const dyn_obs_t* motion = nullptr;
    };

    struct RolloutContext {
        px4_flight::ResponseModel response_model;
        float roll_bound = 0.f, pitch_low = 0.f, pitch_high = 0.f;
        float vertical_rate_low = 0.f, vertical_rate_high = 0.f;
        std::size_t point_capacity = 0;
        bool valid = false;
    };

public:
    struct rollout_t {
        std::vector<s_t> states;
        std::vector<float> times;
        bool valid = true;
        bool collision = false;
        float min_clearance_fraction = 1.0f;
    };

    struct TrajectoryChoice {
        pr_t primitive;
        rollout_t rollout;
        float cost = std::numeric_limits<float>::infinity();
        float clearance = -1.f;
    };

    struct flight_rates {
        float airspeed, flight_path, course, roll;
    };

    explicit MotionPrimitives(ros::NodeHandle node) : nh(node) {
        nh.param<float>("model/CL/k1", CL_k1, 0.03f);
        nh.param<float>("model/CL/k2", CL_k2, 0.028f);
        nh.param<float>("model/CD/k1", CD_k1, 0.001f);
        nh.param<float>("model/CD/k2", CD_k2, 0.002f);
        nh.param<float>("motion_primitive/horizon_time", horizon_time, 3.0f);
        nh.param<float>("motion_primitive/V", mp_V, 15.5f);
        nh.param<float>("motion_primitive/deceleration_delta", deceleration_delta, 0.f);
        nh.param<int>("motion_primitive/roll_saturation_cycles", roll_saturation_cycles, 3);
        roll_saturation_cycles = std::max(1, roll_saturation_cycles);
        nh.param<int>("motion_primitive/num", mp_num, 29);
        nh.param<int>("motion_primitive/vertical_num", vertical_num, 7);
        load_angle("theata", mp_theata, 45);
        load_angle("max_roll_angle", mp_max_roll, 35);
        load_angle("max_attack_angle", mp_max_attack, 25);
        load_angle("min_attack_angle", mp_min_attack, -20);
        load_angle("max_climb_angle", max_climb_angle, 20);
        load_angle("max_descent_angle", max_descent_angle, 20);
        nh.param<float>("motion_primitive/compensate_tau", tau_a, 0.8f);
        nh.param<float>("motion_primitive/K_T", mp_k_T, 2.2f);
        nh.param<float>("motion_primitive/min_altitude", min_altitude, 1.0f);
        nh.param<float>("motion_primitive/max_altitude", max_altitude, 80.0f);
        nh.param<float>("motion_primitive/vertical_clearance", vertical_clearance, 1.0f);
        nh.param<float>("motion_primitive/integration_dt", integration_dt, 0.02f);
        nh.param<float>("motion_primitive/min_speed", min_speed, 3.0f);
        nh.param<float>("motion_primitive/max_speed", max_speed, 45.0f);
        nh.param<float>("motion_primitive/max_thrust", max_thrust, 20.0f);
        nh.param<bool>("motion_primitive/px4_control", px4_control, false);
        nh.param<bool>("motion_primitive/px4_use_calibrated_response", px4_calibrated_response, false);
        if (px4_control && px4_calibrated_response) load_px4_response();
        nh.param<float>("motion_primitive/altitude_weight", altitude_weight, 0.15f);
        nh.param<float>("motion_primitive/distance_weight", distance_weight, 0.02f);
        nh.param<float>("motion_primitive/heading_weight", heading_weight, 3.0f);
        nh.param<float>("motion_primitive/waypoint_altitude_tolerance", altitude_tolerance, 3.0f);
        mp_num = std::max(1, mp_num);
        vertical_num = std::max(1, vertical_num);
        if (vertical_num > 1 && vertical_num % 2 == 0) ++vertical_num;
        horizon_time = constraint(horizon_time, 0.1f, 10.0f);
        integration_dt = constraint(integration_dt, 0.005f, 0.05f);
        min_speed = std::max(1.0f, min_speed);
        max_speed = std::max(min_speed + 1.0f, max_speed);
        max_altitude = std::max(min_altitude + 1.0f, max_altitude);
        max_thrust = std::max(0.0f, max_thrust);
        vertical_clearance = std::isfinite(vertical_clearance) ? std::max(0.0f, vertical_clearance) : 1.0f;
        max_climb_angle = constraint(max_climb_angle, 0.0f, 45.0f * Rad2Deg);
        max_descent_angle = constraint(max_descent_angle, 0.0f, 45.0f * Rad2Deg);
        mp_d = horizon_time * mp_V;
        const float legacy_acceptance_radius = mp_d + 0.15f * mp_V;
        nh.param<float>("motion_primitive/waypoint_acceptance_radius", waypoint_acceptance_radius, legacy_acceptance_radius);
        if (!std::isfinite(waypoint_acceptance_radius) || waypoint_acceptance_radius < 0.0f) {
            ROS_WARN("Invalid waypoint acceptance radius, using %.2f m", legacy_acceptance_radius);
            waypoint_acceptance_radius = legacy_acceptance_radius;
        }

        nh.param<int>("waypoints/num", wp_n, 1);
        wp_n = std::max(1, wp_n);
        wp_vec.resize(wp_n);
        for (int i = 0; i < wp_n; ++i) {
            const std::string prefix = "waypoints/wp" + std::to_string(i + 1);
            nh.param<float>(prefix + "/x", wp_vec[i].pos[0], 300.0f);
            nh.param<float>(prefix + "/y", wp_vec[i].pos[1], 0.0f);
            nh.param<float>(prefix + "/h", wp_vec[i].h, 5.0f);
        }
        global_target = wp_vec.front();

        int count;
        float default_height;
        nh.param<int>("static_obstacles/num", count, 0);
        nh.param<float>("static_obstacles/height", default_height, 36.2743f);
        static_obs_vec.resize(std::max(0, count));
        for (int i = 0; i < count; ++i) {
            const std::string prefix = "static_obstacles/obs" + std::to_string(i + 1);
            obs_t& obs = static_obs_vec[i];
            nh.param<float>(prefix + "/x", obs.pos[0], 110.0f);
            nh.param<float>(prefix + "/y", obs.pos[1], 10.0f);
            nh.param<float>(prefix + "/r", obs.r, 10.0f);
            nh.param<float>(prefix + "/height", obs.height, default_height);
            nh.param<float>(prefix + "/z", obs.z, obs.height / 2.0f);
        }
        nh.param<int>("sphere_obstacles/num", count, 0);
        sphere_obs_vec.resize(std::max(0, count));
        for (int i = 0; i < count; ++i) {
            const std::string prefix = "sphere_obstacles/sphere" + std::to_string(i + 1);
            auto& obs = sphere_obs_vec[i];
            nh.param<float>(prefix + "/x", obs.x, 0.0f);
            nh.param<float>(prefix + "/y", obs.y, 0.0f);
            nh.param<float>(prefix + "/z", obs.z, 10.0f);
            nh.param<float>(prefix + "/r", obs.r, 5.0f);
        }
        nh.param<int>("horizontal_obstacles/num", count, 0);
        horizontal_obs_vec.resize(std::max(0, count));
        for (int i = 0; i < count; ++i) {
            const std::string prefix = "horizontal_obstacles/cylinder" + std::to_string(i + 1);
            auto& obs = horizontal_obs_vec[i];
            nh.param<float>(prefix + "/x", obs.x, 0.0f);
            nh.param<float>(prefix + "/y", obs.y, 0.0f);
            nh.param<float>(prefix + "/z", obs.z, 10.0f);
            nh.param<float>(prefix + "/r", obs.r, 4.0f);
            nh.param<float>(prefix + "/length", obs.length, 200.0f);
            nh.param<float>(prefix + "/axis_yaw", obs.yaw, 0.0f);
            obs.yaw *= Rad2Deg;
            obs.axis_x = std::cos(obs.yaw);
            obs.axis_y = std::sin(obs.yaw);
        }
        nh.param<int>("dynamic_obstacles/num", count, 0);
        nh.param<float>("dynamic_obstacles/height", default_height, 10.0f);
        dyn_obs_vec.resize(std::max(0, count));
        for (int i = 0; i < count; ++i) {
            const std::string prefix = "dynamic_obstacles/dyn_obs" + std::to_string(i + 1);
            dyn_obs_t& obs = dyn_obs_vec[i];
            nh.param<float>(prefix + "/x", obs.pos[0], 0.0f);
            nh.param<float>(prefix + "/y", obs.pos[1], 0.0f);
            nh.param<float>(prefix + "/r", obs.r, 5.0f);
            nh.param<float>(prefix + "/height", obs.height, default_height);
            nh.param<float>(prefix + "/z", obs.z, obs.height / 2.0f);
            nh.param<std::string>(prefix + "/type", obs.type, "linear");
            nh.param<float>(prefix + "/velocity", obs.velocity, 0.0f);
            float direction;
            nh.param<float>(prefix + "/direction", direction, 0.0f);
            obs.direction = direction * Rad2Deg;
            nh.param<float>(prefix + "/angular_velocity", obs.angular_velocity, 0.0f);
            nh.param<float>(prefix + "/radius", obs.radius, 0.0f);
            nh.param<float>(prefix + "/center/x", obs.center[0], 0.0f);
            nh.param<float>(prefix + "/center/y", obs.center[1], 0.0f);
            obs.current_pos[0] = obs.pos[0];
            obs.current_pos[1] = obs.pos[1];
            obs.last_update_time = ros::Time::now();
        }
        bool use_depth_cloud;
        nh.param<bool>("motion_primitive/use_depth_cloud", use_depth_cloud, false);
        odom_sub = nh.subscribe("odom", 1, &MotionPrimitives::odom_cb, this);
        if (px4_control) {
            cmd_pub = nh.advertise<geometry_msgs::Vector3Stamped>("px4_flight_reference", 1);
            selected_trajectory_pub = nh.advertise<nav_msgs::Path>("selected_trajectory", 10);
        } else {
            cmd_pub = nh.advertise<geometry_msgs::Twist>("cmd_vel", 1);
        }
        traj_visual_pub = nh.advertise<visualization_msgs::MarkerArray>("traj", 1);
        obs_visual_pub = nh.advertise<visualization_msgs::MarkerArray>("obs", 1);
        goal_visual_pub = nh.advertise<visualization_msgs::Marker>("goal", 1);
        if (use_depth_cloud) {
            depth_obstacles.reset(new DepthObstacles(nh, [this] { replan(); }));
            ROS_INFO("Replanning on each fresh front depth cloud in the aircraft body frame");
            return;
        }

        build_obstacle_index();
        constexpr double default_replan_frequency = 10.0;
        double replan_frequency;
        nh.param("motion_primitive/replan_frequency", replan_frequency, default_replan_frequency);
        double period = replan_frequency > 0.0 ? 1.0 / replan_frequency : 0.0;
        if (!(period >= 1e-9 && period <= std::numeric_limits<std::int32_t>::max())) {
            ROS_WARN("Invalid replan frequency %.6g Hz, using %.1f Hz", replan_frequency, default_replan_frequency);
            period = 1.0 / default_replan_frequency;
        }
        planning_timer = nh.createTimer(ros::Duration(period), &MotionPrimitives::planningCallback, this);
    }

    ~MotionPrimitives() {
        delete state_ptr;
        delete last_pr_ptr;
    }

    static float decelerated_target_speed(float cruise_speed, float delta, float minimum_speed) {
        if (!std::isfinite(delta) || delta <= 0.f) return cruise_speed;
        return std::min(cruise_speed, std::max(minimum_speed, cruise_speed - delta));
    }

    static float acceleration_target_speed(float cruise_speed, float actual_speed, float delta,
                                           float minimum_speed) {
        if (!std::isfinite(delta) || delta <= 0.f) return cruise_speed;
        return std::min(cruise_speed, std::max(minimum_speed, actual_speed + delta));
    }

    struct TargetAirspeedSchedule {
        float target(float cruise) const {
            return std::min(cruise, speed);
        }

        void record_selection(float cruise, float delta, float floor, float roll, float max_roll,
                              int saturation_cycles) {
            if (max_roll <= 0.f || std::abs(roll) < .95f * max_roll) {
                speed = std::numeric_limits<float>::infinity();
                interrupt_streak();
            } else if (++near_limit_cycles >= saturation_cycles) {
                speed = decelerated_target_speed(target(cruise), delta, floor);
                interrupt_streak();
            }
        }

        void interrupt_streak() { near_limit_cycles = 0; }

    private:
        float speed = std::numeric_limits<float>::infinity();
        int near_limit_cycles = 0;
    };

    std::vector<pr_t> generate_library(const s_t& s) {
        return generate_library(s, acceleration_target_speed(airspeed_schedule.target(mp_V), s.V,
                                                              deceleration_delta, speed_floor()));
    }

    template<class GenerateBraking>
    static TrajectoryChoice select_speed_batch(TrajectoryChoice normal, GenerateBraking generate_braking) {
        if (normal.clearance >= 1.f) return normal;
        auto braking = generate_braking();
        if (braking.clearance > normal.clearance) return braking;
        return normal;
    }

    float speed_floor() const {
        return px4_control ? std::max(min_speed, px4_limits.airspeed_min) : min_speed;
    }

    std::vector<pr_t> generate_library(const s_t& s, float target_speed) {
        // Split both sides of the reachable height interval around the goal.
        // This includes goal-height tracking without collapsing all levels onto
        // the ground when starting close to the minimum flight altitude.
        const float low = std::max(min_altitude, s.h - mp_d * std::tan(descent_angle_limit()));
        const float high = std::min(max_altitude, s.h + mp_d * std::tan(climb_angle_limit()));
        const float center = constraint(global_target.h, low, high);
        std::vector<float> heights;
        const int half = vertical_num / 2;
        for (int j = -half; j <= half; ++j) {
            const float h = half == 0 ? center : j < 0
                ? center + (center - low) * j / half
                : center + (high - center) * j / half;
            if (heights.empty() || std::abs(h - heights.back()) > 1e-4f)
                heights.push_back(h);
        }
        std::vector<pr_t> library;
        library.reserve(mp_num * heights.size());
        for (float h : heights) {
            for (int i = 0; i < mp_num; ++i) {
                wp_t wp;
                wp.d = mp_d;
                wp.theata = mp_num == 1 ? 0.0f : -mp_theata + i * 2.0f * mp_theata / (mp_num - 1);
                wp.h = h;
                wp.V = target_speed;
                pr_t pr = generate_unlimited_agility_cmd(wp, s);
                if (px4_control && !px4_flight::reference_is_allowed(px4_command(pr), px4_limits)) continue;
                if (!px4_control && tau_a > 0.1f) pr = compensate_cmd(pr, s);
                library.push_back(pr);
            }
        }
        return library;
    }

    static void deduplicate_px4_library(std::vector<pr_t>& library) {
        if (library.size() < 2) return;
        const auto command_key = [&](std::size_t index) {
            const auto& pr = library[index];
            return std::tie(pr.w_roll_c, pr.gamma_c, pr.wp.V);
        };
        std::vector<std::size_t> order(library.size());
        std::iota(order.begin(), order.end(), std::size_t{0});
        std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
            const auto left = command_key(a), right = command_key(b);
            return left == right ? a < b : left < right;
        });
        const auto end = std::unique(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
            return command_key(a) == command_key(b);
        });
        if (end == order.end()) return;

        // Retain the first occurrence and the original order for score ties.
        std::sort(order.begin(), end);
        std::size_t output = 0;
        for (auto i = order.begin(); i != end; ++i, ++output) {
            if (output != *i) library[output] = std::move(library[*i]);
        }
        library.resize(output);
    }

    template<class Check>
    static std::size_t select_px4_candidate(const std::vector<std::pair<float, std::size_t>>& ranked, Check check) {
        std::size_t best = std::numeric_limits<std::size_t>::max();
        float best_clearance = -1.f;
        for (const auto& candidate : ranked) {
            const auto& prediction = check(candidate.second);
            if (!prediction.valid || prediction.collision) continue;
            if (prediction.min_clearance_fraction >= 1.f) return candidate.second;
            if (prediction.min_clearance_fraction > best_clearance) {
                best = candidate.second;
                best_clearance = prediction.min_clearance_fraction;
            }
        }
        return best;
    }

    void planningCallback(const ros::TimerEvent&) {
        replan();
    }

    void replan() {
        if (!state_ptr) return;
        if (px4_control && !px4_limits_ready && !load_px4_limits()) return;
        const auto started = PlanningClock::now();
        const bool profile = started >= next_timing_sample;
        const auto phase_start = [profile] {
            return profile ? PlanningClock::now() : PlanningClock::time_point{};
        };
        const auto elapsed = [profile](PlanningClock::time_point since) {
            return profile ? PlanningClock::now() - since : PlanningClock::duration{};
        };
        PlanningClock::duration rollout_time{}, index_time{}, score_time{}, visuals_time{};
        CollisionTiming collision_timing;

        updateDynamicObstacles();
        check_target(*state_ptr);
        const auto rollout_context = prepare_rollout(*state_ptr);
        const auto prepare_time = elapsed(started);
        PlanningClock::duration sample_time{};
        visualization_msgs::MarkerArray markers;
        int id = 1;
        std::size_t sampled_candidates = 0, duplicate_candidates = 0, checked_candidates = 0, nearby_obstacles = 0;
        std::size_t rejected_by_model = 0, rejected_by_collision = 0;
        const auto integrate = [&](const pr_t& pr) {
            const auto start = phase_start();
            auto prediction = integrate_trajectory(*state_ptr, pr, rollout_context);
            rollout_time += elapsed(start);
            return prediction;
        };
        const auto query = [&](const obstacle_geometry::Box& bounds, float duration) {
            if (depth_obstacles) return std::vector<NearbyObstacle>{};
            const auto start = phase_start();
            auto nearby = query_obstacles(bounds, duration);
            index_time += elapsed(start);
            return nearby;
        };
        const auto check = [&](rollout_t& prediction, const std::vector<NearbyObstacle>& nearby) {
            const auto start = phase_start();
            check_trajectory(prediction, nearby, profile ? &collision_timing.checks : nullptr);
            collision_timing.elapsed += elapsed(start);
        };
        const auto check_fallback = [&](const pr_t& pr) {
            auto prediction = integrate(pr);
            const auto nearby = query(trajectory_bounds(prediction), prediction.times.back());
            check(prediction, nearby);
            return prediction;
        };
        const auto score = [&](TrajectoryChoice& choice, const pr_t& pr, const rollout_t& prediction) {
            const auto start = phase_start();
            const float cost = evaluate_motion_primitive(*state_ptr, pr, prediction);
            if (cost < choice.cost) {
                choice.primitive = pr;
                choice.rollout = prediction;
                choice.cost = cost;
                choice.clearance = prediction.min_clearance_fraction;
            }
            score_time += elapsed(start);
        };
        const auto evaluate_batch = [&](float target_speed) {
            const auto sample_start = phase_start();
            auto library = generate_library(*state_ptr, target_speed);
            if (px4_control) {
                const auto raw_count = library.size();
                deduplicate_px4_library(library);
                duplicate_candidates += raw_count - library.size();
            }
            sample_time += elapsed(sample_start);
            sampled_candidates += library.size();

            TrajectoryChoice choice;
            if (library.empty()) return choice;
            std::vector<rollout_t> predictions;
            predictions.reserve(library.size());
            const auto origin = position(*state_ptr).point();
            obstacle_geometry::Box bounds(origin, origin);
            float duration = 0.f;
            for (const auto& pr : library) {
                auto prediction = integrate(pr);
                if (!depth_obstacles && (!px4_control || prediction.valid)) {
                    obstacle_geometry::bg::expand(bounds, trajectory_bounds(prediction));
                    duration = std::max(duration, prediction.times.back());
                }
                predictions.push_back(std::move(prediction));
            }
            const auto nearby = query(bounds, duration);
            // A second batch can overlap the first batch's indexed obstacles.
            nearby_obstacles = std::max(nearby_obstacles, nearby.size());
            const auto mark_checked = [&](std::size_t i) {
                const auto start = phase_start();
                auto marker = visual_motion_primitive(predictions[i]);
                marker.ns = "traj" + std::to_string(id);
                marker.id = id++;
                markers.markers.push_back(marker);
                ++checked_candidates;
                visuals_time += elapsed(start);
            };
            if (px4_control) {
                const auto rank_start = phase_start();
                std::vector<std::pair<float, std::size_t>> ranked;
                ranked.reserve(library.size());
                for (std::size_t i = 0; i < library.size(); ++i) {
                    const float cost = evaluate_motion_primitive(*state_ptr, library[i], predictions[i]);
                    if (std::isfinite(cost)) ranked.emplace_back(cost, i);
                    else ++rejected_by_model;
                }
                std::sort(ranked.begin(), ranked.end());
                score_time += elapsed(rank_start);
                const auto candidate = select_px4_candidate(ranked, [&](std::size_t i) -> const rollout_t& {
                    auto& prediction = predictions[i];
                    check(prediction, nearby);
                    if (prediction.collision) ++rejected_by_collision;
                    mark_checked(i);
                    return prediction;
                });
                if (candidate < library.size()) score(choice, library[candidate], predictions[candidate]);
            } else {
                for (std::size_t i = 0; i < library.size(); ++i) {
                    check(predictions[i], nearby);
                    score(choice, library[i], predictions[i]);
                    mark_checked(i);
                }
            }
            return choice;
        };
        const float scheduled_speed = airspeed_schedule.target(mp_V);
        const float actual_speed = state_ptr->V;
        const float acceleration_speed = acceleration_target_speed(scheduled_speed, actual_speed,
                                                                  deceleration_delta, speed_floor());
        const auto try_braking = [&] {
            const float braking_base = std::min(scheduled_speed, actual_speed);
            const float slower = decelerated_target_speed(braking_base, deceleration_delta, speed_floor());
            if (slower >= braking_base) return TrajectoryChoice{};
            return evaluate_batch(slower);
        };
        auto choice = evaluate_batch(acceleration_speed);
        if (px4_control) {
            choice = select_speed_batch(std::move(choice), try_braking);
        } else if (choice.cost >= collision_cost) {
            auto braking = try_braking();
            if (braking.cost < choice.cost) choice = std::move(braking);
            if (last_pr_ptr && choice.cost >= collision_cost) {
                score(choice, *last_pr_ptr, check_fallback(*last_pr_ptr));
            }
        }
        if (!px4_control && !std::isfinite(choice.cost)) {
            const auto sample_start = phase_start();
            wp_t recovery;
            recovery.d = mp_d;
            recovery.V = scheduled_speed;
            recovery.h = constraint(state_ptr->h + 5.0f, min_altitude, max_altitude);
            choice.primitive = generate_unlimited_agility_cmd(recovery, *state_ptr);
            sample_time += elapsed(sample_start);
            choice.rollout = check_fallback(choice.primitive);
        }
        const auto& selected = choice.primitive;
        const auto& selected_rollout = choice.rollout;
        const float best_cost = choice.cost;
        const bool unavailable = px4_control && !std::isfinite(best_cost);
        if (unavailable) {
            ROS_WARN_THROTTLE(2.0,
                "No collision-free PX4 primitive within the flight envelope (%zu sampled, %zu rejected by flight model, "
                "%zu predicted collisions, planner odometry age %.3f s)",
                sampled_candidates, rejected_by_model, rejected_by_collision, (ros::Time::now() - state_stamp).toSec());
        } else if (!px4_control && best_cost >= collision_cost) {
            ROS_WARN_THROTTLE(2.0, "No collision-free 3D primitive in the current local horizon");
        }
        auto phase = phase_start();
        visualization_msgs::Marker optimal;
        optimal.header.frame_id = "world";
        if (unavailable) {
            optimal.action = visualization_msgs::Marker::DELETE;
        } else {
            optimal = visual_motion_primitive(selected_rollout);
            optimal.color.r = 1.0f;
            optimal.color.g = 0.0f;
            optimal.color.b = !px4_control && best_cost >= collision_cost ? 1.0f : 0.0f;
            optimal.color.a = 1.0f;
            optimal.scale.x = 0.45f;
        }
        optimal.ns = "traj_optimal";
        optimal.id = 1;
        markers.markers.push_back(optimal);
        // Remove old candidate markers if clipping/deduplication shrinks a library.
        for (int old_id = id; old_id <= previous_marker_count; ++old_id) {
            visualization_msgs::Marker removed;
            removed.ns = "traj" + std::to_string(old_id);
            removed.id = old_id;
            removed.action = visualization_msgs::Marker::DELETE;
            markers.markers.push_back(removed);
        }
        previous_marker_count = id - 1;
        traj_visual_pub.publish(markers);
        obs_visual_pub.publish(collision_visual());
        goal_visual_pub.publish(goal_visual());
        visuals_time += elapsed(phase);
        phase = phase_start();
        if (unavailable) {
            airspeed_schedule.interrupt_streak();
            publish_selected_trajectory({}, ros::Time::now());
        } else {
            if (!last_pr_ptr) last_pr_ptr = new pr_t;
            *last_pr_ptr = selected;
            if (std::isfinite(best_cost) && !selected_rollout.collision) {
                airspeed_schedule.record_selection(mp_V, deceleration_delta, speed_floor(), selected.w_roll_c,
                                                   px4_control ? px4_limits.roll_max : mp_max_roll,
                                                   roll_saturation_cycles);
            } else {
                airspeed_schedule.interrupt_streak();
            }
            if (!px4_control) {
                geometry_msgs::Twist command;
                command.linear.x = selected.w_roll_c;
                command.linear.y = selected.attack_c;
                command.linear.z = selected.T_c;
                cmd_pub.publish(command);
            } else if (selected_rollout.valid && !selected_rollout.collision) {
                geometry_msgs::Vector3Stamped command;
                command.header.stamp = ros::Time::now();
                command.header.frame_id = "world";
                command.vector = px4_reference(selected);
                cmd_pub.publish(command);
                publish_selected_trajectory(selected_rollout, command.header.stamp);
            }
        }
        if (profile) {
            const auto finished = PlanningClock::now();
            next_timing_sample = started + std::chrono::seconds(1);
            const auto ms = [](PlanningClock::duration duration) {
                return std::chrono::duration<double, std::milli>(duration).count();
            };
            ROS_INFO(
                "Planning timing | status=%s | candidates=%zu | checked_candidates=%zu | nearby_obstacles=%zu | collision_checks=%zu | "
                "total=%.3f ms | prepare=%.3f ms | sample=%.3f ms | dynamics=%.3f ms | index=%.3f ms | collision=%.3f ms | "
                "score=%.3f ms | visuals=%.3f ms | output=%.3f ms | scheduled_airspeed=%.1f m/s | selected_airspeed=%.1f m/s | "
                "duplicate_candidates=%zu",
                unavailable ? "unavailable" : "selected", sampled_candidates, checked_candidates, nearby_obstacles, collision_timing.checks,
                ms(finished - started), ms(prepare_time), ms(sample_time),
                ms(rollout_time), ms(index_time), ms(collision_timing.elapsed),
                ms(score_time), ms(visuals_time), ms(finished - phase), scheduled_speed,
                unavailable ? std::numeric_limits<float>::quiet_NaN() : selected.wp.V, duplicate_candidates);
        }
    }

    void updateDynamicObstacles() {
        const ros::Time now = ros::Time::now();
        for (auto& obs : dyn_obs_vec) {
            const float dt = (now - obs.last_update_time).toSec();
            obs.last_update_time = now;
            if (dt <= 0) continue;
            if (obs.type == "linear") {
                obs.current_pos[0] += obs.velocity * std::cos(obs.direction) * dt;
                obs.current_pos[1] += obs.velocity * std::sin(obs.direction) * dt;
            } else if (obs.type == "circular") {
                obs.angle = wrap_yaw(obs.angle + obs.angular_velocity * dt);
                obs.current_pos[0] = obs.center[0] + obs.radius * std::cos(obs.angle);
                obs.current_pos[1] = obs.center[1] + obs.radius * std::sin(obs.angle);
            }
        }
    }

    pr_t compensate_cmd(const pr_t& pr, const s_t& s) {
        const float nu = s.d_sigma * tau_a / 2.0f;
        const float delay_distance = s.V * tau_a;
        const float distance = std::sqrt(std::max(0.01f, pr.wp.d * pr.wp.d +
            delay_distance * delay_distance - 2.0f * pr.wp.d * delay_distance * std::cos(pr.wp.theata - nu)));
        float angle = std::acos(constraint((delay_distance - pr.wp.d * std::cos(pr.wp.theata - nu)) / distance, -1.0f, 1.0f));
        if (pr.wp.theata - nu < 0) angle = -angle;
        wp_t wp = pr.wp;
        wp.d = distance;
        wp.theata = constraint(wrap_yaw(M_PI - angle - nu), -mp_theata, mp_theata);
        pr_t result = generate_unlimited_agility_cmd(wp, s);
        result.wp = pr.wp;
        result.t_way = pr.t_way;
        return result;
    }

    void check_target(const s_t& s) {
        if (std::hypot(s.pos[0] - global_target.pos[0], s.pos[1] - global_target.pos[1]) <= waypoint_acceptance_radius &&
            std::abs(s.h - global_target.h) <= altitude_tolerance) {
            wp_i = (wp_i + 1) % wp_n;
            global_target = wp_vec[wp_i];
        }
    }

    void odom_cb(const nav_msgs::Odometry& msg) {
        s_t s;
        s.V = msg.twist.twist.linear.x;
        s.gamma = msg.twist.twist.linear.y;
        s.sigma = msg.twist.twist.linear.z;
        s.T = msg.twist.twist.angular.x;
        s.d_sigma = msg.twist.twist.angular.y;
        if (px4_control) s.speed_integral = msg.twist.twist.angular.z;
        s.pos[0] = msg.pose.pose.position.x;
        s.pos[1] = msg.pose.pose.position.y;
        s.h = msg.pose.pose.position.z;
        const auto& q = msg.pose.pose.orientation;
        s.q[0] = q.w; s.q[1] = q.x; s.q[2] = q.y; s.q[3] = q.z;
        if (!std::isfinite(q.w) || !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) ||
            q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z < 1e-8) return;
        tf::Quaternion orientation(q.x, q.y, q.z, q.w);
        orientation.normalize();
        double roll, pitch, yaw;
        tf::Matrix3x3(orientation).getRPY(roll, pitch, yaw);
        s.roll = -roll;
        s.attack = -pitch - s.gamma;
        if (!finite_state(s)) {
            ROS_WARN_THROTTLE(2.0, "Ignoring non-finite flight odometry");
            return;
        }
        if (!state_ptr) state_ptr = new s_t;
        *state_ptr = s;
        state_stamp = msg.header.stamp;
    }

    float C_D(float attack) const { return CD_k1 * attack * attack + CD_k2; }
    float C_L(float attack) const { return CL_k1 * std::sin(attack) + CL_k2; }
    static float wrap_yaw(float angle) { return std::atan2(std::sin(angle), std::cos(angle)); }
    static float abs_err_angle(float a, float b) { return std::abs(wrap_yaw(a - b)); }
    static float constraint(float x, float low, float high) { return std::max(low, std::min(x, high)); }

    static geometry_msgs::Vector3 px4_reference(const pr_t& command) {
        geometry_msgs::Vector3 reference;
        // ROS FLU roll has the opposite sign to the planner's bank convention.
        reference.x = -command.w_roll_c;
        reference.y = command.gamma_c;
        reference.z = command.wp.V;
        return reference;
    }

    static px4_flight::Reference px4_command(const pr_t& command) {
        return {command.w_roll_c, command.gamma_c, command.wp.V};
    }

    float climb_angle_limit() const {
        return px4_control ? std::min(max_climb_angle, px4_flight::flight_path_limit(px4_limits.climb_rate, mp_V))
                           : max_climb_angle;
    }

    float descent_angle_limit() const {
        return px4_control ? std::min(max_descent_angle, px4_flight::flight_path_limit(px4_limits.sink_rate, mp_V))
                           : max_descent_angle;
    }

    pr_t generate_unlimited_agility_cmd(const wp_t& wp, const s_t& s) {
        pr_t result;
        const float speed = std::max(min_speed, s.V);
        const float distance = std::max(0.1f, wp.d);
        const float gain = 2.0f * speed / distance;
        const float gamma_c = std::atan2(wp.h - s.h, distance);
        const float gamma_dot = gain * (gamma_c - s.gamma);
        const float y = 2.0f * speed * speed * std::sin(wp.theata) * std::pow(std::cos(s.gamma), 2);
        const float x = distance * (gravity * std::cos(s.gamma) + speed * gamma_dot);
        const float bank_limit = px4_control ? px4_limits.roll_max : mp_max_roll;
        result.w_roll_c = constraint(std::atan2(y, x), -bank_limit, bank_limit);
        result.gamma_c = constraint(gamma_c, -descent_angle_limit(), climb_angle_limit());
        result.t_way = horizon_time;
        result.wp = wp;
        if (px4_control) return result;
        const float lift_scale = k * speed * speed * std::max(0.1f, std::cos(result.w_roll_c));
        const float a = (gamma_dot * speed + gravity * std::cos(gamma_c)) / lift_scale;
        const float b = s.T / lift_scale;
        const float denominator = std::max(1e-5f, CL_k1 + b);
        result.attack_c = constraint(std::asin(constraint((a - CL_k2) / denominator, -1.0f, 1.0f)),
                                     mp_min_attack, mp_max_attack);
        result.T_c = constraint((k * speed * speed * C_D(result.attack_c) + gravity * std::sin(gamma_c)) /
            std::max(0.1f, std::cos(result.attack_c)) + mp_k_T * gain * (wp.V - speed), 0.0f, max_thrust);
        return result;
    }

    bool collision_check(float x, float y, float z, float prediction_time = 0.0f) const {
        float min_clearance_fraction = 1.0f;
        return collision_check(x, y, z, prediction_time, min_clearance_fraction);
    }

    bool collision_check(float x, float y, float z, float prediction_time, float& min_clearance_fraction) const {
        if (!valid_position({x, y, z})) return true;
        const obstacle_geometry::Vector point{x, y, z};
        if (depth_obstacles) {
            return !depth_obstacles->available(ros::Time::now()) ||
                depth_obstacles->check_segment(point, point, vertical_clearance, min_clearance_fraction);
        }
        const auto nearby = query_obstacles({point.point(), point.point()}, std::max(0.f, prediction_time));
        for (const auto& obs : nearby) {
            const auto center = obs.motion ? obstacle_position(*obs.motion, prediction_time) : obs.shape.center;
            if (obstacle_geometry::check_point(obs.shape, point - center, px4_control, min_clearance_fraction))
                return true;
        }
        return false;
    }

    rollout_t rollout_motion_primitive(const s_t& initial, const pr_t& pr) const {
        auto prediction = integrate_trajectory(initial, pr, prepare_rollout(initial));
        if (!valid_position(position(initial))) {
            prediction.collision = true;
            return prediction;
        }
        if (depth_obstacles) {
            if (depth_obstacles->available(ros::Time::now())) check_trajectory(prediction, {});
            else prediction.valid = false;
        } else {
            check_trajectory(prediction, query_obstacles(trajectory_bounds(prediction), prediction.times.back()));
        }
        return prediction;
    }

private:
    float trajectory_sample_step(float speed) const {
        // Bound the explicit integration step at low speeds and keep the
        // fixed-step setting as the fallback for disabled clearance.
        return vertical_clearance > 0
            ? constraint(vertical_clearance / std::max(1.f, speed), 0.005f, 0.35f) : integration_dt;
    }

    RolloutContext prepare_rollout(const s_t& initial) const {
        RolloutContext context;
        context.valid = finite_state(initial) &&
            (!px4_control || (px4_limits_ready && std::isfinite(initial.speed_integral) &&
                              px4_flight::airspeed_is_allowed(initial.V, initial.roll, px4_limits)));
        if (!context.valid) return context;
        // Estimate storage at the entry airspeed. Faster predictions can grow as needed.
        context.point_capacity = 2 + static_cast<std::size_t>(std::ceil(horizon_time / trajectory_sample_step(initial.V)));
        if (!px4_control) return context;

        context.response_model = response_at_airspeed(initial.V);
        const float initial_pitch = initial.gamma + initial.attack;
        // In a takeoff handover the measured attitude may exceed the command
        // limits. Allow recovery without moving farther beyond those limits.
        context.roll_bound = std::max(px4_limits.roll_max, std::abs(initial.roll));
        context.pitch_low = std::min(px4_limits.pitch_min, initial_pitch);
        context.pitch_high = std::max(px4_limits.pitch_max, initial_pitch);
        const float initial_vertical_rate = initial.V * std::sin(initial.gamma);
        context.vertical_rate_low = std::min(-px4_limits.sink_rate, initial_vertical_rate);
        context.vertical_rate_high = std::max(px4_limits.climb_rate, initial_vertical_rate);
        return context;
    }

    rollout_t integrate_trajectory(const s_t& initial, const pr_t& pr, const RolloutContext& context) const {
        rollout_t result;
        const auto reference = px4_command(pr);
        result.valid = context.valid && std::isfinite(pr.T_c) && std::isfinite(pr.attack_c) &&
            std::isfinite(pr.w_roll_c) && std::isfinite(pr.t_way) && pr.t_way > 0.f &&
            (!px4_control || px4_flight::reference_is_allowed(reference, px4_limits));
        if (result.valid) {
            result.states.reserve(context.point_capacity);
            result.times.reserve(context.point_capacity);
        }
        result.states.push_back(initial);
        result.times.push_back(0.f);
        if (!result.valid) return result;

        s_t s = initial;
        const auto& response_model = context.response_model;
        constexpr float attitude_tolerance = 0.001f;
        constexpr float vertical_rate_tolerance = 0.01f;
        for (float t = 0; t < pr.t_way;) {
            const float next_time = std::min(pr.t_way, t + trajectory_sample_step(s.V));
            // Keep the collision-check spacing speed-adaptive. Resolve the
            // faster longitudinal response between those output points.
            const float interval = next_time - t;
            const int substeps = response_model.calibrated() ? static_cast<int>(std::ceil(interval / .02f)) : 1;
            const float dt = interval / substeps;
            const float start_time = t;
            for (int i = 0; i < substeps; ++i) {
                advance_state(s, pr, reference, response_model, dt);
                t = i + 1 == substeps ? next_time : start_time + (i + 1) * dt;
                const float pitch = s.gamma + s.attack;
                const float vertical_rate = s.V * std::sin(s.gamma);
                const bool outside_limits = px4_control
                    ? !px4_flight::airspeed_is_allowed(s.V, s.roll, px4_limits) ||
                        std::abs(s.roll) > context.roll_bound + attitude_tolerance ||
                        pitch < context.pitch_low - attitude_tolerance || pitch > context.pitch_high + attitude_tolerance ||
                        vertical_rate < context.vertical_rate_low - vertical_rate_tolerance ||
                        vertical_rate > context.vertical_rate_high + vertical_rate_tolerance
                    : s.V < min_speed || s.V > max_speed;
                if (!finite_state(s) || outside_limits || std::abs(s.gamma) > 80.0f * Rad2Deg) {
                    result.valid = false;
                    break;
                }
            }
            result.states.push_back(s);
            result.times.push_back(t);
            if (!result.valid) break;
        }
        if (result.valid && px4_control) {
            const float pitch = s.gamma + s.attack;
            const float vertical_rate = s.V * std::sin(s.gamma);
            result.valid = std::abs(s.roll) <= px4_limits.roll_max + attitude_tolerance &&
                pitch >= px4_limits.pitch_min - attitude_tolerance &&
                pitch <= px4_limits.pitch_max + attitude_tolerance &&
                vertical_rate >= -px4_limits.sink_rate - vertical_rate_tolerance &&
                vertical_rate <= px4_limits.climb_rate + vertical_rate_tolerance;
        }
        return result;
    }

    void advance_state(s_t& s, const pr_t& pr, const px4_flight::Reference& reference,
                       const px4_flight::ResponseModel& model, float dt) const {
        const float speed = std::max(1.f, s.V);
        flight_rates rates;
        float attack_rate;
        if (px4_control) {
            const auto response = px4_flight::predict(
                {s.V, s.gamma, s.roll, s.gamma + s.attack, s.speed_integral}, reference,
                px4_limits, dt, model);
            rates = {response.airspeed, response.flight_path, response.course, response.roll};
            s.speed_integral = response.integral;
            attack_rate = response.pitch_rate - response.flight_path;
        } else {
            const float lift = s.T * std::sin(s.attack) / speed + k * speed * C_L(s.attack);
            rates.airspeed = s.T * std::cos(s.attack) - k * speed * speed * C_D(s.attack) - gravity * std::sin(s.gamma);
            rates.flight_path = lift * std::cos(s.roll) - gravity * std::cos(s.gamma) / speed;
            rates.course = lift * std::sin(s.roll) / std::max(0.1f, std::cos(s.gamma));
            rates.roll = 2.0f * (pr.w_roll_c - s.roll);
            attack_rate = pr.attack_c - s.attack;
            s.T += -std::expm1(-10.0f * dt) * (pr.T_c - s.T);
        }
        s.pos[0] += speed * std::cos(s.gamma) * std::cos(s.sigma) * dt;
        s.pos[1] += speed * std::cos(s.gamma) * std::sin(s.sigma) * dt;
        s.h += speed * std::sin(s.gamma) * dt;
        s.V += rates.airspeed * dt;
        s.gamma += rates.flight_path * dt;
        s.sigma = wrap_yaw(s.sigma + rates.course * dt);
        s.d_sigma = rates.course;
        s.roll += rates.roll * dt;
        s.attack += attack_rate * dt;
    }

public:
    float evaluate_motion_primitive(const s_t& s, const pr_t& pr) const {
        return evaluate_motion_primitive(s, pr, rollout_motion_primitive(s, pr));
    }

    float evaluate_motion_primitive(const s_t&, const pr_t& pr, const rollout_t& prediction) const {
        if (!prediction.valid || prediction.states.empty() || (px4_control && prediction.collision))
            return std::numeric_limits<float>::infinity();
        const s_t& end = prediction.states.back();
        const float ex = global_target.pos[0] - end.pos[0], ey = global_target.pos[1] - end.pos[1];
        const float ez = global_target.h - end.h;
        const float horizontal_distance = std::hypot(ex, ey);
        float cost = distance_weight * std::sqrt(ex*ex + ey*ey + ez*ez) + altitude_weight * std::abs(ez);
        if (horizontal_distance > 1.0f) cost += heading_weight * abs_err_angle(std::atan2(ey, ex), end.sigma);
        if (last_pr_ptr) {
            if (!px4_control) cost += 0.1f * std::abs(pr.attack_c - last_pr_ptr->attack_c);
            cost += 1.0f * std::abs(pr.w_roll_c - last_pr_ptr->w_roll_c);
            if (px4_control)
                cost += 0.1f * std::abs(pr.gamma_c - last_pr_ptr->gamma_c);
            else
                cost += 0.05f * std::abs(pr.T_c - last_pr_ptr->T_c);
        }
        if (prediction.collision) cost += collision_cost;
        return cost;
    }

    visualization_msgs::Marker visual_motion_primitive(const s_t& s, const pr_t& pr) const {
        return visual_motion_primitive(rollout_motion_primitive(s, pr));
    }

    visualization_msgs::Marker visual_motion_primitive(const rollout_t& prediction) const {
        visualization_msgs::Marker marker;
        marker.header.frame_id = "world";
        marker.header.stamp = ros::Time::now();
        marker.type = visualization_msgs::Marker::LINE_STRIP;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.orientation.w = 1;
        marker.scale.x = 0.12;
        marker.color.g = 1;
        marker.color.a = prediction.valid && !prediction.collision ? 0.65 : 0.15;
        for (const auto& s : prediction.states) {
            if (!finite_state(s)) break;
            geometry_msgs::Point p;
            p.x = s.pos[0]; p.y = s.pos[1]; p.z = s.h;
            marker.points.push_back(p);
        }
        return marker;
    }

    visualization_msgs::Marker goal_visual() const {
        visualization_msgs::Marker marker;
        marker.header.frame_id = "world";
        marker.header.stamp = ros::Time::now();
        marker.ns = "goal";
        marker.id = 1;
        marker.type = visualization_msgs::Marker::SPHERE;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.position.x = global_target.pos[0];
        marker.pose.position.y = global_target.pos[1];
        marker.pose.position.z = global_target.h;
        marker.pose.orientation.w = 1;
        marker.scale.x = marker.scale.y = marker.scale.z = 5;
        marker.color.g = marker.color.b = marker.color.a = 1;
        return marker;
    }

    visualization_msgs::MarkerArray collision_visual() const {
        visualization_msgs::MarkerArray result;
        int id = 1;
        for (size_t i = 0; i < static_obs_vec.size(); ++i) {
            const auto& obs = static_obs_vec[i];
            auto marker = cylinder_marker("static_obs" + std::to_string(i + 1), id++, obs.pos[0], obs.pos[1], obs.z, obs.r, obs.height);
            marker.color.b = 1;
            result.markers.push_back(marker);
        }
        for (size_t i = 0; i < dyn_obs_vec.size(); ++i) {
            const auto& obs = dyn_obs_vec[i];
            auto marker = cylinder_marker("dyn_obs" + std::to_string(i + 1), id++, obs.current_pos[0], obs.current_pos[1], obs.z, obs.r, obs.height);
            marker.color.r = 1;
            result.markers.push_back(marker);
        }
        for (size_t i = 0; i < sphere_obs_vec.size(); ++i) {
            const auto& obs = sphere_obs_vec[i];
            auto marker = cylinder_marker("sphere_obs" + std::to_string(i + 1), id++,
                                          obs.x, obs.y, obs.z, obs.r, 2 * obs.r);
            marker.type = visualization_msgs::Marker::SPHERE;
            marker.color.b = 1.0f;
            result.markers.push_back(marker);
        }
        for (size_t i = 0; i < horizontal_obs_vec.size(); ++i) {
            const auto& obs = horizontal_obs_vec[i];
            auto marker = cylinder_marker("horizontal_obs" + std::to_string(i + 1), id++,
                                          obs.x, obs.y, obs.z, obs.r, obs.length);
            marker.pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0.0, M_PI / 2.0, obs.yaw);
            marker.color.b = 1.0f;
            result.markers.push_back(marker);
        }
        return result;
    }

private:
    static obstacle_geometry::Vector position(const s_t& state) {
        return {state.pos[0], state.pos[1], state.h};
    }

    bool valid_position(const obstacle_geometry::Vector& p) const {
        return std::isfinite(p.x) && std::isfinite(p.y) &&
            std::isfinite(p.z) && p.z >= min_altitude && p.z <= max_altitude;
    }

    static obstacle_geometry::Box trajectory_bounds(const rollout_t& path) {
        const auto start = position(path.states.front()).point();
        obstacle_geometry::Box bounds(start, start);
        for (const auto& state : path.states) {
            if (std::isfinite(state.pos[0]) && std::isfinite(state.pos[1]) && std::isfinite(state.h))
                obstacle_geometry::bg::expand(bounds, position(state).point());
        }
        return bounds;
    }

    void build_obstacle_index() {
        using namespace obstacle_geometry;
        std::vector<Entry> entries;
        const auto insert = [&](const Shape& shape) {
            const auto bounds = shape.bounds();
            entries.emplace_back(bounds, static_geometry.size());
            static_geometry.push_back({shape, bounds});
        };
        for (const auto& obs : static_obs_vec)
            insert({{obs.pos[0], obs.pos[1], obs.z}, obs.r, obs.height / 2, 0.2f * obs.r, vertical_clearance});
        for (const auto& obs : sphere_obs_vec)
            insert({{obs.x, obs.y, obs.z}, obs.r, 0, std::max(0.2f * obs.r, vertical_clearance), 0, 0, 0, true});
        for (const auto& obs : horizontal_obs_vec) {
            const float margin = std::max(0.2f * obs.r, vertical_clearance);
            insert({{obs.x, obs.y, obs.z}, obs.r, obs.length / 2, margin, margin, obs.axis_x, obs.axis_y});
        }
        static_index = Index(entries.begin(), entries.end());
    }

    static obstacle_geometry::Vector circular_position(const dyn_obs_t& obs, float time) {
        const float angle = obs.angle + obs.angular_velocity * time;
        return {obs.center[0] + obs.radius * std::cos(angle),
                obs.center[1] + obs.radius * std::sin(angle), obs.z};
    }

    static obstacle_geometry::Vector obstacle_position(const dyn_obs_t& obs, float time) {
        const obstacle_geometry::Vector current{obs.current_pos[0], obs.current_pos[1], obs.z};
        if (time <= 0) return current;
        if (obs.type == "linear")
            return {current.x + obs.velocity * std::cos(obs.direction) * time,
                    current.y + obs.velocity * std::sin(obs.direction) * time, obs.z};
        if (obs.type == "circular") return circular_position(obs, time);
        return current;
    }

    std::vector<NearbyObstacle> query_obstacles(const obstacle_geometry::Box& bounds, float duration) const {
        using namespace obstacle_geometry;
        std::vector<NearbyObstacle> nearby;
        const auto overlaps = bgi::intersects(bounds);
        for (auto it = static_index.qbegin(overlaps); it != static_index.qend(); ++it)
            nearby.push_back(static_geometry[it->second]);

        std::vector<Entry> moving_entries;
        std::vector<NearbyObstacle> moving;
        moving_entries.reserve(dyn_obs_vec.size());
        moving.reserve(dyn_obs_vec.size());
        for (const auto& obs : dyn_obs_vec) {
            Shape shape{obstacle_position(obs, 0), obs.r, obs.height / 2, 0.2f * obs.r, vertical_clearance};
            auto swept = shape.bounds();
            if (obs.type == "circular" && duration > 0) {
                shape.center = {obs.center[0], obs.center[1], obs.z};
                const float radius = std::abs(obs.radius);
                bg::expand(swept, shape.bounds(radius, radius));
            } else {
                shape.center = obstacle_position(obs, duration);
                bg::expand(swept, shape.bounds());
            }
            moving_entries.emplace_back(swept, moving.size());
            moving.push_back({shape, swept, &obs});
        }
        const Index moving_index(moving_entries.begin(), moving_entries.end());
        for (auto it = moving_index.qbegin(overlaps); it != moving_index.qend(); ++it)
            nearby.push_back(moving[it->second]);
        return nearby;
    }

    void check_trajectory(rollout_t& path, const std::vector<NearbyObstacle>& nearby,
                          std::size_t* checks = nullptr) const {
        using namespace obstacle_geometry;
        Vector from = position(path.states.front());
        if (depth_obstacles) {
            for (const auto& state : path.states) {
                if (checks) ++*checks;
                const auto to = position(state);
                if (!valid_position(to) ||
                    depth_obstacles->check_segment(from, to, vertical_clearance, path.min_clearance_fraction)) {
                    path.collision = true;
                    return;
                }
                from = to;
            }
            return;
        }
        float from_time = 0;
        for (std::size_t i = 0; i < path.states.size(); ++i) {
            if (checks) ++*checks;
            const auto to = position(path.states[i]);
            const float to_time = path.times[i];
            if (!valid_position(to)) {
                path.collision = true;
                return;
            }
            const auto bounds = segment_bounds(from, to);
            for (const auto& obs : nearby) {
                if (!bg::intersects(bounds, obs.bounds)) continue;
                const auto* motion = obs.motion;
                const Vector center = motion ? obstacle_position(*motion, to_time) : obs.shape.center;
                bool hit;
                if (i == 0) {
                    hit = check_point(obs.shape, to - center, px4_control, path.min_clearance_fraction);
                } else {
                    Vector previous_center = motion ? obstacle_position(*motion, from_time) : center;
                    float expansion = 0;
                    if (motion && motion->type == "circular") {
                        previous_center = circular_position(*motion, from_time);
                        // Bound the arc's deviation from its chord using the
                        // maximum acceleration over the sample interval.
                        const float angle = motion->angular_velocity * (to_time - from_time);
                        expansion = std::abs(motion->radius) * angle * angle / 8.f;
                    }
                    hit = check_segment(obs.shape, from - previous_center, to - center, expansion,
                                        px4_control, path.min_clearance_fraction);
                }
                if (hit) {
                    path.collision = true;
                    return;
                }
            }
            from = to;
            from_time = to_time;
        }
    }

    void publish_selected_trajectory(const rollout_t& prediction, const ros::Time& stamp) const {
        if (selected_trajectory_pub.getNumSubscribers() == 0) return;
        nav_msgs::Path path;
        path.header.stamp = stamp;
        path.header.frame_id = "world";
        const ros::Time start = state_stamp.isZero() ? stamp : state_stamp;
        path.poses.reserve(prediction.states.size());
        for (std::size_t i = 0; i < prediction.states.size(); ++i) {
            const auto& state = prediction.states[i];
            geometry_msgs::PoseStamped pose;
            pose.header.frame_id = path.header.frame_id;
            pose.header.stamp = start + ros::Duration(prediction.times[i]);
            pose.pose.position.x = state.pos[0];
            pose.pose.position.y = state.pos[1];
            pose.pose.position.z = state.h;
            pose.pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(-state.roll, -state.gamma - state.attack,
                                                                          state.sigma);
            path.poses.push_back(pose);
        }
        selected_trajectory_pub.publish(path);
    }

    static float xml_number(const XmlRpc::XmlRpcValue& values, const char* key) {
        if (values.hasMember(key)) {
            const auto& value = values[key];
            if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) return static_cast<float>(static_cast<double>(value));
            if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) return static_cast<float>(static_cast<int>(value));
        }
        return std::numeric_limits<float>::quiet_NaN();
    }

    void load_px4_response() {
        XmlRpc::XmlRpcValue rows;
        if (!nh.getParam("motion_primitive/response_calibration", rows)) return;
        if (rows.getType() != XmlRpc::XmlRpcValue::TypeArray || (rows.size() != 0 && rows.size() != 6)) {
            ROS_ERROR("Expected six measured PX4 response points at 10–60 m/s");
            return;
        }
        std::vector<px4_flight::ResponsePoint> points;
        for (int i = 0; i < rows.size(); ++i) {
            const auto& row = rows[i];
            const float airspeed = xml_number(row, "airspeed");
            const px4_flight::ResponseModel model{xml_number(row, "pitch_tau"), xml_number(row, "path_tau"),
                xml_number(row, "roll_tau"), xml_number(row, "equilibrium_attack_deg") * Rad2Deg,
                xml_number(row, "bank_attack_deg") * Rad2Deg};
            if (airspeed != 10.f * (i + 1) || !model.valid() || !model.calibrated()) {
                ROS_ERROR("Invalid PX4 response calibration at row %d", i + 1);
                return;
            }
            points.push_back({airspeed, model});
        }
        px4_response_points = std::move(points);
    }

    px4_flight::ResponseModel response_at_airspeed(float airspeed) const {
        px4_flight::ResponseModel response;
        if (!px4_control || !px4_calibrated_response) return response;
        if (px4_response_points.empty()) {
            if (std::abs(airspeed - 30.f) <= 2.f) return px4_flight::provisional_response(airspeed);
        } else {
            px4_flight::interpolate_response(px4_response_points, airspeed, response);
        }
        return response;
    }

    bool load_px4_limits() {
        XmlRpc::XmlRpcValue snapshot;
        if (!nh.getParam("px4_flight_limits", snapshot) ||
            snapshot.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
            ROS_WARN_THROTTLE(2.0, "Waiting for PX4 flight limits from MAVROS");
            return false;
        }
        const auto number = [&snapshot](const char* key) { return xml_number(snapshot, key); };
        const px4_flight::Limits configured{
            number("airspeed_min"), number("airspeed_max"), number("airspeed_stall"),
            number("roll_max"), number("pitch_min"), number("pitch_max"),
            number("roll_rate"), number("pitch_rate_down"), number("pitch_rate_up"), number("yaw_rate"),
            number("throttle_min"), number("throttle_max"), number("throttle_trim"),
            number("pitch_trim"), number("speed_kp"), number("speed_ki"),
            number("climb_rate"), number("sink_rate")};
        if (!configured.valid() || !px4_flight::airspeed_is_allowed(mp_V, 0.f, configured)) {
            ROS_ERROR_THROTTLE(2.0, "PX4 flight limits are invalid or exclude the configured airspeed %.1f m/s", mp_V);
            return false;
        }
        px4_limits = configured;
        px4_limits_ready = true;
        if (!px4_response_points.empty()) {
            ROS_INFO("PX4 trajectory prediction: measured response interpolated by CAS from 10 to 60 m/s");
        } else {
            ROS_INFO("PX4 trajectory prediction: %s", px4_calibrated_response ?
                     "provisional high-speed response near 30 m/s CAS" : "standard response");
        }
        ROS_INFO("PX4 planning envelope: airspeed [%.1f, %.1f] m/s, bank %.1f deg, pitch [%.1f, %.1f] deg, vertical speed [%.1f, %.1f] m/s",
            configured.airspeed_min, configured.airspeed_max, configured.roll_max / Rad2Deg,
            configured.pitch_min / Rad2Deg, configured.pitch_max / Rad2Deg, -configured.sink_rate, configured.climb_rate);
        return true;
    }

    void load_angle(const std::string& name, float& value, float degrees) {
        nh.param<float>("motion_primitive/" + name, value, degrees);
        value *= Rad2Deg;
    }
    static bool finite_state(const s_t& s) {
        return std::isfinite(s.V) && std::isfinite(s.gamma) && std::isfinite(s.sigma) &&
            std::isfinite(s.T) && std::isfinite(s.h) && std::isfinite(s.pos[0]) &&
            std::isfinite(s.pos[1]) && std::isfinite(s.roll) && std::isfinite(s.attack) && std::isfinite(s.d_sigma);
    }
    visualization_msgs::Marker cylinder_marker(const std::string& name, int id, float x, float y, float z, float radius, float height) const {
        visualization_msgs::Marker marker;
        marker.header.frame_id = "world";
        marker.header.stamp = ros::Time::now();
        marker.ns = name;
        marker.id = id;
        marker.type = visualization_msgs::Marker::CYLINDER;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.position.x = x; marker.pose.position.y = y; marker.pose.position.z = z;
        marker.pose.orientation.w = 1;
        marker.scale.x = marker.scale.y = 2 * radius;
        marker.scale.z = height;
        marker.color.a = 0.5;
        return marker;
    }

    static constexpr float gravity = 9.81f;
    const float k = 1.86f, collision_cost = 10000.0f;
    float mp_d, mp_V, mp_theata, mp_max_roll, mp_max_attack, mp_min_attack, mp_k_T;
    float horizon_time, max_climb_angle, max_descent_angle, min_altitude, max_altitude;
    float integration_dt, min_speed, max_speed, max_thrust, vertical_clearance, deceleration_delta;
    float waypoint_acceptance_radius;
    TargetAirspeedSchedule airspeed_schedule;
    int roll_saturation_cycles = 3;
    float altitude_weight, distance_weight, heading_weight, altitude_tolerance;
    float CL_k1, CL_k2, CD_k1, CD_k2, tau_a;
    bool px4_control = false;
    bool px4_calibrated_response = false;
    bool px4_limits_ready = false;
    px4_flight::Limits px4_limits;
    std::vector<px4_flight::ResponsePoint> px4_response_points;
    std::unique_ptr<DepthObstacles> depth_obstacles;
    int mp_num, vertical_num, wp_i = 0, wp_n, previous_marker_count = 0;
    PlanningClock::time_point next_timing_sample = PlanningClock::time_point::min();
    s_t* state_ptr = nullptr;
    ros::Time state_stamp;
    pr_t* last_pr_ptr = nullptr;
    ros::NodeHandle nh;
    ros::Subscriber odom_sub;
    ros::Publisher cmd_pub, traj_visual_pub, obs_visual_pub, goal_visual_pub;
    ros::Publisher selected_trajectory_pub;
    ros::Timer planning_timer;
    target_t global_target;
    std::vector<target_t> wp_vec;
    std::vector<obs_t> static_obs_vec;
    std::vector<sphere_obstacle> sphere_obs_vec;
    std::vector<horizontal_obstacle> horizontal_obs_vec;
    std::vector<dyn_obs_t> dyn_obs_vec;
    std::vector<NearbyObstacle> static_geometry;
    obstacle_geometry::Index static_index;
};
#endif
