#ifndef PX4_FLIGHT_ENVELOPE_H
#define PX4_FLIGHT_ENVELOPE_H

#include <algorithm>
#include <cmath>
#include <vector>

namespace px4_flight {
struct Limits {
    float airspeed_min = 0, airspeed_max = 0, airspeed_stall = 0;
    float roll_max = 0, pitch_min = 0, pitch_max = 0;
    float roll_rate = 0, pitch_rate_down = 0, pitch_rate_up = 0, yaw_rate = 0;
    float throttle_min = 0, throttle_max = 0, throttle_trim = 0;
    float pitch_trim = 0, speed_kp = 0, speed_ki = 0;
    float climb_rate = 0, sink_rate = 0;

    bool valid() const {
        const float values[] = {airspeed_min, airspeed_max, airspeed_stall, roll_max, pitch_min,
            pitch_max, roll_rate, pitch_rate_down, pitch_rate_up, yaw_rate, throttle_min,
            throttle_max, throttle_trim, pitch_trim, speed_kp, speed_ki, climb_rate, sink_rate};
        for (float value : values)
            if (!std::isfinite(value)) return false;
        return airspeed_stall > 0 && airspeed_min >= airspeed_stall && airspeed_max > airspeed_min &&
            roll_max > 0 && roll_max < 1.57f && pitch_min > -1.57f && pitch_max < 1.57f &&
            pitch_min < pitch_trim && pitch_trim < pitch_max && roll_rate > 0 &&
            pitch_rate_down > 0 && pitch_rate_up > 0 && yaw_rate > 0 &&
            throttle_min >= 0 && throttle_max <= 1 && throttle_min < throttle_trim &&
            throttle_trim < throttle_max && speed_kp > 0 && speed_ki >= 0 && climb_rate > 0 && sink_rate > 0;
    }
};

struct State {
    float speed, flight_path, roll, pitch, integral;
};

struct Reference {
    float roll, flight_path, speed;
};

struct ResponseModel {
    float pitch_tau = 2.f, path_tau = 0.f, roll_tau = .5f;
    float equilibrium_attack = 0.f, bank_attack = 0.f;

    bool calibrated() const { return path_tau > 0.f; }
    bool valid() const {
        return std::isfinite(pitch_tau) && pitch_tau > 0.f &&
            std::isfinite(path_tau) && path_tau >= 0.f &&
            std::isfinite(roll_tau) && roll_tau > 0.f &&
            std::isfinite(equilibrium_attack) && std::isfinite(bank_attack);
    }
};

struct ResponsePoint {
    float airspeed;
    ResponseModel model;
};

inline bool interpolate_response(const std::vector<ResponsePoint>& points, float airspeed, ResponseModel& model) {
    if (points.empty() || !std::isfinite(airspeed) || airspeed < points.front().airspeed ||
        airspeed > points.back().airspeed) return false;
    const auto right = std::lower_bound(points.begin(), points.end(), airspeed,
        [](const ResponsePoint& point, float requested) { return point.airspeed < requested; });
    if (right == points.begin() || right->airspeed == airspeed) {
        model = right->model;
        return true;
    }
    const auto& left = *(right - 1);
    const float fraction = (airspeed - left.airspeed) / (right->airspeed - left.airspeed);
    const auto linear = [fraction](float a, float b) { return a + fraction * (b - a); };
    model = {linear(left.model.pitch_tau, right->model.pitch_tau),
             linear(left.model.path_tau, right->model.path_tau),
             linear(left.model.roll_tau, right->model.roll_tau),
             linear(left.model.equilibrium_attack, right->model.equilibrium_attack),
             linear(left.model.bank_attack, right->model.bank_attack)};
    return true;
}

inline ResponseModel provisional_response(float measured_speed) {
    constexpr float deg = 0.01745329252f;
    return {.38f, .065f, .5f, deg * (-4.14f + .364f * (30.f - measured_speed)), 4.48f * deg};
}

struct Prediction {
    float airspeed, flight_path, course, roll;
    float integral, pitch_command, throttle;
    float pitch_rate;
};

struct BodyRates {
    float roll, pitch, yaw;
};

inline float clamp(float value, float low, float high) {
    return std::max(low, std::min(value, high));
}

inline bool airspeed_is_allowed(float speed, float roll, const Limits& limits) {
    // Calibrated stall speed increases with load factor in a coordinated turn.
    const float stall = limits.airspeed_stall / std::sqrt(std::max(0.01f, std::cos(roll)));
    return speed >= std::max(limits.airspeed_min, stall) && speed <= limits.airspeed_max;
}

inline float flight_path_limit(float vertical_rate, float speed) {
    return std::asin(clamp(vertical_rate / speed, 0.f, 1.f));
}

inline bool reference_is_allowed(const Reference& command, const Limits& limits) {
    return std::abs(command.roll) <= limits.roll_max &&
        airspeed_is_allowed(command.speed, command.roll, limits) &&
        command.flight_path >= -flight_path_limit(limits.sink_rate, command.speed) &&
        command.flight_path <= flight_path_limit(limits.climb_rate, command.speed);
}

inline BodyRates body_rates(const State& state, const Prediction& rates) {
    // The planner stores positive left bank and nose-up pitch with an ENU course.
    // Convert the integrated Euler rates into PX4 FRD body rates.
    const float sin_roll = std::sin(state.roll), cos_roll = std::cos(state.roll);
    const float yaw_horizontal = std::cos(state.pitch) * rates.course;
    return {-rates.roll + std::sin(state.pitch) * rates.course,
            cos_roll * rates.pitch_rate + sin_roll * yaw_horizontal,
            sin_roll * rates.pitch_rate - cos_roll * yaw_horizontal};
}

inline Prediction predict(const State& state, const Reference& command,
                          const Limits& limits, float dt, const ResponseModel& model = {}) {
    // Mirror the bridge's flight-path controller and anti-windup airspeed PI.
    const float pitch = clamp(limits.pitch_trim + command.flight_path +
        (command.flight_path - state.flight_path), limits.pitch_min, limits.pitch_max);
    const float error = command.speed - state.speed;
    const float proportional = limits.throttle_trim + limits.speed_kp * error;
    const float integral = clamp(state.integral + limits.speed_ki * error * dt,
        limits.throttle_min - limits.throttle_trim, limits.throttle_max - limits.throttle_trim);
    const float raw_throttle = proportional + integral;
    const float throttle = clamp(raw_throttle, limits.throttle_min, limits.throttle_max);
    const bool integrate = throttle == raw_throttle ||
        (raw_throttle > limits.throttle_max && error < 0) ||
        (raw_throttle < limits.throttle_min && error > 0);

    // Account for the along-path component of gravity in the speed response.
    constexpr float gravity = 9.81f;
    const float pitch_rate = (pitch - state.pitch) / model.pitch_tau;
    float flight_path_rate = pitch_rate;
    if (model.calibrated()) {
        const float equilibrium_attack = model.equilibrium_attack + model.bank_attack * (1.f - std::cos(state.roll));
        flight_path_rate = (state.pitch - state.flight_path - equilibrium_attack) / model.path_tau;
    }
    Prediction rates{(throttle - limits.throttle_trim) / (2.f * limits.speed_kp) -
                         gravity * std::sin(state.flight_path),
                     flight_path_rate,
                     gravity * std::tan(state.roll) / std::max(1.f, state.speed),
                     (command.roll - state.roll) / model.roll_tau,
                     integrate ? integral : state.integral, pitch, throttle, pitch_rate};
    const auto body = body_rates(state, rates);
    const float pitch_rate_limit = body.pitch >= 0 ? limits.pitch_rate_up : limits.pitch_rate_down;
    const float ratio = std::max({1.f, std::abs(body.roll) / limits.roll_rate,
        std::abs(body.pitch) / pitch_rate_limit, std::abs(body.yaw) / limits.yaw_rate});
    rates.roll /= ratio;
    rates.flight_path /= ratio;
    rates.pitch_rate /= ratio;
    rates.course /= ratio;
    return rates;
}
}  // namespace px4_flight

#endif
