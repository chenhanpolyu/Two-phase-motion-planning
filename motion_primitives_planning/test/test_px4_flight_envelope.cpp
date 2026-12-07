#include "../src/px4_flight_envelope.h"
#include <gtest/gtest.h>

namespace {
using namespace px4_flight;
constexpr float deg = 0.017453292519943295f;

const Limits plane{10.f, 20.f, 7.f, 35.f * deg, -15.f * deg, 25.f * deg,
                   70.f * deg, 60.f * deg, 60.f * deg, 50.f * deg,
                   .05f, .60f, .25f, 2.f * deg, .045f, .02f, 8.f, 2.7f};

TEST(Px4FlightEnvelope, RejectsIncompatibleLimitsAndUnreachableSpeedTargets) {
    EXPECT_TRUE(plane.valid());
    Limits invalid = plane;
    invalid.airspeed_min = invalid.airspeed_max;
    EXPECT_FALSE(invalid.valid());
    EXPECT_FALSE(reference_is_allowed({0.f, 0.f, 21.f}, plane));
    EXPECT_FALSE(reference_is_allowed({40.f * deg, 0.f, 15.5f}, plane));
    EXPECT_TRUE(reference_is_allowed({35.f * deg, 0.f, 15.5f}, plane));
}

TEST(Px4FlightEnvelope, PredictsTheClippedPitchCommandAndCoupledBodyRates) {
    const State state{15.5f, 0.f, -35.f * deg, 2.f * deg, 0.f};
    const auto step = predict(state, {35.f * deg, 20.f * deg, 15.5f}, plane, .02f);
    EXPECT_NEAR(step.pitch_command / deg, 25.f, 1e-4);
    EXPECT_LT(step.flight_path / deg, 20.f);
    const auto body = body_rates(state, step);
    EXPECT_LE(std::abs(body.roll), plane.roll_rate + 1e-5f);
    EXPECT_LE(body.pitch, plane.pitch_rate_up + 1e-5f);
    EXPECT_GE(body.pitch, -plane.pitch_rate_down - 1e-5f);
    EXPECT_LE(std::abs(body.yaw), plane.yaw_rate + 1e-5f);
}

TEST(Px4FlightEnvelope, HighSpeedPredictsTheMeasuredClimbAfterAReversal) {
    Limits high_speed = plane;
    high_speed.airspeed_max = 45.f;
    State state{30.699f, -.019484f, -.301168f, -.062417f, .115016f};
    const Reference reference{35.f * deg, 15.466f * deg, 30.f};
    const auto model = provisional_response(state.speed);
    float height_gain = 0.f;
    for (int i = 0; i < 34; ++i) {
        const auto step = predict(state, reference, high_speed, .02f, model);
        height_gain += state.speed * std::sin(state.flight_path) * .02f;
        state.speed += step.airspeed * .02f;
        state.flight_path += step.flight_path * .02f;
        state.roll += step.roll * .02f;
        state.pitch += step.pitch_rate * .02f;
        state.integral = step.integral;
    }
    // The recorded aircraft gained about 4.45 m over this 0.68 s interval.
    EXPECT_NEAR(height_gain, 4.45f, 0.90f);
}

TEST(Px4FlightEnvelope, InterpolatesMeasuredAirspeedWithoutExtrapolating) {
    const std::vector<ResponsePoint> samples{
        {10.f, {.40f, .20f, .65f, 5.f * deg, 6.f * deg}},
        {20.f, {.30f, .10f, .45f, 1.f * deg, 3.f * deg}},
        {30.f, {.25f, .08f, .40f, -4.f * deg, 2.f * deg}},
    };
    ResponseModel model;
    EXPECT_TRUE(interpolate_response(samples, 15.f, model));
    EXPECT_NEAR(model.pitch_tau, .35f, 1e-6f);
    EXPECT_NEAR(model.path_tau, .15f, 1e-6f);
    EXPECT_NEAR(model.roll_tau, .55f, 1e-6f);
    EXPECT_NEAR(model.equilibrium_attack, 3.f * deg, 1e-6f);
    EXPECT_TRUE(interpolate_response(samples, 30.f, model));
    EXPECT_FLOAT_EQ(model.pitch_tau, .25f);
    EXPECT_FALSE(interpolate_response(samples, 30.1f, model));
    EXPECT_FALSE(interpolate_response(samples, 9.9f, model));
}

TEST(Px4FlightEnvelope, ThrottleSaturationLimitsClimbEnergyAndPreventsWindup) {
    const State state{10.f, 30.f * deg, 0.f, 32.f * deg, .20f};
    const auto step = predict(state, {0.f, 20.f * deg, 15.5f}, plane, .02f);
    EXPECT_FLOAT_EQ(step.throttle, plane.throttle_max);
    EXPECT_FLOAT_EQ(step.integral, state.integral);
    EXPECT_LT(step.airspeed, 0.f);
    EXPECT_FALSE(airspeed_is_allowed(state.speed + step.airspeed * .02f, state.roll, plane));
}

TEST(Px4FlightEnvelope, LowSpeedRequiresMoreAirspeedInASteepBank) {
    EXPECT_TRUE(airspeed_is_allowed(10.f, 0.f, plane));
    EXPECT_FALSE(airspeed_is_allowed(10.f, 68.f * deg, plane));
}

TEST(Px4FlightEnvelope, MaximumSinkRateRestrictsTheFlightPathAngleAtCruise) {
    EXPECT_FALSE(reference_is_allowed({0.f, -15.f * deg, 15.5f}, plane));
    EXPECT_TRUE(reference_is_allowed({0.f, -9.f * deg, 15.5f}, plane));
    EXPECT_NEAR(std::sin(flight_path_limit(plane.sink_rate, 15.5f)) * 15.5f, 2.7f, 1e-5f);
    EXPECT_NEAR(flight_path_limit(plane.climb_rate, 7.f) / deg, 90.f, 1e-4f);
}
}  // namespace

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
