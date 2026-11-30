// Target line of sight from a tracked box (include/target_los.h): the port of the vehicle
// tracker's estimator (drone_tracker src/hybrid_tracker/target_los.h, itself golden-tested
// against airsim_tracker/target_los.py at ab115d8). The golden cases are the tracker's, so that
// the bridge derives from a box and the nearest /fpv/gimbal sample exactly what the tracker
// derives from the same box on the vehicle.
//
// g++ -std=c++17 -O1 -I include test/target_los_test.cpp -o /tmp/tlt && /tmp/tlt
#include "target_los.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

namespace
{
    int checks = 0;
    int failures = 0;

    void check(bool condition, const char *message)
    {
        ++checks;
        if (!condition) {
            ++failures;
            std::printf("FAIL: %s\n", message);
        }
    }

    bool close(double actual, double expected, double tolerance = 1e-10)
    {
        return std::abs(actual - expected) <= tolerance;
    }

    using apm_bridge::TargetLosEstimator;

    // Rz(yaw) * Ry(pitch) * Rx(roll), as in the tracker's test
    tf2::Matrix3x3 rotation(double yaw, double pitch, double roll)
    {
        tf2::Matrix3x3 rz, ry, rx;
        rz.setValue(std::cos(yaw), -std::sin(yaw), 0, std::sin(yaw), std::cos(yaw), 0, 0, 0, 1);
        ry.setValue(std::cos(pitch), 0, std::sin(pitch), 0, 1, 0, -std::sin(pitch), 0, std::cos(pitch));
        rx.setValue(1, 0, 0, 0, std::cos(roll), -std::sin(roll), 0, std::sin(roll), std::cos(roll));
        return rz * ry * rx;
    }

    // Where a camera with focal 600 px and centre (768, 480) sees a ray: u = cx - fx * y / x
    std::pair<double, double> pixel(const tf2::Vector3 &ray)
    {
        return {768 - 600 * ray.y() / ray.x(), 480 - 600 * ray.z() / ray.x()};
    }

    std::pair<double, double> norm(const TargetLosEstimator::Sample &s)
    {
        return {s.pitch_rate, s.yaw_rate};
    }

    void testAnglesAndValidation()
    {
        const tf2::Matrix3x3 identity = tf2::Matrix3x3::getIdentity();
        TargetLosEstimator estimator(600, 600, 768, 480);
        auto result = estimator.update(828, 540, 1000000000, identity);
        check(close(result.pitch, std::atan2(.1, std::hypot(1., -.1))), "pitch down positive");
        check(close(result.yaw, std::atan2(-.1, 1.)), "yaw left positive");
        check(result.pitch_rate == 0 && result.yaw_rate == 0, "first sample has zero angular rates");
        result = estimator.update(708, 480, 1100000000, identity);
        check(result.yaw_rate > 0, "moving target has nonzero yaw rate");
        result = estimator.update(648, 480, 2000000000, identity);
        check(result.pitch_rate == 0 && result.yaw_rate == 0, "long gap clears velocity");
        for (int kind = 0; kind < 4; ++kind) {
            bool rejected = false;
            try {
                tf2::Matrix3x3 scaled = identity, reflected = identity;
                scaled[0][0] = scaled[1][1] = scaled[2][2] = 2.0;
                reflected[0][0] = -1.0;
                estimator.update(kind == 1 ? std::numeric_limits<double>::quiet_NaN() : 768, 480,
                                 kind == 0 ? 2000000000 : 2100000000,
                                 kind == 2 ? scaled : kind == 3 ? reflected : identity);
            } catch (const std::invalid_argument &) { rejected = true; }
            check(rejected, "reject repeated time, NaN, scaling and reflection");
        }
        check(estimator.lastStampNs() == 2000000000, "a rejected sample does not advance the stamp");
        estimator.reset();
        check(estimator.lastStampNs() == 0, "reset clears the stamp");
        check(norm(estimator.update(648, 480, 500000000, identity)) == std::make_pair(0.0, 0.0),
              "reset accepts a new epoch");
        TargetLosEstimator anisotropic(600, 300, 768, 480, 0);
        result = anisotropic.update(828, 510, 1000000000, identity);
        check(close(result.pitch, std::atan2(.1, std::hypot(1., -.1))), "separate fx/fy support resized camera images");
        for (int kind = 0; kind < 4; ++kind) {
            bool rejected = false;
            try {
                TargetLosEstimator invalid(kind == 0 ? 0 : 600, kind == 1 ? -1 : 600, 768, 480,
                                           kind == 2 ? -1 : .12, kind == 3 ? 0 : .3);
            } catch (const std::invalid_argument &) { rejected = true; }
            check(rejected, "reject invalid estimator configuration");
        }
    }

    void testCameraMotion()
    {
        for (double tau : {0., .12}) {
            TargetLosEstimator estimator(600, 600, 768, 480, tau);
            const tf2::Vector3 world_ray(1., .15, -.2);
            for (int i = 0; i < 60; ++i) {
                const tf2::Matrix3x3 camera = rotation(.2 * std::sin(i * .1), .3 * std::cos(i * .1), i * .02);
                const auto p = pixel(camera.transpose() * world_ray);
                const auto result = estimator.update(p.first, p.second, 1000000000LL + i * 33333000, camera);
                check(std::abs(result.pitch_rate) < 1e-10 && std::abs(result.yaw_rate) < 1e-10,
                      "stationary world target stays stationary through yaw/pitch/roll");
            }
        }
        TargetLosEstimator estimator(600, 600, 768, 480, 0);
        tf2::Vector3 previous_world_ray(0, 0, 0);
        for (int i = 0; i < 50; ++i) {
            const double t = i * .02, yaw = .2 * t, pitch = -.1 * t;
            const tf2::Vector3 ray(std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw), -std::sin(pitch));
            const tf2::Matrix3x3 camera = rotation(-.1 * t, .15 * t, .2 * t);
            const auto p = pixel(camera.transpose() * ray);
            const auto result = estimator.update(p.first, p.second, 1000000000LL + i * 20000000, camera);
            if (i > 0) {
                const tf2::Vector3 old = camera.transpose() * previous_world_ray;
                check(close(result.pitch_rate, (result.pitch - std::atan2(-old.z(), std::hypot(old.x(), old.y()))) / .02),
                      "moving target pitch compensates camera rotation");
                check(close(result.yaw_rate, (result.yaw - std::atan2(old.y(), old.x())) / .02),
                      "moving target yaw compensates camera rotation");
            }
            previous_world_ray = ray;
        }

        // Golden filtered rates from airsim_tracker/target_los.py at ab115d8 (the tracker's test
        // carries the same numbers).
        const double expected[][2] = {{0, 0}, {-.1359625571991271, .1258943168014166},
            {-.2480297877203754, .2345621446131098}, {-.3399263550801981, .3284307273525007},
            {-.4147990410745402, .409571065806772}};
        TargetLosEstimator filtered(600, 600, 768, 480);
        for (int i = 0; i < 5; ++i) {
            const auto result = filtered.update(768 + 2.25 * i, 480 - 1.75 * i, 1000000000LL + i * 20000000,
                                                rotation(i * .02, i * -.015, i * .01));
            check(close(result.pitch_rate, expected[i][0]) && close(result.yaw_rate, expected[i][1]),
                  "filtered rate transport matches the Python reference");
        }
    }

    void testQuaternionAndHistory()
    {
        const tf2::Matrix3x3 r = rotation(.3, -.2, .4);
        tf2::Quaternion q;
        r.getRotation(q);
        const tf2::Matrix3x3 back = apm_bridge::rotationFromQuaternion(2 * q.w(), 2 * q.x(), 2 * q.y(), 2 * q.z());
        for (int row = 0; row < 3; ++row)
            for (int col = 0; col < 3; ++col)
                check(close(back[row][col], r[row][col], 1e-12), "quaternion to rotation round trip, unnormalized input");
        bool rejected = false;
        try { apm_bridge::rotationFromQuaternion(0, 0, 0, 0); } catch (const std::invalid_argument &) { rejected = true; }
        check(rejected, "a zero quaternion is not a rotation");
        rejected = false;
        try { apm_bridge::rotationFromQuaternion(1, 0, std::numeric_limits<double>::quiet_NaN(), 0); }
        catch (const std::invalid_argument &) { rejected = true; }
        check(rejected, "a NaN quaternion is not a rotation");

        apm_bridge::CameraRotationHistory history(3);
        tf2::Matrix3x3 out;
        check(!history.nearest(1000000000, out), "empty history has no sample");
        const tf2::Matrix3x3 a = rotation(.01, 0, 0), b = rotation(.02, 0, 0), c = rotation(.03, 0, 0), d = rotation(.04, 0, 0);
        history.push(1000000000, a);
        history.push(1020000000, b);
        history.push(1020000000, c);     // same stamp: ignored
        check(history.size() == 2, "duplicate stamp ignored");
        check(history.nearest(1009000000, out) && close(out[1][0], a[1][0]), "nearest picks the earlier sample");
        check(history.nearest(1011000000, out) && close(out[1][0], b[1][0]), "nearest picks the later sample");
        check(history.nearest(1010000000, out) && close(out[1][0], a[1][0]), "equidistant: the earlier one");
        check(history.nearest(500000000, out) && close(out[1][0], a[1][0]), "before the first sample: the first");
        history.push(1040000000, c);
        history.push(1060000000, d);
        check(history.size() == 3, "the window keeps the newest samples");
        check(history.nearest(1000000000, out) && close(out[1][0], b[1][0]), "the oldest sample has left the window");
        history.push(900000000, d);      // clock went backwards: a new epoch
        check(history.size() == 1 && history.nearest(1000000000, out) && close(out[1][0], d[1][0]),
              "clock rollback starts a fresh rotation epoch");
    }
}

int main()
{
    testAnglesAndValidation();
    testCameraMotion();
    testQuaternionAndHistory();
    std::printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
