#pragma once

#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace apm_bridge
{
    // Target line of sight derived in this node from the tracker's box (/fpv/target_bbox) and the
    // camera attitude this node itself publishes on /fpv/gimbal. The derivation is brought over
    // unchanged from the tracker-side estimator of the drone_tracker package (src/hybrid_tracker/
    // target_los.h, rotation_history.h, and the frame context in drone_tracker_node.cpp), so that
    // the gimbal loop sees the same thing in simulation and on the vehicle; it holds for any
    // tracker that measures boxes in this camera (the vehicle's tracker is not that package,
    // 2026-12-15):
    //   - the rotation is the /fpv/gimbal sample NEAREST to the box's stamp (a real camera has
    //     no capture-time pose; until 2026-11-30 the simulator tracker published a
    //     /fpv/target_los computed from the image's true capture pose, a path the vehicle never
    //     takes),
    //   - ray = [1, -(u - cx)/fx, -(v - cy)/fy] in camera FLU: pitch down positive, yaw left
    //     positive, radians and rad/s,
    //   - the rates are those of the target in the world (the previous ray is carried into the
    //     current camera frame, so the camera's own motion is compensated), low-passed.
    // The tracker's /fpv/target_los is no longer consumed by this node.
    //
    // One thing a box cannot carry by itself: a tracker that re-anchors its box on its detector
    // (a YOLO pull-back) restarts its own rate filter, because the box jump is not target motion.
    // Such a tracker marks the first box after it in vision_msgs/Detection2D.id:
    inline constexpr const char *kReanchoredBoxId = "reanchored";
    // and the rate filter here starts over for that box too, as the trackers do for their own LOS.

    // Camera-to-world rotation of a (w, x, y, z) quaternion, as the trackers build it from
    // /fpv/gimbal. Normalizes first. Throws std::invalid_argument for a non-finite or zero one.
    inline tf2::Matrix3x3 rotationFromQuaternion(double w, double x, double y, double z)
    {
        const double norm = std::sqrt(w * w + x * x + y * y + z * z);
        if (!std::isfinite(norm) || norm <= 0.0)
            throw std::invalid_argument("Camera orientation quaternion is not a rotation");
        w /= norm; x /= norm; y /= norm; z /= norm;
        tf2::Matrix3x3 r;
        r.setValue(1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y),
                   2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x),
                   2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y));
        return r;
    }

    // Sliding window of the camera attitude by stamp (nanoseconds), the vehicle tracker's
    // RotationHistory: equal stamps are ignored, a stamp that goes backwards starts a new epoch.
    // Thread-safe: the bridge's gimbal backends publish on their own worker thread, the box
    // callback runs on the node's executor.
    class CameraRotationHistory
    {
    public:
        explicit CameraRotationHistory(size_t max_len = 100) : max_len_(max_len) {}

        void push(int64_t stamp_ns, const tf2::Matrix3x3 &rotation)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!samples_.empty()) {
                if (stamp_ns == samples_.back().first)
                    return;
                if (stamp_ns < samples_.back().first)
                    samples_.clear();
            }
            samples_.emplace_back(stamp_ns, rotation);
            while (samples_.size() > max_len_)
                samples_.pop_front();
        }

        // The sample whose stamp is nearest to stamp_ns (the earlier one of two equally near).
        bool nearest(int64_t stamp_ns, tf2::Matrix3x3 &out) const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (samples_.empty())
                return false;
            size_t best = 0;
            int64_t best_diff = std::numeric_limits<int64_t>::max();
            for (size_t i = 0; i < samples_.size(); ++i) {
                const int64_t diff = std::llabs(samples_[i].first - stamp_ns);
                if (diff < best_diff) {
                    best_diff = diff;
                    best = i;
                }
            }
            out = samples_[best].second;
            return true;
        }

        size_t size() const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return samples_.size();
        }

    private:
        mutable std::mutex mutex_;
        size_t max_len_;
        std::deque<std::pair<int64_t, tf2::Matrix3x3>> samples_;
    };

    class TargetLosEstimator
    {
    public:
        struct Sample
        {
            double pitch = 0, yaw = 0;           // rad, camera FLU: pitch down, yaw left
            double pitch_rate = 0, yaw_rate = 0; // rad/s, ego-compensated, low-passed
        };

        // fx, fy: focal length in px; (cx, cy): principal point in px; rate_tau: low-pass on the
        // rates, s (0 = none); max_gap: a gap between two boxes longer than this clears the rates.
        TargetLosEstimator(double fx, double fy, double cx, double cy, double rate_tau = 0.12, double max_gap = 0.3)
            : fx_(fx), fy_(fy), cx_(cx), cy_(cy), rate_tau_(rate_tau), max_gap_(max_gap)
        {
            if (!std::isfinite(fx) || fx <= 0 || !std::isfinite(fy) || fy <= 0 ||
                !std::isfinite(cx) || !std::isfinite(cy) ||
                !std::isfinite(rate_tau) || rate_tau < 0 ||
                !std::isfinite(max_gap) || max_gap <= 0)
                throw std::invalid_argument("Invalid target LOS intrinsics or filtering parameters");
        }

        void reset()
        {
            has_previous_ = false;
            rate_[0] = rate_[1] = 0.0;
        }

        // Stamp of the last box that was fed, ns; 0 after construction or a reset.
        int64_t lastStampNs() const { return has_previous_ ? previous_time_us_ * 1000 : 0; }

        // The box centre (px) of an image taken at stamp_ns, with the camera-to-world rotation at
        // that stamp. Boxes must arrive with increasing stamps; an invalid sample or rotation, a
        // stamp that does not increase, or a ray at the vertical pole throws std::invalid_argument
        // and leaves the state untouched (the callers reset).
        Sample update(double u, double v, int64_t stamp_ns, const tf2::Matrix3x3 &rotation)
        {
            const int64_t timestamp_us = stamp_ns / 1000;   // the trackers work in microseconds
            if (!std::isfinite(u) || !std::isfinite(v) || !validRotation(rotation))
                throw std::invalid_argument("Invalid target LOS sample or camera rotation");
            if (has_previous_ && timestamp_us <= previous_time_us_)
                throw std::invalid_argument("LOS timestamps must increase");
            const tf2::Vector3 ray(1.0, -(u - cx_) / fx_, -(v - cy_) / fy_);
            const double angles[2] = {losPitch(ray), losYaw(ray)};
            double next_rate[2] = {rate_[0], rate_[1]};
            if (has_previous_)
            {
                const double dt = (timestamp_us - previous_time_us_) * 1e-6;
                if (dt <= max_gap_)
                {
                    // The previous ray and its velocity, seen from the current camera frame
                    const tf2::Matrix3x3 relative = rotation.transpose() * previous_rotation_;
                    const tf2::Vector3 old_ray = relative * previous_ray_;
                    const tf2::Vector3 old_velocity = relative * rayVelocity(losPitch(previous_ray_), losYaw(previous_ray_), rate_);
                    const tf2::Vector3 transported = angularVelocity(old_ray.normalized(), old_velocity);
                    next_rate[0] = transported.y();
                    next_rate[1] = transported.z();
                    const double old_angles[2] = {losPitch(old_ray), losYaw(old_ray)};
                    const double alpha = rate_tau_ == 0 ? 1.0 : -std::expm1(-dt / rate_tau_);
                    for (int i = 0; i < 2; ++i) {
                        const double delta = std::atan2(std::sin(angles[i] - old_angles[i]),
                                                        std::cos(angles[i] - old_angles[i]));
                        next_rate[i] += alpha * (delta / dt - next_rate[i]);
                    }
                }
                else
                    next_rate[0] = next_rate[1] = 0.0;
            }
            previous_time_us_ = timestamp_us;
            previous_ray_ = ray;
            previous_rotation_ = rotation;
            rate_[0] = next_rate[0];
            rate_[1] = next_rate[1];
            has_previous_ = true;
            Sample out;
            out.pitch = angles[0]; out.yaw = angles[1];
            out.pitch_rate = rate_[0]; out.yaw_rate = rate_[1];
            return out;
        }

    private:
        static bool validRotation(const tf2::Matrix3x3 &rotation)
        {
            for (int row = 0; row < 3; ++row)
                for (int col = 0; col < 3; ++col)
                    if (!std::isfinite(rotation[row][col]))
                        return false;
            const tf2::Matrix3x3 product = rotation.transpose() * rotation;   // the identity for a rotation
            double worst = 0.0;
            for (int row = 0; row < 3; ++row)
                for (int col = 0; col < 3; ++col)
                    worst = std::max(worst, std::abs(product[row][col] - (row == col ? 1.0 : 0.0)));
            return worst <= 1e-5 && std::abs(rotation.determinant() - 1.0) <= 1e-5;
        }

        static double losPitch(const tf2::Vector3 &ray) { return std::atan2(-ray.z(), std::hypot(ray.x(), ray.y())); }
        static double losYaw(const tf2::Vector3 &ray) { return std::atan2(ray.y(), ray.x()); }

        // d(ray)/dt of a ray with the given angles and (pitch rate, yaw rate), in the frame the
        // ray is expressed in.
        static tf2::Vector3 rayVelocity(double pitch, double yaw, const double (&rate)[2])
        {
            const double cp = std::cos(pitch), sp = std::sin(pitch);
            const double cy = std::cos(yaw), sy = std::sin(yaw);
            return rate[0] * tf2::Vector3(-sp * cy, -sp * sy, -cp) +
                   rate[1] * tf2::Vector3(-cp * sy, cp * cy, 0);
        }

        // (pitch rate, yaw rate) = components [1], [2] of (unit_ray x velocity) / |ray|^2.
        static tf2::Vector3 angularVelocity(const tf2::Vector3 &ray, const tf2::Vector3 &velocity)
        {
            const double x = ray.x(), y = ray.y(), z = ray.z();
            const double dx = velocity.x(), dy = velocity.y(), dz = velocity.z();
            const double horizontal = std::hypot(x, y);
            if (horizontal < 1e-6)
                throw std::invalid_argument("LOS angular rates are undefined at the vertical pole");
            return tf2::Vector3(0.0,
                                (-horizontal * dz + z * (x * dx + y * dy) / horizontal) / ray.dot(ray),
                                (x * dy - y * dx) / (horizontal * horizontal));
        }

        double fx_, fy_, cx_, cy_;
        double rate_tau_, max_gap_;
        bool has_previous_ = false;
        int64_t previous_time_us_ = 0;
        tf2::Vector3 previous_ray_{0, 0, 0};
        tf2::Matrix3x3 previous_rotation_ = tf2::Matrix3x3::getIdentity();
        double rate_[2] = {0.0, 0.0};
    };
}
