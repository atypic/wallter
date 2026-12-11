#pragma once

namespace wallter::travel_limit {

constexpr int kMinTargetDeg = 30;
constexpr float kStopAngleDeg = 27.0f;
constexpr float kMaxPlausibleDeg = 90.0f;

inline bool allows_motion(float sensor_deg, float calibrated_deg) {
    return sensor_deg > kStopAngleDeg && sensor_deg <= kMaxPlausibleDeg &&
           calibrated_deg > kStopAngleDeg && calibrated_deg <= kMaxPlausibleDeg;
}

} // namespace wallter::travel_limit
