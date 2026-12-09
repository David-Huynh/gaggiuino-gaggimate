#ifndef ONBOARD_OPTIMIZATION_MODE_H
#define ONBOARD_OPTIMIZATION_MODE_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace OnBoardOpt {

/// On-board CPBO outer-loop control modes on ESP32-S3:
/// - NeubayRL2D:      2D [grind, dose] CPBO while closed-loop 4 Hz NEUBAY RL Actor owns pressure, flow, and yield-stop.
/// - StaticProfile3D: 3D [grind, dose, yield] CPBO fallback for static espresso profiles (mandatory BO fallback).
enum class ControlMode : std::uint8_t {
    NeubayRL2D = 0,
    StaticProfile3D = 1,
};

inline const char *controlModeKey(ControlMode mode) {
    switch (mode) {
    case ControlMode::StaticProfile3D:
        return "static_profile_3d";
    case ControlMode::NeubayRL2D:
    default:
        return "neubay_rl_2d";
    }
}

inline bool parseControlModeKey(const std::string &key, ControlMode &outMode) {
    if (key == "neubay_rl_2d" || key == "neubay_rl") {
        outMode = ControlMode::NeubayRL2D;
        return true;
    }
    if (key == "static_profile_3d" || key == "static_profile" || key == "recipe_only") {
        outMode = ControlMode::StaticProfile3D;
        return true;
    }
    return false;
}

inline ControlMode controlModeFromByte(std::uint8_t raw) {
    if (raw == static_cast<std::uint8_t>(ControlMode::StaticProfile3D)) {
        return ControlMode::StaticProfile3D;
    }
    return ControlMode::NeubayRL2D;
}

inline std::size_t rawDimForMode(ControlMode) { return 3u; }

inline bool modeLocksYieldToActor(ControlMode mode) { return mode == ControlMode::NeubayRL2D; }

/// Automatic on-board CPBO dimensionality derived from Live Assist state and verified model availability:
/// - Live Assist ON with verified Actor+H3 models -> NeubayRL2D (2D [grind, dose]; Actor owns curve & yield stop).
/// - Live Assist OFF or models unavailable        -> StaticProfile3D (3D [grind, dose, yield] BO fallback).
inline ControlMode deriveEffectiveControlMode(bool modelsLoaded, bool shadowModeOnly) {
    return (modelsLoaded && !shadowModeOnly) ? ControlMode::NeubayRL2D : ControlMode::StaticProfile3D;
}

/// Deterministic candidate generator for on-board CPBO:
/// - NeubayRL2D:      8x8 = 64-point 2D [grind, dose] grid with yield locked to anchorNorm[2].
/// - StaticProfile3D: 4x4x4 = 64-point 3D [grind, dose, yield] grid.
/// Candidate 0 is always the anchor point so MES evaluates all proposals against index 0.
inline bool generateTrustRegionCandidates(ControlMode mode, const std::vector<double> &anchorNorm,
                                          const std::vector<double> &lo, const std::vector<double> &hi,
                                          std::vector<std::array<double, 3>> &outCandidates) {
    outCandidates.clear();
    if (anchorNorm.size() < 3u || lo.size() < 3u || hi.size() < 3u) {
        return false;
    }
    std::array<double, 3> anc{0.5, 0.5, 0.5};
    for (std::size_t d = 0; d < 3u; ++d) {
        if (!std::isfinite(anchorNorm[d]) || !std::isfinite(lo[d]) || !std::isfinite(hi[d]) || hi[d] < lo[d]) {
            return false;
        }
        anc[d] = std::clamp(anchorNorm[d], 0.0, 1.0);
    }

    outCandidates.reserve(65u);
    outCandidates.push_back(anc); // Index 0 = incumbent anchor

    if (modeLocksYieldToActor(mode)) {
        const double lockedY = anc[2];
        for (int i0 = 0; i0 < 8; ++i0) {
            for (int i1 = 0; i1 < 8; ++i1) {
                std::array<double, 3> c{0.5, 0.5, lockedY};
                c[0] = std::clamp(lo[0] + (static_cast<double>(i0) + 0.5) * 0.125 * (hi[0] - lo[0]), 0.0, 1.0);
                c[1] = std::clamp(lo[1] + (static_cast<double>(i1) + 0.5) * 0.125 * (hi[1] - lo[1]), 0.0, 1.0);
                outCandidates.push_back(c);
            }
        }
        return true;
    }

    for (int i0 = 0; i0 < 4; ++i0) {
        for (int i1 = 0; i1 < 4; ++i1) {
            for (int i2 = 0; i2 < 4; ++i2) {
                std::array<double, 3> c{0.5, 0.5, 0.5};
                c[0] = std::clamp(lo[0] + (static_cast<double>(i0) + 0.5) * 0.25 * (hi[0] - lo[0]), 0.0, 1.0);
                c[1] = std::clamp(lo[1] + (static_cast<double>(i1) + 0.5) * 0.25 * (hi[1] - lo[1]), 0.0, 1.0);
                c[2] = std::clamp(lo[2] + (static_cast<double>(i2) + 0.5) * 0.25 * (hi[2] - lo[2]), 0.0, 1.0);
                outCandidates.push_back(c);
            }
        }
    }
    return true;
}

} // namespace OnBoardOpt

#endif // ONBOARD_OPTIMIZATION_MODE_H
