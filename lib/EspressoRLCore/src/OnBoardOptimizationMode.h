#ifndef ONBOARD_OPTIMIZATION_MODE_H
#define ONBOARD_OPTIMIZATION_MODE_H

#include <cstdint>
#include <string>

namespace OnBoardOpt {

/// On-board outer-loop optimization mode on ESP32-S3:
/// - NeubayRL2D: 2D `[grind, dose]` Stackelberg Prior-Mean BO (target yield always locked to profile/anchor).
/// - StaticProfile3D: Legacy persisted byte value (1) retained only for zero-trust LittleFS backward compatibility;
///   always maps to 2D `[grind, dose]` at runtime (3D yield search removed).
enum class ControlMode : std::uint8_t {
    NeubayRL2D = 0,
    StaticProfile3D = 1,
};

inline const char *controlModeKey(ControlMode) { return "neubay_rl_2d"; }

inline bool parseControlModeKey(const std::string &key, ControlMode &outMode) {
    if (key == "neubay_rl_2d" || key == "neubay_rl" || key == "stackelberg_2d" || key == "static_profile_3d" ||
        key == "static_profile" || key == "recipe_only") {
        outMode = ControlMode::NeubayRL2D;
        return true;
    }
    return false;
}

inline ControlMode controlModeFromByte(std::uint8_t) { return ControlMode::NeubayRL2D; }

/// 3D yield search has been removed: outer-loop BO ALWAYS operates in 2D `[grind, dose]` and locks target yield.
inline bool modeLocksYieldToActor(ControlMode) { return true; }

/// Outer-loop optimization is always 2D `[grind, dose]` regardless of Live Assist state.
inline ControlMode deriveEffectiveControlMode(bool, bool) { return ControlMode::NeubayRL2D; }

} // namespace OnBoardOpt

#endif // ONBOARD_OPTIMIZATION_MODE_H
