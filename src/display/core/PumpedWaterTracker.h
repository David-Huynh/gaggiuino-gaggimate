#pragma once
#ifndef PUMPED_WATER_TRACKER_H
#define PUMPED_WATER_TRACKER_H

#include <cmath>

// Reset-safe, monotonic accumulator for controller-reported cumulative pumped
// water (mL). Protects TARGET_TYPE_PUMPED phases (such as [Utility] Descale's
// "300ml Steam Flush") from prematurely terminating if an in-flight pre-tare
// SensorData sample arrives after BrewProcess starts and before the controller
// processes comms.tare().
class PumpedWaterTracker {
  public:
    explicit PumpedWaterTracker(float initialSensorPumped = 0.0f) { reset(initialSensorPumped); }

    void reset(float initialSensorPumped = 0.0f) {
        prevSample_ = sanitize(initialSensorPumped);
        phasePumped_ = 0.0f;
        totalPumped_ = 0.0f;
    }

    void update(float sensorPumped) {
        if (!std::isfinite(sensorPumped) || sensorPumped < 0.0f) {
            return;
        }
        // Normal progression increments by (sensor - prev). If the controller
        // counter drops below prev (due to comms.tare() taking effect), treat
        // the new post-tare reading as the increment since zero.
        const float delta = (sensorPumped >= prevSample_) ? (sensorPumped - prevSample_) : sensorPumped;
        prevSample_ = sensorPumped;
        phasePumped_ += delta;
        totalPumped_ += delta;
    }

    void onPhaseChange() { phasePumped_ = 0.0f; }

    float phasePumped() const { return phasePumped_; }
    float totalPumped() const { return totalPumped_; }
    float lastSensorSample() const { return prevSample_; }

  private:
    static float sanitize(float value) { return (std::isfinite(value) && value >= 0.0f) ? value : 0.0f; }

    float prevSample_ = 0.0f;
    float phasePumped_ = 0.0f;
    float totalPumped_ = 0.0f;
};

#endif // PUMPED_WATER_TRACKER_H
