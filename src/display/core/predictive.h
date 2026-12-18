#ifndef PREDICTIVE_H
#define PREDICTIVE_H

#include <Arduino.h>
#include <cmath>
#include <deque>

class VolumetricRateCalculator {
  public:
    explicit VolumetricRateCalculator(double window_duration) : windowDuration(window_duration) {}

    void addMeasurement(double volume) { addMeasurementAt(volume, millis()); }

    void addMeasurementAt(double volume, unsigned long now) {
        if (!std::isfinite(volume) || windowDuration <= 0.0) {
            return;
        }
        measurements.emplace_back(volume);
        measurementTimes.emplace_back(now);

        // Unsigned subtraction is wrap-safe across the ~49d millis() rollover.
        while (!measurementTimes.empty() && static_cast<double>(now - measurementTimes.front()) >= windowDuration) {
            measurements.pop_front();
            measurementTimes.pop_front();
        }
    }

    double getRate(unsigned long time = 0) const {
        if (time == 0) {
            time = millis();
        }
        // Perform a linear fit through the last windowDuration (ms) of time & weight data and return slope (g/ms).
        if (measurements.size() < 2)
            return 0.0;

        size_t i = measurementTimes.size();
        // Walk backward over in-window entries; stop at the first out-of-window one.
        while (i > 0 && static_cast<double>(time - measurementTimes[i - 1]) < windowDuration) {
            i--;
        }
        // i is the index of the first entry after the cutoff.
        const size_t count = measurements.size() - i;
        if (count < 2)
            return 0.0;

        // Shift timestamps relative to the first in-window sample so linear regression is wrap-safe across millis() rollover.
        const unsigned long t0 = measurementTimes[i];
        double v_mean = 0.0;
        double t_mean = 0.0;
        for (size_t j = i; j < measurements.size(); j++) {
            v_mean += measurements[j];
            t_mean += static_cast<double>(measurementTimes[j] - t0);
        }
        v_mean /= static_cast<double>(count);
        t_mean /= static_cast<double>(count);

        double tdev2 = 0.0;
        double tdev_vdev = 0.0;
        for (size_t j = i; j < measurements.size(); j++) {
            const double dt = static_cast<double>(measurementTimes[j] - t0) - t_mean;
            tdev_vdev += dt * (measurements[j] - v_mean);
            tdev2 += dt * dt;
        }

        if (tdev2 < 1e-10) {
            return 0.0;
        }

        const double volumePerMilliSecond = tdev_vdev / tdev2;
        return (std::isfinite(volumePerMilliSecond) && volumePerMilliSecond > 0.0) ? volumePerMilliSecond : 0.0;
    }

    double getOvershootAdjustMillis(double expectedVolume, double actualVolume) {
        if (measurementTimes.size() < 2 || !std::isfinite(expectedVolume) || !std::isfinite(actualVolume)) {
            return 0.0;
        }

        const double overshoot = actualVolume - expectedVolume;
        const double rate = getRate(measurementTimes.back());

        if (rate < 1e-10) {
            ESP_LOGW("VolumetricRateCalculator", "Invalid rate: %f", rate);
            return 0.0;
        }

        const double adjust = overshoot / rate;

        if (!std::isfinite(adjust)) {
            ESP_LOGW("VolumetricRateCalculator", "Invalid adjust: %f", adjust);
            return 0.0;
        }

        return adjust;
    }

  private:
    std::deque<double> measurements;
    std::deque<unsigned long> measurementTimes;
    const double windowDuration;
};

#endif
