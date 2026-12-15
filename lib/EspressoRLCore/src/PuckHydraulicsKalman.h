#ifndef ESPRESSORL_CORE_PUCK_HYDRAULICS_KALMAN_H
#define ESPRESSORL_CORE_PUCK_HYDRAULICS_KALMAN_H

#include "PreferenceH3Encoder.h"

#include <array>
#include <cstddef>
#include <set>

namespace EspressoRL {

constexpr double PUCK_LOG_G0_DEFAULT = -0.25;
constexpr double PUCK_LOG_G0_MIN = -2.2;
constexpr double PUCK_LOG_G0_MAX = 2.6;
constexpr double PUMP_TO_BEV_LOG_OFFSET = 0.11;

constexpr double KALMAN_DEFAULT_SLOPE_PER_UM = 0.014;
constexpr double KALMAN_DEFAULT_BETA_G_MEAN = 0.08;
constexpr double KALMAN_DEFAULT_BETA_G_STD = 0.08;
constexpr double KALMAN_DEFAULT_BETA_G_MIN = 0.003;
constexpr double KALMAN_DEFAULT_BETA_G_MAX = 4.00;
constexpr double KALMAN_DEFAULT_BETA_D_MEAN = 0.075;
constexpr double KALMAN_DEFAULT_BETA_D_STD = 0.035;
constexpr double KALMAN_DEFAULT_BETA_D_MIN = 0.005;
constexpr double KALMAN_DEFAULT_BETA_D_MAX = 0.25;
constexpr double KALMAN_DEFAULT_THETA0_MEAN = PUCK_LOG_G0_DEFAULT;
constexpr double KALMAN_DEFAULT_THETA0_STD = 0.90;
constexpr double KALMAN_DEFAULT_OBS_NOISE_STD = 0.14;
constexpr double KALMAN_DEFAULT_DRIFT_VAR_PER_DAY = 0.0064;
constexpr double KALMAN_DEFAULT_MAX_DT_DAYS = 60.0;
constexpr double KALMAN_DEFAULT_HUBER_Z = 2.25;
constexpr double KALMAN_DEFAULT_SHIFT_CONFIRM_Z = 2.0;

/// Compute canonical Darcy-Forchheimer `log(G_0)` under `phi(P) = P / sqrt(P + 1.0)`
/// (matches Python `compute_darcy_forchheimer_log_g0` and `hydraulic_world_model.py`).
bool computeDarcyForchheimerLogG0(const RewardTrajectorySample *samples, std::size_t count, double &outLogG0);

struct GrinderHydraulicsPrior {
    double betaGMean = KALMAN_DEFAULT_BETA_G_MEAN;
    double betaGStd = KALMAN_DEFAULT_BETA_G_STD;
    double betaDMean = KALMAN_DEFAULT_BETA_D_MEAN;
    double betaDStd = KALMAN_DEFAULT_BETA_D_STD;
    double betaGMin = KALMAN_DEFAULT_BETA_G_MIN;
    double betaGMax = KALMAN_DEFAULT_BETA_G_MAX;
    double betaDMin = KALMAN_DEFAULT_BETA_D_MIN;
    double betaDMax = KALMAN_DEFAULT_BETA_D_MAX;

    static GrinderHydraulicsPrior fromMicronsPerStep(double micronsPerStep);
};

struct KalmanHydraulicsConfig {
    double obsNoiseStd = KALMAN_DEFAULT_OBS_NOISE_STD;
    double driftVarPerDay = KALMAN_DEFAULT_DRIFT_VAR_PER_DAY;
    double maxDtDays = KALMAN_DEFAULT_MAX_DT_DAYS;
    double huberZThreshold = KALMAN_DEFAULT_HUBER_Z;
    double consecutiveShiftConfirmZ = KALMAN_DEFAULT_SHIFT_CONFIRM_Z;
    double theta0PriorMean = KALMAN_DEFAULT_THETA0_MEAN;
    double theta0PriorStd = KALMAN_DEFAULT_THETA0_STD;
    double referenceDoseG = 18.0;
};

struct HydraulicsObservation {
    double grindStep = 0.0;
    double doseG = 18.0;
    double observedLogG0 = PUCK_LOG_G0_DEFAULT;
    double timestampS = 0.0;
    double obsNoiseStd = 0.0; // <= 0 uses config.obsNoiseStd
};

struct HydraulicsUpdateDiagnostics {
    double predictedLogG0 = PUCK_LOG_G0_DEFAULT;
    double observedLogG0 = PUCK_LOG_G0_DEFAULT;
    double innovation = 0.0;
    double innovationStd = KALMAN_DEFAULT_OBS_NOISE_STD;
    double zScore = 0.0;
    double huberWeight = 1.0;
    bool isPrepOutlier = false;
    double dtDays = 0.0;
    double posteriorTheta0 = PUCK_LOG_G0_DEFAULT;
    double posteriorBetaG = KALMAN_DEFAULT_BETA_G_MEAN;
    double posteriorBetaD = KALMAN_DEFAULT_BETA_D_MEAN;
};

struct HydraulicsPrediction {
    double meanLogG0 = PUCK_LOG_G0_DEFAULT;
    double epistemicStd = KALMAN_DEFAULT_THETA0_STD;
    double totalStd = KALMAN_DEFAULT_THETA0_STD;
};

/// 3-state Time-Aware Robust Kalman Filter for `log(G_0) = theta_0(t) + beta_g * c - beta_d * d_rel`.
/// Pure-STL C++17 (zero Arduino/ESP-IDF dependencies); bit-exact parity with Python `PuckHydraulicsKalmanFilter`.
class PuckHydraulicsKalmanFilter {
  public:
    PuckHydraulicsKalmanFilter(bool higherIsCoarser = true,
                               const GrinderHydraulicsPrior &grinderPrior = GrinderHydraulicsPrior{},
                               const KalmanHydraulicsConfig &config = KalmanHydraulicsConfig{},
                               bool hasRefGrind = false, double referenceGrindStep = 0.0);

    bool update(const HydraulicsObservation &obs, HydraulicsUpdateDiagnostics &outDiag);

    HydraulicsPrediction predict(double grindStep, double doseG, bool hasTimestamp = false,
                                 double timestampS = 0.0) const;

    double solveGrindForTargetLogG0(double targetLogG0, double doseG, double anchorGrindStep, double minGrindStep,
                                    double maxGrindStep, double maxStepChange = -1.0) const;

    GrinderHydraulicsPrior exportGrinderPrior(double minStdFloor = 0.015) const;

    std::size_t observationCount() const { return observationCount_; }
    bool slopeCalibrated() const { return distinctGrinds_.size() >= 2u; }
    double theta0() const { return x_[0]; }
    double betaG() const { return x_[1]; }
    double betaD() const { return x_[2]; }

  private:
    double coarseness(double grindStep) const { return higherIsCoarser_ ? grindStep : -grindStep; }
    double grindFromCoarseness(double c) const { return higherIsCoarser_ ? c : -c; }
    std::array<double, 3> designVector(double grindStep, double doseG) const;
    void propagateCov(bool hasTimestamp, double timestampS, std::array<std::array<double, 3>, 3> &outP,
                      double &outDtDays) const;

    bool higherIsCoarser_ = true;
    GrinderHydraulicsPrior grinderPrior_{};
    KalmanHydraulicsConfig config_{};
    bool hasRefCoarseness_ = false;
    double refCoarseness_ = 0.0;
    std::array<double, 3> x_{};
    std::array<std::array<double, 3>, 3> P_{};
    bool hasLastTimestamp_ = false;
    double lastTimestampS_ = 0.0;
    std::size_t observationCount_ = 0u;
    std::set<long long> distinctGrinds_;
    int lastOutlierSign_ = 0;
};

} // namespace EspressoRL

#endif // ESPRESSORL_CORE_PUCK_HYDRAULICS_KALMAN_H
