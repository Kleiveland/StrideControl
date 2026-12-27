#pragma once

#include <cstdint>

namespace stridecontrol {

struct InclineVerifierConfig {
    // Angular Error Thresholds [Degrees]
    float maxAllowedVerificationErrorDeg = 0.35f;
    ///< Classification: PHYSICALLY VALIDATED on T610 (2026-12-27)
    ///< Measured IMU relativeAngleDeg vs atan(pct/100):
    ///<   0.0%: -0.001 deg (err -0.001) | 5.0%: +3.084 vs 2.862 (err +0.221)
    ///<  10.0%: +5.923 vs 5.711 (err +0.212) | 14.4%: +8.408 vs 8.194 (err +0.214)
    ///< Linear to +-0.005 deg across 5.0-14.4%; 0.35 deg gives clean margin.

    float mismatchThresholdDeg = 0.90f;
    ///< Classification: PHYSICALLY VALIDATED on T610 (2026-12-27)
    ///< ~4x max observed error (0.22 deg) before confirming Mismatch

    // Target Tracking Tolerance [% Grade]
    float targetTrackingTolerancePct = 0.25f;
    ///< Classification: ALGORITHMIC DEFAULT, NOT PHYSICALLY VALIDATED
    ///< Allowable target-tracking discrepancy when stopped at target

    // Stability and Gating Durations [Milliseconds]
    uint32_t actuatorStationaryHoldMs = 1500U;
    ///< Classification: ALGORITHMIC DEFAULT, NOT PHYSICALLY VALIDATED
    ///< Duration incline motor must remain stationary before angle evaluation

    uint32_t imuStableHoldMs = 1000U;
    ///< Classification: ALGORITHMIC DEFAULT, NOT PHYSICALLY VALIDATED
    ///< Continuous duration ImuInterface must report ImuStability::Stable

    uint32_t divergencePersistenceMs = 2000U;
    ///< Classification: ALGORITHMIC DEFAULT, NOT PHYSICALLY VALIDATED
    ///< Continuous duration angular error must exceed threshold before Mismatch

    // Feature Flags
    bool enableImuVerification = true;
    ///< Classification: ARCHITECTURAL DECISION
    ///< Enables physical angle comparison; when false, target tracking remains active
};

} // namespace stridecontrol

