#pragma once

#include <cstdint>
#include <cstddef>
#include <FS.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "ITelemetryProvider.h"

namespace stridecontrol {

#pragma pack(push, 1)
struct SeriesHeader {
    char magic[4];       ///< "SCS1"
    uint8_t version;     ///< Format version (1)
    uint8_t recordSize;  ///< Bytes per record (12)
    uint32_t count;      ///< Number of records following header
};

struct SeriesRecord {
    uint16_t speedCentiKmh;   ///< Runner-qualified speed in 0.01 km/h
    uint32_t distanceDeciM;   ///< Validated distance in 0.1 m
    uint8_t  heartRateBpm;    ///< Heart rate in bpm (0 = none)
    uint8_t  cadenceHalfSpm;  ///< Cadence in spm/2 (0 = none)
    int16_t  inclineDeciPct;  ///< Incline in 0.1 %
    uint8_t  stepIndex;       ///< Current workout step index
    uint8_t  flags;           ///< Bit 0 = pause (belt moving, runner off belt)
};
#pragma pack(pop)

static_assert(sizeof(SeriesHeader) == 10, "SeriesHeader must be 10 bytes");
static_assert(sizeof(SeriesRecord) == 12, "SeriesRecord must be 12 bytes");

/**
 * @brief 1 Hz workout telemetry recorder backed by a single PSRAM buffer (4 hours).
 *
 * Samples TelemetryReport on the same elapsed-time base as tablet history (state.rec),
 * freezes when the session ends, and persists to LittleFS only after POST /api/v1/history
 * has succeeded. Never writes to flash during active running.
 */
class SessionSeriesRecorder {
public:
    static constexpr uint32_t kMaxRecords = 4U * 3600U;  // 4 hours at 1 Hz (14,400 records = 172,800 B)
    static constexpr uint8_t  kFormatVersion = 1U;
    static constexpr uint8_t  kFlagPause = 0x01U;
    static constexpr uint32_t kDurationMatchToleranceSec = 5U;

    SessionSeriesRecorder() = default;
    ~SessionSeriesRecorder();

    SessionSeriesRecorder(const SessionSeriesRecorder&) = delete;
    SessionSeriesRecorder& operator=(const SessionSeriesRecorder&) = delete;

    /**
     * @brief Allocate the 4-hour PSRAM buffer once at startup.
     * If allocation fails, the recorder stays disabled without affecting other subsystems.
     */
    bool begin();

    /**
     * @brief Sample one telemetry snapshot (intended to be called periodically from Core 0/loop).
     * Never writes to flash and never blocks if a save is in progress.
     */
    void sample(const TelemetryReport& report);

    /**
     * @brief Persist the frozen buffer to /series_<userId>_<entryId>.bin via tmp+rename.
     * Writes only if not running, duration matches entryDurationSec within tolerance,
     * and the target file does not already exist.
     */
    bool saveIfMatching(fs::FS& fs, uint8_t userId, const char* entryId, uint32_t entryDurationSec);

    /**
     * @brief Remove /series_<userId>_<entryId>.bin if it exists.
     */
    static bool removeSeriesFile(fs::FS& fs, uint8_t userId, const char* entryId);

    /**
     * @brief Validate history entry id for safe LittleFS filename construction.
     */
    static bool isValidEntryId(const char* entryId);

    static bool buildSeriesPath(uint8_t userId, const char* entryId, char* outBuf, size_t outLen);
    static bool buildSeriesTmpPath(uint8_t userId, const char* entryId, char* outBuf, size_t outLen);

    bool isEnabled() const { return enabled_; }
    bool isRecording() const { return recording_; }
    uint32_t getRecordCount() const { return count_; }
    void reset();

private:
    void resetLocked();

    SeriesRecord* buffer_{nullptr};
    SemaphoreHandle_t mutex_{nullptr};
    bool enabled_{false};
    bool recording_{false};
    bool sawResetState_{true};
    uint32_t count_{0};
    uint32_t nextSampleMs_{0};
    uint32_t lastElapsedMs_{0};
};

} // namespace stridecontrol
