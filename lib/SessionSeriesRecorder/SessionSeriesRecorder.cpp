#include "SessionSeriesRecorder.h"

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace stridecontrol {

namespace {

uint16_t clampU16(double v) {
    if (!std::isfinite(v) || v <= 0.0) return 0U;
    if (v >= 65535.0) return 65535U;
    return static_cast<uint16_t>(std::lround(v));
}

uint32_t clampU32(double v) {
    if (!std::isfinite(v) || v <= 0.0) return 0U;
    if (v >= 4294967295.0) return 4294967295U;
    return static_cast<uint32_t>(std::llround(v));
}

int16_t clampI16(double v) {
    if (!std::isfinite(v)) return 0;
    if (v <= -32768.0) return -32768;
    if (v >= 32767.0) return 32767;
    return static_cast<int16_t>(std::lround(v));
}

uint8_t packCadenceHalfSpm(const TelemetryReport& report) {
    if (!report.runnerCadenceValid || !std::isfinite(report.runnerCadenceSpm) || report.runnerCadenceSpm <= 0.0f) {
        return 0U;
    }
    if (std::isfinite(report.runnerSpeedKmh) && report.runnerSpeedKmh < 0.5f) {
        return 0U;
    }
    const long half = std::lround(static_cast<double>(report.runnerCadenceSpm) * 0.5);
    if (half <= 0) return 0U;
    if (half > 255) return 255U;
    return static_cast<uint8_t>(half);
}

uint8_t packFlags(const TelemetryReport& report) {
    // Matches tablet.html state.rec: pause when belt is moving (>0.5 km/h) and runner is off-belt
    if (std::isfinite(report.actualSpeedKmh) && report.actualSpeedKmh > 0.5f &&
        report.runnerPresence != nullptr &&
        strcmp(report.runnerPresence, "ACTIVE") != 0 &&
        strcmp(report.runnerPresence, "UNKNOWN") != 0) {
        return SessionSeriesRecorder::kFlagPause;
    }
    return 0U;
}

} // namespace

SessionSeriesRecorder::~SessionSeriesRecorder() {
    if (buffer_ != nullptr) {
        heap_caps_free(buffer_);
        buffer_ = nullptr;
    }
    if (mutex_ != nullptr) {
        vSemaphoreDelete(mutex_);
        mutex_ = nullptr;
    }
    enabled_ = false;
}

bool SessionSeriesRecorder::begin() {
    if (enabled_) {
        return true;
    }
    if (mutex_ == nullptr) {
        mutex_ = xSemaphoreCreateMutex();
        if (mutex_ == nullptr) {
            Serial.println("[SeriesRecorder] Mutex creation failed; disabled.");
            return false;
        }
    }

    const size_t bytes = static_cast<size_t>(kMaxRecords) * sizeof(SeriesRecord);
    buffer_ = static_cast<SeriesRecord*>(heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (buffer_ == nullptr) {
        Serial.printf("[SeriesRecorder] PSRAM allocation failed (%u B); 1 Hz series logging disabled.\n",
                      static_cast<unsigned>(bytes));
        enabled_ = false;
        return false;
    }

    resetLocked();
    enabled_ = true;
    Serial.printf("[SeriesRecorder] Initialized in PSRAM (%u records, %u B).\n",
                  static_cast<unsigned>(kMaxRecords), static_cast<unsigned>(bytes));
    return true;
}

void SessionSeriesRecorder::resetLocked() {
    recording_ = false;
    sawResetState_ = true;
    count_ = 0;
    nextSampleMs_ = 0;
    lastElapsedMs_ = 0;
}

void SessionSeriesRecorder::reset() {
    if (!enabled_ || mutex_ == nullptr) return;
    if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(100)) == pdTRUE) {
        resetLocked();
        xSemaphoreGive(mutex_);
    }
}

void SessionSeriesRecorder::sample(const TelemetryReport& report) {
    if (!enabled_ || buffer_ == nullptr || mutex_ == nullptr) {
        return;
    }
    // Never block loop() if flash persistence is currently holding the mutex
    if (xSemaphoreTake(mutex_, 0) != pdTRUE) {
        return;
    }

    const char* st = (report.sessionState != nullptr) ? report.sessionState : "Idle";
    const bool isRunning = (strcmp(st, "Running") == 0);
    const bool isResetState = (strcmp(st, "Armed") == 0 || strcmp(st, "Idle") == 0);

    if (!isRunning) {
        if (recording_) {
            recording_ = false;
        }
        if (isResetState) {
            // Defer clearing buffer until the next session actually starts running,
            // so a late POST /api/v1/history after transitioning to Idle can still save it.
            sawResetState_ = true;
        }
        xSemaphoreGive(mutex_);
        return;
    }

    const uint32_t t = report.totalElapsedTimeMs;

    if (!recording_) {
        if (sawResetState_ || count_ == 0 || t < lastElapsedMs_) {
            count_ = 0;
            nextSampleMs_ = 0;
            lastElapsedMs_ = 0;
        }
        recording_ = true;
        sawResetState_ = false;
    } else if (t + 1000U < lastElapsedMs_) {
        // Elapsed time jumped backwards without seeing Armed/Idle: start fresh
        count_ = 0;
        nextSampleMs_ = 0;
        lastElapsedMs_ = 0;
    }

    if (t >= nextSampleMs_) {
        const uint32_t targetSec = t / 1000U;
        // Fill any skipped seconds so record N is always second N (previous record with HR=0, cadence=0)
        while (count_ < targetSec && count_ < kMaxRecords) {
            SeriesRecord fillRec{};
            if (count_ > 0) {
                fillRec = buffer_[count_ - 1U];
                fillRec.heartRateBpm = 0U;
                fillRec.cadenceHalfSpm = 0U;
            }
            buffer_[count_++] = fillRec;
        }
        if (count_ < kMaxRecords) {
            SeriesRecord rec{};
            rec.speedCentiKmh = clampU16(static_cast<double>(report.runnerSpeedKmh) * 100.0);
            rec.distanceDeciM = clampU32(report.totalValidatedDistanceKm * 10000.0);
            rec.heartRateBpm = report.heartRateValid ? report.heartRateBpm : 0U;
            rec.cadenceHalfSpm = packCadenceHalfSpm(report);
            rec.inclineDeciPct = clampI16(static_cast<double>(report.actualInclinePct) * 10.0);
            rec.stepIndex = report.stepIndex;
            rec.flags = packFlags(report);
            buffer_[count_++] = rec;
        }
        lastElapsedMs_ = t;
        nextSampleMs_ = (targetSec + 1U) * 1000U;
    }

    xSemaphoreGive(mutex_);
}

bool SessionSeriesRecorder::isValidEntryId(const char* entryId) {
    if (entryId == nullptr) return false;
    const size_t len = strlen(entryId);
    if (len == 0 || len > 48) return false;
    for (size_t i = 0; i < len; ++i) {
        const char c = entryId[i];
        const bool ok = (c >= '0' && c <= '9') ||
                        (c >= 'a' && c <= 'z') ||
                        (c >= 'A' && c <= 'Z') ||
                        c == '-' || c == '_';
        if (!ok) return false;
    }
    return true;
}

bool SessionSeriesRecorder::buildSeriesPath(uint8_t userId, const char* entryId, char* outBuf, size_t outLen) {
    if (!isValidEntryId(entryId) || outBuf == nullptr || outLen < 24) return false;
    const int n = snprintf(outBuf, outLen, "/series_%u_%s.bin", static_cast<unsigned>(userId), entryId);
    return n > 0 && static_cast<size_t>(n) < outLen;
}

bool SessionSeriesRecorder::buildSeriesTmpPath(uint8_t userId, const char* entryId, char* outBuf, size_t outLen) {
    if (!isValidEntryId(entryId) || outBuf == nullptr || outLen < 24) return false;
    const int n = snprintf(outBuf, outLen, "/series_%u_%s.tmp", static_cast<unsigned>(userId), entryId);
    return n > 0 && static_cast<size_t>(n) < outLen;
}

bool SessionSeriesRecorder::saveIfMatching(fs::FS& fs, uint8_t userId, const char* entryId, uint32_t entryDurationSec) {
    if (!enabled_ || buffer_ == nullptr || mutex_ == nullptr) {
        return false;
    }
    if (!isValidEntryId(entryId) || entryDurationSec == 0) {
        return false;
    }

    char finalPath[80];
    char tmpPath[80];
    if (!buildSeriesPath(userId, entryId, finalPath, sizeof(finalPath)) ||
        !buildSeriesTmpPath(userId, entryId, tmpPath, sizeof(tmpPath))) {
        return false;
    }

    if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(200)) != pdTRUE) {
        return false;
    }

    if (recording_ || count_ == 0) {
        xSemaphoreGive(mutex_);
        return false;
    }

    const int32_t diffSec = static_cast<int32_t>(count_) - static_cast<int32_t>(entryDurationSec);
    if (diffSec < -static_cast<int32_t>(kDurationMatchToleranceSec) ||
        diffSec > static_cast<int32_t>(kDurationMatchToleranceSec)) {
        Serial.printf("[SeriesRecorder] Duration mismatch for %s: recorded=%u s, entry=%u s; skipping.\n",
                      entryId, static_cast<unsigned>(count_), static_cast<unsigned>(entryDurationSec));
        xSemaphoreGive(mutex_);
        return false;
    }

    // Never overwrite an existing series file
    if (fs.exists(finalPath)) {
        xSemaphoreGive(mutex_);
        return false;
    }

    File tmp = fs.open(tmpPath, "w");
    if (!tmp) {
        Serial.printf("[SeriesRecorder] Failed to open %s for writing.\n", tmpPath);
        xSemaphoreGive(mutex_);
        return false;
    }

    SeriesHeader hdr{};
    hdr.magic[0] = 'S';
    hdr.magic[1] = 'C';
    hdr.magic[2] = 'S';
    hdr.magic[3] = '1';
    hdr.version = kFormatVersion;
    hdr.recordSize = static_cast<uint8_t>(sizeof(SeriesRecord));
    hdr.count = count_;

    bool ok = (tmp.write(reinterpret_cast<const uint8_t*>(&hdr), sizeof(hdr)) == sizeof(hdr));
    if (ok) {
        constexpr uint32_t kChunkRecords = 256U;
        uint32_t offset = 0;
        while (offset < count_) {
            const uint32_t n = (count_ - offset > kChunkRecords) ? kChunkRecords : (count_ - offset);
            const size_t chunkBytes = static_cast<size_t>(n) * sizeof(SeriesRecord);
            const size_t written = tmp.write(reinterpret_cast<const uint8_t*>(&buffer_[offset]), chunkBytes);
            if (written != chunkBytes) {
                ok = false;
                break;
            }
            offset += n;
        }
    }

    tmp.flush();
    tmp.close();

    if (!ok) {
        fs.remove(tmpPath);
        Serial.printf("[SeriesRecorder] Write failed for %s.\n", tmpPath);
        xSemaphoreGive(mutex_);
        return false;
    }

    if (!fs.rename(tmpPath, finalPath)) {
        fs.remove(tmpPath);
        Serial.printf("[SeriesRecorder] Rename failed: %s -> %s.\n", tmpPath, finalPath);
        xSemaphoreGive(mutex_);
        return false;
    }

    Serial.printf("[SeriesRecorder] Saved %s (%u records, %u B).\n",
                  finalPath,
                  static_cast<unsigned>(count_),
                  static_cast<unsigned>(sizeof(SeriesHeader) + count_ * sizeof(SeriesRecord)));
    xSemaphoreGive(mutex_);
    return true;
}

bool SessionSeriesRecorder::removeSeriesFile(fs::FS& fs, uint8_t userId, const char* entryId) {
    char path[80];
    if (!buildSeriesPath(userId, entryId, path, sizeof(path))) {
        return false;
    }
    if (!fs.exists(path)) {
        return false;
    }
    return fs.remove(path);
}

} // namespace stridecontrol
