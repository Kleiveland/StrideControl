#include <Arduino.h>
#include <LittleFS.h>
#include <unity.h>
#include <cstring>
#include <vector>
#include <algorithm>
#include "SessionSeriesRecorder.h"

using namespace stridecontrol;

static constexpr uint8_t kTestUserId = 99U;

static void cleanupTestSeries(const char* entryId) {
    SessionSeriesRecorder::removeSeriesFile(LittleFS, kTestUserId, entryId);
    char tmpPath[80];
    if (SessionSeriesRecorder::buildSeriesTmpPath(kTestUserId, entryId, tmpPath, sizeof(tmpPath)) &&
        LittleFS.exists(tmpPath)) {
        LittleFS.remove(tmpPath);
    }
}

static TelemetryReport makeRunningReport(uint32_t elapsedMs,
                                         float actualSpeedKmh,
                                         float runnerSpeedKmh,
                                         double distKm,
                                         uint8_t hrBpm,
                                         bool hrValid,
                                         float cadSpm,
                                         bool cadValid,
                                         float inclinePct,
                                         uint8_t stepIndex,
                                         const char* presence) {
    TelemetryReport rep{};
    rep.sessionState = "Running";
    rep.totalElapsedTimeMs = elapsedMs;
    rep.actualSpeedKmh = actualSpeedKmh;
    rep.runnerSpeedKmh = runnerSpeedKmh;
    rep.totalValidatedDistanceKm = distKm;
    rep.heartRateBpm = hrBpm;
    rep.heartRateValid = hrValid;
    rep.runnerCadenceSpm = cadSpm;
    rep.runnerCadenceValid = cadValid;
    rep.actualInclinePct = inclinePct;
    rep.stepIndex = stepIndex;
    rep.runnerPresence = presence;
    return rep;
}

void test_simulated_session_writes_1hz_scs1_and_respects_pause_and_freeze() {
    const char* entryId = "sim-60s-test";
    cleanupTestSeries(entryId);

    SessionSeriesRecorder rec;
    TEST_ASSERT_TRUE(rec.begin());
    TEST_ASSERT_TRUE(rec.isEnabled());

    // Start from Idle -> Armed
    TelemetryReport idleRep{};
    idleRep.sessionState = "Idle";
    rec.sample(idleRep);
    idleRep.sessionState = "Armed";
    rec.sample(idleRep);

    double distKm = 0.0;
    // Simulate 60 s session polled every 200 ms (5 Hz)
    for (uint32_t ms = 0; ms < 60000U; ms += 200U) {
        if (ms == 20000U) {
            // Brief Suspended pause: elapsedTimeMs does not advance, buffer must NOT clear
            TelemetryReport susp{};
            susp.sessionState = "Suspended";
            susp.totalElapsedTimeMs = ms;
            rec.sample(susp);
            rec.sample(susp);
        }

        if (ms < 30000U) {
            distKm += (12.0 / 3600.0) * 0.2;
            rec.sample(makeRunningReport(ms, 12.0f, 12.0f, distKm, 150, true, 180.0f, true, 1.5f, 1, "ACTIVE"));
        } else if (ms < 40000U) {
            // Side rails pause: belt moving, runner off belt
            rec.sample(makeRunningReport(ms, 12.0f, 0.0f, distKm, 138, true, 0.0f, false, 1.5f, 1, "SIDE_RAILS"));
        } else {
            distKm += (15.0 / 3600.0) * 0.2;
            rec.sample(makeRunningReport(ms, 15.0f, 15.0f, distKm, 165, true, 186.0f, true, 2.0f, 2, "ACTIVE"));
        }
    }

    // Cannot save while still Running
    TEST_ASSERT_TRUE(rec.isRecording());
    TEST_ASSERT_FALSE(rec.saveIfMatching(LittleFS, kTestUserId, entryId, 60U));

    // Freeze on CompletionPending, then transition to Idle (buffer must remain savable)
    TelemetryReport doneRep{};
    doneRep.sessionState = "CompletionPending";
    doneRep.totalElapsedTimeMs = 60000U;
    rec.sample(doneRep);
    TEST_ASSERT_FALSE(rec.isRecording());

    idleRep.sessionState = "Idle";
    rec.sample(idleRep);

    // Count must equal duration (60 s +/- 2)
    const uint32_t count = rec.getRecordCount();
    TEST_ASSERT_UINT32_WITHIN(2U, 60U, count);

    // Duration mismatch must be rejected
    TEST_ASSERT_FALSE(rec.saveIfMatching(LittleFS, kTestUserId, entryId, 120U));

    // Matching duration saves file
    TEST_ASSERT_TRUE(rec.saveIfMatching(LittleFS, kTestUserId, entryId, 60U));

    // Must not overwrite existing file
    TEST_ASSERT_FALSE(rec.saveIfMatching(LittleFS, kTestUserId, entryId, 60U));

    // Verify binary file header and records
    char path[80];
    TEST_ASSERT_TRUE(SessionSeriesRecorder::buildSeriesPath(kTestUserId, entryId, path, sizeof(path)));
    TEST_ASSERT_TRUE(LittleFS.exists(path));

    File f = LittleFS.open(path, "r");
    TEST_ASSERT_TRUE(static_cast<bool>(f));
    TEST_ASSERT_EQUAL_UINT32(sizeof(SeriesHeader) + count * sizeof(SeriesRecord), f.size());

    SeriesHeader hdr{};
    TEST_ASSERT_EQUAL_UINT32(sizeof(hdr), f.read(reinterpret_cast<uint8_t*>(&hdr), sizeof(hdr)));
    TEST_ASSERT_EQUAL_MEMORY("SCS1", hdr.magic, 4);
    TEST_ASSERT_EQUAL_UINT8(1U, hdr.version);
    TEST_ASSERT_EQUAL_UINT8(12U, hdr.recordSize);
    TEST_ASSERT_EQUAL_UINT32(count, hdr.count);

    SeriesRecord r0{};
    TEST_ASSERT_EQUAL_UINT32(sizeof(r0), f.read(reinterpret_cast<uint8_t*>(&r0), sizeof(r0)));
    TEST_ASSERT_EQUAL_UINT16(1200U, r0.speedCentiKmh);
    TEST_ASSERT_EQUAL_UINT8(150U, r0.heartRateBpm);
    TEST_ASSERT_EQUAL_UINT8(90U, r0.cadenceHalfSpm);
    TEST_ASSERT_EQUAL_INT16(15, r0.inclineDeciPct);
    TEST_ASSERT_EQUAL_UINT8(1U, r0.stepIndex);
    TEST_ASSERT_EQUAL_UINT8(0U, r0.flags);

    // Seek to record 32 (inside side-rails pause 30..39 s)
    f.seek(sizeof(SeriesHeader) + 32U * sizeof(SeriesRecord));
    SeriesRecord rPause{};
    TEST_ASSERT_EQUAL_UINT32(sizeof(rPause), f.read(reinterpret_cast<uint8_t*>(&rPause), sizeof(rPause)));
    TEST_ASSERT_EQUAL_UINT16(0U, rPause.speedCentiKmh);
    TEST_ASSERT_EQUAL_UINT8(138U, rPause.heartRateBpm);
    TEST_ASSERT_EQUAL_UINT8(0U, rPause.cadenceHalfSpm);
    TEST_ASSERT_EQUAL_UINT8(SessionSeriesRecorder::kFlagPause, rPause.flags);

    // Seek to record 45 (resumed 15 km/h segment)
    f.seek(sizeof(SeriesHeader) + 45U * sizeof(SeriesRecord));
    SeriesRecord rResume{};
    TEST_ASSERT_EQUAL_UINT32(sizeof(rResume), f.read(reinterpret_cast<uint8_t*>(&rResume), sizeof(rResume)));
    TEST_ASSERT_EQUAL_UINT16(1500U, rResume.speedCentiKmh);
    TEST_ASSERT_EQUAL_UINT8(165U, rResume.heartRateBpm);
    TEST_ASSERT_EQUAL_UINT8(93U, rResume.cadenceHalfSpm);
    TEST_ASSERT_EQUAL_INT16(20, rResume.inclineDeciPct);
    TEST_ASSERT_EQUAL_UINT8(2U, rResume.stepIndex);
    TEST_ASSERT_EQUAL_UINT8(0U, rResume.flags);

    f.close();
    cleanupTestSeries(entryId);
}

void test_sixth_session_prunes_oldest_series() {
    const char* ids[6] = {"sim-1", "sim-2", "sim-3", "sim-4", "sim-5", "sim-6"};
    for (int i = 0; i < 6; ++i) cleanupTestSeries(ids[i]);

    SessionSeriesRecorder rec;
    TEST_ASSERT_TRUE(rec.begin());

    struct EntryRef {
        double startedAt;
        const char* id;
    };
    std::vector<EntryRef> kept;

    for (int s = 0; s < 6; ++s) {
        TelemetryReport idle{};
        idle.sessionState = "Idle";
        rec.sample(idle);

        for (uint32_t sec = 0; sec < 10U; ++sec) {
            rec.sample(makeRunningReport(sec * 1000U, 10.0f, 10.0f, sec * 0.003, 140, true, 170.0f, true, 0.0f, 0, "ACTIVE"));
        }
        TelemetryReport done{};
        done.sessionState = "Completed";
        done.totalElapsedTimeMs = 10000U;
        rec.sample(done);

        TEST_ASSERT_TRUE(rec.saveIfMatching(LittleFS, kTestUserId, ids[s], 10U));

        kept.push_back({static_cast<double>(1000 + s * 100), ids[s]});
        std::stable_sort(kept.begin(), kept.end(), [](const EntryRef& a, const EntryRef& b) {
            return a.startedAt > b.startedAt;
        });
        while (kept.size() > 5U) {
            const char* droppedId = kept.back().id;
            kept.pop_back();
            SessionSeriesRecorder::removeSeriesFile(LittleFS, kTestUserId, droppedId);
        }
    }

    char path[80];
    // Oldest (sim-1) must have been deleted when 6th session arrived
    TEST_ASSERT_TRUE(SessionSeriesRecorder::buildSeriesPath(kTestUserId, ids[0], path, sizeof(path)));
    TEST_ASSERT_FALSE(LittleFS.exists(path));

    // Newest 5 (sim-2..sim-6) must exist
    for (int i = 1; i < 6; ++i) {
        TEST_ASSERT_TRUE(SessionSeriesRecorder::buildSeriesPath(kTestUserId, ids[i], path, sizeof(path)));
        TEST_ASSERT_TRUE(LittleFS.exists(path));
    }

    for (int i = 0; i < 6; ++i) cleanupTestSeries(ids[i]);
}

void test_gap_of_3s_fills_skipped_seconds_with_zero_hr_and_cadence() {
    const char* entryId = "sim-gap-3s";
    cleanupTestSeries(entryId);

    SessionSeriesRecorder rec;
    TEST_ASSERT_TRUE(rec.begin());

    TelemetryReport idle{};
    idle.sessionState = "Idle";
    rec.sample(idle);

    // Seconds 0, 1, 2 at 12.0 km/h, HR 152, cadence 180 spm (90 half-spm), incline 1.0%, step 1
    rec.sample(makeRunningReport(0U, 12.0f, 12.0f, 0.000, 152, true, 180.0f, true, 1.0f, 1, "ACTIVE"));
    rec.sample(makeRunningReport(1000U, 12.0f, 12.0f, 0.0033, 152, true, 180.0f, true, 1.0f, 1, "ACTIVE"));
    rec.sample(makeRunningReport(2000U, 12.0f, 12.0f, 0.0067, 152, true, 180.0f, true, 1.0f, 1, "ACTIVE"));

    // 3-second gap: seconds 3, 4, 5 skipped; next sample arrives at second 6 (6000 ms)
    rec.sample(makeRunningReport(6000U, 14.0f, 14.0f, 0.0200, 160, true, 184.0f, true, 2.0f, 2, "ACTIVE"));
    rec.sample(makeRunningReport(7000U, 14.0f, 14.0f, 0.0239, 161, true, 184.0f, true, 2.0f, 2, "ACTIVE"));

    TelemetryReport done{};
    done.sessionState = "Completed";
    done.totalElapsedTimeMs = 8000U;
    rec.sample(done);

    // Post N must be second N -> 8 records (0..7)
    TEST_ASSERT_EQUAL_UINT32(8U, rec.getRecordCount());
    TEST_ASSERT_TRUE(rec.saveIfMatching(LittleFS, kTestUserId, entryId, 8U));

    char path[80];
    TEST_ASSERT_TRUE(SessionSeriesRecorder::buildSeriesPath(kTestUserId, entryId, path, sizeof(path)));
    File f = LittleFS.open(path, "r");
    TEST_ASSERT_TRUE(static_cast<bool>(f));

    SeriesHeader hdr{};
    TEST_ASSERT_EQUAL_UINT32(sizeof(hdr), f.read(reinterpret_cast<uint8_t*>(&hdr), sizeof(hdr)));
    TEST_ASSERT_EQUAL_UINT32(8U, hdr.count);

    SeriesRecord recs[8]{};
    TEST_ASSERT_EQUAL_UINT32(sizeof(recs), f.read(reinterpret_cast<uint8_t*>(recs), sizeof(recs)));
    f.close();

    // Second 2: real sample
    TEST_ASSERT_EQUAL_UINT16(1200U, recs[2].speedCentiKmh);
    TEST_ASSERT_EQUAL_UINT8(152U, recs[2].heartRateBpm);
    TEST_ASSERT_EQUAL_UINT8(90U, recs[2].cadenceHalfSpm);

    // Seconds 3, 4, 5: filled from second 2 with HR=0 and cadence=0
    for (int s = 3; s <= 5; ++s) {
        TEST_ASSERT_EQUAL_UINT16(1200U, recs[s].speedCentiKmh);
        TEST_ASSERT_EQUAL_UINT32(recs[2].distanceDeciM, recs[s].distanceDeciM);
        TEST_ASSERT_EQUAL_INT16(10, recs[s].inclineDeciPct);
        TEST_ASSERT_EQUAL_UINT8(1U, recs[s].stepIndex);
        TEST_ASSERT_EQUAL_UINT8(0U, recs[s].heartRateBpm);
        TEST_ASSERT_EQUAL_UINT8(0U, recs[s].cadenceHalfSpm);
    }

    // Second 6: real sample at index 6
    TEST_ASSERT_EQUAL_UINT16(1400U, recs[6].speedCentiKmh);
    TEST_ASSERT_EQUAL_UINT8(160U, recs[6].heartRateBpm);
    TEST_ASSERT_EQUAL_UINT8(92U, recs[6].cadenceHalfSpm);
    TEST_ASSERT_EQUAL_UINT8(2U, recs[6].stepIndex);

    cleanupTestSeries(entryId);
}

void setup() {
    delay(1500);
    LittleFS.begin(true);
    UNITY_BEGIN();
    RUN_TEST(test_simulated_session_writes_1hz_scs1_and_respects_pause_and_freeze);
    RUN_TEST(test_sixth_session_prunes_oldest_series);
    RUN_TEST(test_gap_of_3s_fills_skipped_seconds_with_zero_hr_and_cadence);
    UNITY_END();
}

void loop() {
    delay(100);
}
