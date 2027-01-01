#include "OtaManager.h"
#include "FwBuildInfo.h"

#include <Arduino.h>
#include <Preferences.h>
#include <Update.h>
#include <cstring>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_system.h>
#include "../CsafeInterface/CsafeTypes.h"
#include "../DiagnosticsLog/DiagnosticsLog.h"
#include "secrets.h"

// Fixed-offset board target descriptor placed immediately after esp_app_desc_t (offset 0x120 in firmware.bin).
// Kept by linker via -Wl,-u,kStrideControlOtaDesc in platformio.ini.
extern "C" const stridecontrol::StrideControlOtaDesc
    __attribute__((section(".rodata_custom_desc"), used, aligned(4)))
    kStrideControlOtaDesc = {
        stridecontrol::kOtaDescMagic,
        stridecontrol::kOtaDescVersion,
        0u,
#if defined(STRIDECONTROL_TESTBENCH)
        "xiao-s3-testbench"
#else
        "devkitc1-t610"
#endif
    };

// Override Arduino-ESP32 weak hook so newly booted OTA images remain in ESP_OTA_IMG_PENDING_VERIFY
// until OtaManager's health gate explicitly confirms them in loop().
extern "C" bool verifyRollbackLater() {
    return true;
}

namespace stridecontrol {

static constexpr const char* kOtaNvsNamespace = "sc_ota";
static constexpr const char* kOtaPlaceholderToken = "CHANGE_ME_OTA_TOKEN";
static constexpr size_t kMinHeaderBytesRequired = kOtaDescFileOffset + sizeof(StrideControlOtaDesc); // 0x148 (328 B)
static constexpr size_t kMaxWriteSliceBytes = 4096;

static const char* otaImgStateName(esp_ota_img_states_t st) {
    switch (st) {
        case ESP_OTA_IMG_NEW:            return "NEW";
        case ESP_OTA_IMG_PENDING_VERIFY: return "PENDING_VERIFY";
        case ESP_OTA_IMG_VALID:          return "VALID";
        case ESP_OTA_IMG_INVALID:        return "INVALID";
        case ESP_OTA_IMG_ABORTED:        return "ABORTED";
        default:                         return "UNDEFINED";
    }
}

OtaManager& OtaManager::instance() {
    static OtaManager inst;
    return inst;
}

OtaManager::OtaManager() {
    otaMutex_ = xSemaphoreCreateMutex();
}

void OtaManager::hangGuardTimerCallback(void* arg) {
    (void)arg;
    // Strict constraint: NO NVS writes, NO logging in hang-guard timer callback — restart only.
    esp_restart();
}

void OtaManager::beginBootGuard() {
    loadNvsStatus();

    const esp_partition_t* running = esp_ota_get_running_partition();
    esp_ota_img_states_t imgState = ESP_OTA_IMG_UNDEFINED;
    if (running != nullptr) {
        portENTER_CRITICAL(&statusMux_);
        strncpy(runningPartition_, running->label, sizeof(runningPartition_) - 1);
        runningPartition_[sizeof(runningPartition_) - 1] = '\0';
        portEXIT_CRITICAL(&statusMux_);

        if (esp_ota_get_state_partition(running, &imgState) == ESP_OK) {
            portENTER_CRITICAL(&statusMux_);
            imgStateStr_ = otaImgStateName(imgState);
            portEXIT_CRITICAL(&statusMux_);
        }
    }

    if (imgState == ESP_OTA_IMG_PENDING_VERIFY) {
        pendingVerify_ = true;
        bootGuardStartMs_ = millis();
        healthStableSinceMs_ = 0;

        esp_timer_create_args_t timerArgs{};
        timerArgs.callback = &OtaManager::hangGuardTimerCallback;
        timerArgs.arg = nullptr;
        timerArgs.dispatch_method = ESP_TIMER_TASK;
        timerArgs.name = "ota_hang_guard";
        if (esp_timer_create(&timerArgs, &hangGuardTimer_) == ESP_OK && hangGuardTimer_ != nullptr) {
            esp_timer_start_once(hangGuardTimer_, kHangGuardTimeoutUs);
        }
        Serial.printf("[OTA] Booted in PENDING_VERIFY on %s — 120s hang guard armed\n",
                      running ? running->label : "unknown");
    } else {
        Serial.printf("[OTA] Running partition=%s state=%s target=%s\n",
                      running ? running->label : "unknown",
                      otaImgStateName(imgState),
                      kOtaTargetId);
    }
}

void OtaManager::setEligibilityProvider(EligibilityProvider provider) {
    eligibilityProvider_ = std::move(provider);
}

void OtaManager::setBlePauseCallback(BlePauseCallback cb) {
    blePauseCb_ = std::move(cb);
}

void OtaManager::loadNvsStatus() {
    Preferences prefs;
    if (prefs.begin(kOtaNvsNamespace, true)) {
        String res = prefs.getString("last_res", "none");
        String err = prefs.getString("last_err", "");
        uint32_t mw = prefs.getUInt("max_w_ms", 0);
        uint32_t mh = prefs.getUInt("min_heap", 0);
        prefs.end();

        portENTER_CRITICAL(&statusMux_);
        strncpy(lastResult_, res.c_str(), sizeof(lastResult_) - 1);
        lastResult_[sizeof(lastResult_) - 1] = '\0';
        strncpy(lastError_, err.c_str(), sizeof(lastError_) - 1);
        lastError_[sizeof(lastError_) - 1] = '\0';
        persistedMaxWriteMs_ = mw;
        persistedMinHeap_ = mh;
        portEXIT_CRITICAL(&statusMux_);
    }
}

void OtaManager::saveNvsStatus(const char* result, const char* error, uint32_t maxWriteMs, uint32_t minHeap) {
    Preferences prefs;
    if (prefs.begin(kOtaNvsNamespace, false)) {
        prefs.putString("last_res", result ? result : "none");
        prefs.putString("last_err", error ? error : "");
        if (maxWriteMs > 0) {
            prefs.putUInt("max_w_ms", maxWriteMs);
        }
        if (minHeap > 0 && minHeap < UINT32_MAX) {
            prefs.putUInt("min_heap", minHeap);
        }
        prefs.end();
    }

    portENTER_CRITICAL(&statusMux_);
    strncpy(lastResult_, result ? result : "none", sizeof(lastResult_) - 1);
    lastResult_[sizeof(lastResult_) - 1] = '\0';
    strncpy(lastError_, error ? error : "", sizeof(lastError_) - 1);
    lastError_[sizeof(lastError_) - 1] = '\0';
    if (maxWriteMs > 0) persistedMaxWriteMs_ = maxWriteMs;
    if (minHeap > 0 && minHeap < UINT32_MAX) persistedMinHeap_ = minHeap;
    portEXIT_CRITICAL(&statusMux_);
}

bool OtaManager::evaluateEligibility(const OtaEligibilityInput& in, const char** denyReason) {
    auto reject = [denyReason](const char* reason) -> bool {
        if (denyReason) *denyReason = reason;
        return false;
    };

    // Hard safety rejects (always)
    if (in.speedKmh >= 0.2f || in.beltMoving) {
        return reject("belt_moving");
    }
    if (in.speedValid && in.hasSpeedPulses && in.lastSpeedPulseAgeMs < 3000u) {
        return reject("recent_speed_pulse");
    }
    if (in.inclineMoving) {
        return reject("incline_moving");
    }
    if (in.controllerBusy) {
        return reject("controller_busy");
    }
    if (in.sessionActive) {
        return reject("session_active");
    }
    if (in.commissioningActive) {
        return reject("commissioning_active");
    }

    // CSAFE online vs. offline
    if (in.csafeOnline && in.csafeFresh) {
        const CsafeMachineState st = static_cast<CsafeMachineState>(in.csafeState);
        if (st != CsafeMachineState::Ready &&
            st != CsafeMachineState::Idle &&
            st != CsafeMachineState::Offline) {
            return reject("csafe_not_ready");
        }
    } else {
        // Console offline: require speed sensor to be valid & initialized (stationary verified above)
        if (!in.speedValid) {
            return reject("speed_sensor_invalid");
        }
    }

    if (denyReason) *denyReason = "";
    return true;
}

bool OtaManager::otaAllowed(const char** denyReason) const {
    if (!eligibilityProvider_) {
        if (denyReason) *denyReason = "no_eligibility_provider";
        return false;
    }
    OtaEligibilityInput in{};
    if (!eligibilityProvider_(in)) {
        if (denyReason) *denyReason = "snapshot_unavailable";
        return false;
    }
    return evaluateEligibility(in, denyReason);
}

int OtaManager::validateToken(const char* suppliedToken) const {
    const char* configured = Secrets::OTA_TOKEN;
    if (configured == nullptr || configured[0] == '\0' || strcmp(configured, kOtaPlaceholderToken) == 0) {
        return 503;
    }
    if (suppliedToken == nullptr) {
        return 401;
    }
    const size_t cfgLen = strlen(configured);
    const size_t supLen = strlen(suppliedToken);
    uint8_t diff = (cfgLen == supLen) ? 0u : 1u;
    const size_t cmpLen = (cfgLen < supLen) ? cfgLen : supLen;
    for (size_t i = 0; i < cmpLen; ++i) {
        diff |= static_cast<uint8_t>(configured[i] ^ suppliedToken[i]);
    }
    return (diff == 0u) ? 200 : 401;
}

bool OtaManager::validateHeaderBufferLocked(const char** errCode, const char** errMsg) const {
    if (headerBufLen_ < kMinHeaderBytesRequired) {
        if (errCode) *errCode = "image_too_small";
        if (errMsg) *errMsg = "Firmware image smaller than descriptor offset";
        return false;
    }
    // 1. ESP32 image magic at offset 0x00
    if (headerBuf_[0] != 0xE9u) {
        if (errCode) *errCode = "invalid_esp_image";
        if (errMsg) *errMsg = "Missing 0xE9 ESP32 image magic";
        return false;
    }
    // 2. esp_app_desc_t magic (0xABCD5432 little-endian) at offset 0x20
    uint32_t appMagic = 0;
    memcpy(&appMagic, headerBuf_ + 0x20, sizeof(appMagic));
    if (appMagic != 0xABCD5432u) {
        if (errCode) *errCode = "invalid_app_desc";
        if (errMsg) *errMsg = "Missing esp_app_desc_t magic at 0x20";
        return false;
    }
    // 3. StrideControlOtaDesc at exact offset 0x120
    StrideControlOtaDesc desc{};
    memcpy(&desc, headerBuf_ + kOtaDescFileOffset, sizeof(desc));
    if (desc.magic != kOtaDescMagic || desc.version != kOtaDescVersion) {
        if (errCode) *errCode = "missing_target_desc";
        if (errMsg) *errMsg = "Missing or invalid StrideControl target descriptor at 0x120";
        return false;
    }
    // Ensure NUL-termination inside targetId[32]
    bool nulFound = false;
    for (size_t i = 0; i < sizeof(desc.targetId); ++i) {
        if (desc.targetId[i] == '\0') {
            nulFound = true;
            break;
        }
    }
    if (!nulFound || strcmp(desc.targetId, kOtaTargetId) != 0) {
        if (errCode) *errCode = "target_mismatch";
        if (errMsg) *errMsg = "Firmware target ID does not match this board";
        return false;
    }
    return true;
}

void OtaManager::abortLocked(const char* nvsResult, const char* nvsError) {
    if (updateStarted_) {
        Update.abort();
        updateStarted_ = false;
    }
    const uint32_t mw = maxWriteMs_;
    const uint32_t mh = (minHeapBytes_ == UINT32_MAX) ? 0 : minHeapBytes_;
    state_ = OtaState::Idle;
    activeOwner_ = nullptr;
    expectedTotalSize_ = 0;
    receivedBytes_ = 0;
    headerBufLen_ = 0;
    lastChunkMs_ = 0;
    otaInProgress_.store(false, std::memory_order_release);

    saveNvsStatus(nvsResult, nvsError, mw, mh);
    if (blePauseCb_) {
        blePauseCb_(false);
    }
    DiagnosticsLog::instance().addEntryf("[OTA] Aborted: %s (%s)", nvsResult ? nvsResult : "", nvsError ? nvsError : "");
}

OtaChunkResult OtaManager::handleChunk(void* requestOwner,
                                       const uint8_t* data,
                                       size_t len,
                                       size_t index,
                                       size_t total) {
    OtaChunkResult res{};
    if (otaMutex_ == nullptr || requestOwner == nullptr) {
        res.ok = false; res.httpStatus = 500; res.errorCode = "internal_error"; res.errorMessage = "OTA mutex missing";
        return res;
    }

    if (xSemaphoreTake(otaMutex_, pdMS_TO_TICKS(500)) != pdTRUE) {
        res.ok = false; res.httpStatus = 409; res.errorCode = "ota_busy"; res.errorMessage = "OTA lock busy";
        return res;
    }

    // First chunk: claim ownership and validate eligibility + size
    if (index == 0) {
        if (state_ != OtaState::Idle || activeOwner_ != nullptr) {
            xSemaphoreGive(otaMutex_);
            res.ok = false; res.httpStatus = 409; res.errorCode = "ota_in_progress"; res.errorMessage = "OTA already in progress";
            return res;
        }
        const char* deny = "";
        if (!otaAllowed(&deny)) {
            xSemaphoreGive(otaMutex_);
            res.ok = false; res.httpStatus = 409; res.errorCode = deny; res.errorMessage = "Machine not eligible for OTA";
            return res;
        }
        const esp_partition_t* nextPart = esp_ota_get_next_update_partition(nullptr);
        if (nextPart == nullptr || total < kMinHeaderBytesRequired || total > nextPart->size) {
            xSemaphoreGive(otaMutex_);
            res.ok = false; res.httpStatus = 400; res.errorCode = "invalid_size"; res.errorMessage = "Firmware size invalid or exceeds OTA partition";
            return res;
        }

        state_ = OtaState::Receiving;
        activeOwner_ = requestOwner;
        expectedTotalSize_ = total;
        receivedBytes_ = 0;
        headerBufLen_ = 0;
        updateStarted_ = false;
        maxWriteMs_ = 0;
        minHeapBytes_ = ESP.getFreeHeap();
        lastChunkMs_ = millis();
        otaInProgress_.store(true, std::memory_order_release);

        if (blePauseCb_) {
            blePauseCb_(true);
        }
        DiagnosticsLog::instance().addEntryf("[OTA] Upload started: %u bytes -> %s",
                                             static_cast<unsigned>(total), nextPart->label);
    } else {
        if (state_ != OtaState::Receiving || activeOwner_ != requestOwner) {
            xSemaphoreGive(otaMutex_);
            res.ok = false; res.httpStatus = 409; res.errorCode = "ota_not_owner"; res.errorMessage = "OTA session no longer active";
            return res;
        }
        // Re-check safety gate on EVERY chunk
        const char* deny = "";
        if (!otaAllowed(&deny)) {
            abortLocked("aborted", deny);
            xSemaphoreGive(otaMutex_);
            res.ok = false; res.httpStatus = 409; res.errorCode = deny; res.errorMessage = "OTA aborted: safety gate tripped";
            return res;
        }
    }

    lastChunkMs_ = millis();
    const uint32_t freeHeapNow = ESP.getFreeHeap();
    if (freeHeapNow < minHeapBytes_) minHeapBytes_ = freeHeapNow;

    const uint8_t* writePtr = data;
    size_t writeLen = len;

    // Buffer initial bytes in RAM until we have verified the fixed-offset target descriptor (0x120)
    // BEFORE calling Update.begin() (zero flash touched on mismatch).
    if (!updateStarted_) {
        const size_t need = (headerBufLen_ < kMinHeaderBytesRequired) ? (kMinHeaderBytesRequired - headerBufLen_) : 0;
        const size_t copyNow = (writeLen < need) ? writeLen : need;
        if (copyNow > 0) {
            memcpy(headerBuf_ + headerBufLen_, writePtr, copyNow);
            headerBufLen_ += copyNow;
            writePtr += copyNow;
            writeLen -= copyNow;
        }

        if (headerBufLen_ < kMinHeaderBytesRequired) {
            // Still accumulating initial 328-byte header
            receivedBytes_ += len;
            xSemaphoreGive(otaMutex_);
            return res;
        }

        const char* errCode = "";
        const char* errMsg = "";
        if (!validateHeaderBufferLocked(&errCode, &errMsg)) {
            abortLocked("rejected", errCode);
            xSemaphoreGive(otaMutex_);
            res.ok = false; res.httpStatus = 400; res.errorCode = errCode; res.errorMessage = errMsg;
            return res;
        }

        // Target ID verified at exact offset 0x120 — safe to start flash write
        if (!Update.begin(expectedTotalSize_, U_FLASH)) {
            const char* updErr = Update.errorString();
            abortLocked("aborted", updErr ? updErr : "update_begin_failed");
            xSemaphoreGive(otaMutex_);
            res.ok = false; res.httpStatus = 500; res.errorCode = "update_begin_failed"; res.errorMessage = updErr;
            return res;
        }
        updateStarted_ = true;

        // Flush buffered header bytes to flash
        const uint32_t t0 = millis();
        const size_t writtenHdr = Update.write(headerBuf_, headerBufLen_);
        const uint32_t wMs = millis() - t0;
        if (wMs > maxWriteMs_) maxWriteMs_ = wMs;
        if (writtenHdr != headerBufLen_) {
            const char* updErr = Update.errorString();
            abortLocked("aborted", updErr ? updErr : "header_write_failed");
            xSemaphoreGive(otaMutex_);
            res.ok = false; res.httpStatus = 500; res.errorCode = "write_failed"; res.errorMessage = updErr;
            return res;
        }
        vTaskDelay(1);
    }

    // Write remaining bytes in bounded slices with explicit 1-tick yield for IDLE0 WDT
    while (writeLen > 0) {
        const size_t slice = (writeLen > kMaxWriteSliceBytes) ? kMaxWriteSliceBytes : writeLen;
        const uint32_t t0 = millis();
        const size_t written = Update.write(const_cast<uint8_t*>(writePtr), slice);
        const uint32_t wMs = millis() - t0;
        if (wMs > maxWriteMs_) maxWriteMs_ = wMs;
        if (written != slice) {
            const char* updErr = Update.errorString();
            abortLocked("aborted", updErr ? updErr : "chunk_write_failed");
            xSemaphoreGive(otaMutex_);
            res.ok = false; res.httpStatus = 500; res.errorCode = "write_failed"; res.errorMessage = updErr;
            return res;
        }
        writePtr += slice;
        writeLen -= slice;
        vTaskDelay(1);
    }

    receivedBytes_ += len;
    lastChunkMs_ = millis();
    xSemaphoreGive(otaMutex_);
    return res;
}

OtaChunkResult OtaManager::handleFinish(void* requestOwner) {
    OtaChunkResult res{};
    if (otaMutex_ == nullptr || requestOwner == nullptr) {
        res.ok = false; res.httpStatus = 500; res.errorCode = "internal_error"; res.errorMessage = "OTA mutex missing";
        return res;
    }

    if (xSemaphoreTake(otaMutex_, pdMS_TO_TICKS(500)) != pdTRUE) {
        res.ok = false; res.httpStatus = 409; res.errorCode = "ota_busy"; res.errorMessage = "OTA lock busy";
        return res;
    }

    if (state_ != OtaState::Receiving || activeOwner_ != requestOwner) {
        xSemaphoreGive(otaMutex_);
        res.ok = false; res.httpStatus = 409; res.errorCode = "ota_not_active"; res.errorMessage = "No active OTA upload for this request";
        return res;
    }

    if (!updateStarted_ || receivedBytes_ != expectedTotalSize_) {
        abortLocked("aborted", "incomplete_upload");
        xSemaphoreGive(otaMutex_);
        res.ok = false; res.httpStatus = 400; res.errorCode = "incomplete_upload"; res.errorMessage = "Incomplete firmware upload";
        return res;
    }

    // Final safety gate check RIGHT BEFORE activating the new partition
    const char* deny = "";
    if (!otaAllowed(&deny)) {
        abortLocked("aborted", deny);
        xSemaphoreGive(otaMutex_);
        res.ok = false; res.httpStatus = 409; res.errorCode = deny; res.errorMessage = "OTA aborted before activation";
        return res;
    }

    const uint32_t t0 = millis();
    const bool endOk = Update.end(true);
    const uint32_t wMs = millis() - t0;
    if (wMs > maxWriteMs_) maxWriteMs_ = wMs;
    const uint32_t freeHeapNow = ESP.getFreeHeap();
    if (freeHeapNow < minHeapBytes_) minHeapBytes_ = freeHeapNow;

    if (!endOk) {
        const char* updErr = Update.errorString();
        abortLocked("aborted", updErr ? updErr : "update_end_failed");
        xSemaphoreGive(otaMutex_);
        res.ok = false; res.httpStatus = 500; res.errorCode = "update_end_failed"; res.errorMessage = updErr;
        return res;
    }

    // Partition is now activated: lock in Finalizing, NEVER re-reject or release otaInProgress_,
    // and schedule ESP.restart() from loop() after the HTTP 200 response is transmitted.
    state_ = OtaState::Finalizing;
    updateStarted_ = false;
    restartRequestedAtMs_ = millis();
    saveNvsStatus("flashed_pending_verify", "", maxWriteMs_, minHeapBytes_);
    DiagnosticsLog::instance().addEntryf("[OTA] Flash complete (%u B, maxWrite=%lums, minHeap=%lu B) — rebooting",
                                         static_cast<unsigned>(receivedBytes_),
                                         static_cast<unsigned long>(maxWriteMs_),
                                         static_cast<unsigned long>(minHeapBytes_));

    xSemaphoreGive(otaMutex_);
    return res;
}

void OtaManager::handleDisconnect(void* requestOwner) {
    if (otaMutex_ == nullptr || requestOwner == nullptr) return;
    if (xSemaphoreTake(otaMutex_, pdMS_TO_TICKS(500)) != pdTRUE) return;

    // Strict constraint: ONLY clean up while state_ == Receiving.
    // Once Update.end(true) succeeds and state_ == Finalizing, onDisconnect is a strict no-op.
    if (state_ == OtaState::Receiving && activeOwner_ == requestOwner) {
        abortLocked("aborted", "client_disconnected");
    }

    xSemaphoreGive(otaMutex_);
}

void OtaManager::update(uint32_t nowMs, bool healthGateOk) {
    // 1. Rollback health gate & 90 s health timeout (Core 1 loop)
    if (pendingVerify_) {
        if (healthGateOk) {
            if (healthStableSinceMs_ == 0) {
                healthStableSinceMs_ = nowMs;
            }
            if ((nowMs - healthStableSinceMs_) >= kHealthStableRequiredMs) {
                if (hangGuardTimer_ != nullptr) {
                    esp_timer_stop(hangGuardTimer_);
                    esp_timer_delete(hangGuardTimer_);
                    hangGuardTimer_ = nullptr;
                }
                esp_ota_mark_app_valid_cancel_rollback();
                pendingVerify_ = false;
                portENTER_CRITICAL(&statusMux_);
                imgStateStr_ = "VALID";
                portEXIT_CRITICAL(&statusMux_);
                saveNvsStatus("ok", "", 0, 0);
                DiagnosticsLog::instance().addEntry("[OTA] Health gate passed (10s) — firmware confirmed VALID");
                Serial.println("[OTA] Health gate passed (10s) — firmware confirmed VALID");
            }
        } else {
            healthStableSinceMs_ = 0;
        }

        if (pendingVerify_ && (nowMs - bootGuardStartMs_) >= kHealthTimeoutMs) {
            if (hangGuardTimer_ != nullptr) {
                esp_timer_stop(hangGuardTimer_);
                esp_timer_delete(hangGuardTimer_);
                hangGuardTimer_ = nullptr;
            }
            pendingVerify_ = false;
            saveNvsStatus("verify_failed", "health_gate_timeout_90s", 0, 0);
            Serial.println("[OTA] Health gate timeout (90s) — rolling back!");
            esp_ota_mark_app_invalid_rollback_and_reboot();
        }
    }

    // 2. Active upload inactivity timeout (20 s) & pending reboot in Finalizing
    if (otaMutex_ == nullptr) return;
    if (xSemaphoreTake(otaMutex_, pdMS_TO_TICKS(50)) != pdTRUE) return;

    const uint32_t lockNowMs = millis();
    if (state_ == OtaState::Receiving) {
        if (lastChunkMs_ != 0 &&
            static_cast<int32_t>(lockNowMs - lastChunkMs_) >= static_cast<int32_t>(kInactivityTimeoutMs)) {
            abortLocked("timeout", "inactivity_timeout_20s");
        }
    } else if (state_ == OtaState::Finalizing) {
        if (restartRequestedAtMs_ != 0 &&
            static_cast<int32_t>(lockNowMs - restartRequestedAtMs_) >= static_cast<int32_t>(kRestartDelayMs)) {
            xSemaphoreGive(otaMutex_);
            ESP.restart();
            return;
        }
    }

    xSemaphoreGive(otaMutex_);
}

OtaHealthInfo OtaManager::getHealthInfo() const {
    OtaHealthInfo info{};
    info.targetId = kOtaTargetId;
    info.fwBuild = getFwBuild();
    info.inProgress = isOtaInProgress();
    const char* deny = "";
    info.allowed = info.inProgress ? false : otaAllowed(&deny);
    info.denyReason = info.inProgress ? "ota_in_progress" : deny;

    portENTER_CRITICAL(&statusMux_);
    strncpy(info.runningPartition, runningPartition_, sizeof(info.runningPartition) - 1);
    info.imgState = imgStateStr_;
    strncpy(info.lastResult, lastResult_, sizeof(info.lastResult) - 1);
    strncpy(info.lastError, lastError_, sizeof(info.lastError) - 1);
    info.maxWriteMs = persistedMaxWriteMs_;
    info.minHeap = persistedMinHeap_;
    portEXIT_CRITICAL(&statusMux_);

    return info;
}

} // namespace stridecontrol
