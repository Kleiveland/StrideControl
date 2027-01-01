#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <esp_timer.h>

namespace stridecontrol {

#if defined(STRIDECONTROL_TESTBENCH)
static constexpr const char* kOtaTargetId = "xiao-s3-testbench";
#else
static constexpr const char* kOtaTargetId = "devkitc1-t610";
#endif

static constexpr uint32_t kOtaDescMagic = 0x53434F54u; // "SCOT"
static constexpr uint16_t kOtaDescVersion = 1u;
static constexpr size_t   kOtaDescFileOffset = 0x120u; // 24B img hdr + 8B seg hdr + 256B esp_app_desc_t

struct __attribute__((packed)) StrideControlOtaDesc {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    char targetId[32];
};
static_assert(sizeof(StrideControlOtaDesc) == 40, "StrideControlOtaDesc must be 40 bytes");

struct OtaEligibilityInput {
    uint32_t nowMs = 0;
    float speedKmh = 0.0f;
    bool beltMoving = false;
    bool speedValid = false;
    bool hasSpeedPulses = false;
    uint32_t lastSpeedPulseAgeMs = UINT32_MAX;
    bool inclineMoving = false;
    bool controllerBusy = false;
    bool sessionActive = false;
    bool commissioningActive = false;
    bool csafeOnline = false;
    bool csafeFresh = false;
    uint8_t csafeState = 0; // CsafeMachineState cast to uint8_t
};

enum class OtaState : uint8_t {
    Idle = 0,
    Receiving = 1,
    Finalizing = 2
};

struct OtaHealthInfo {
    const char* targetId = kOtaTargetId;
    char runningPartition[16] = {};
    const char* imgState = "UNDEFINED";
    bool inProgress = false;
    bool allowed = false;
    const char* denyReason = "";
    char lastResult[24] = {};
    char lastError[64] = {};
    uint32_t maxWriteMs = 0;
    uint32_t minHeap = 0;
    const char* fwBuild = __DATE__ " " __TIME__;
};

struct OtaChunkResult {
    bool ok = true;
    int httpStatus = 200;
    const char* errorCode = "";
    const char* errorMessage = "";
};

class OtaManager {
public:
    using EligibilityProvider = std::function<bool(OtaEligibilityInput& out)>;
    using BlePauseCallback = std::function<void(bool paused)>;

    static OtaManager& instance();

    // Call early in setup() before Wi-Fi/BLE/tasks
    void beginBootGuard();

    // Wire subsystem callbacks once subsystems are constructed
    void setEligibilityProvider(EligibilityProvider provider);
    void setBlePauseCallback(BlePauseCallback cb);

    // Call periodically from loop() (Core 1)
    void update(uint32_t nowMs, bool healthGateOk);

    // Lock-free fast-path gate for ControlRuntime, WebServerManager, MaintenanceService, BLE
    bool isOtaInProgress() const { return otaInProgress_.load(std::memory_order_acquire); }

    // Safety eligibility check
    bool otaAllowed(const char** denyReason = nullptr) const;
    static bool evaluateEligibility(const OtaEligibilityInput& in, const char** denyReason);

    // Constant-time X-OTA-Token check (returns 503 if unconfigured/placeholder, 401 if mismatch, 200 if valid)
    int validateToken(const char* suppliedToken) const;

    // Upload lifecycle (called from ESPAsyncWebServer onBody / onRequest / onDisconnect on Core 0)
    OtaChunkResult handleChunk(void* requestOwner,
                               const uint8_t* data,
                               size_t len,
                               size_t index,
                               size_t total);
    OtaChunkResult handleFinish(void* requestOwner);
    void handleDisconnect(void* requestOwner);

    // Health/diagnostics snapshot (RAM-only, no flash I/O)
    OtaHealthInfo getHealthInfo() const;

    static constexpr uint32_t kInactivityTimeoutMs = 20000;
    static constexpr uint32_t kHealthStableRequiredMs = 10000;
    static constexpr uint32_t kHealthTimeoutMs = 90000;
    static constexpr uint64_t kHangGuardTimeoutUs = 120ULL * 1000000ULL;
    static constexpr uint32_t kRestartDelayMs = 400;

private:
    OtaManager();

    bool validateHeaderBufferLocked(const char** errCode, const char** errMsg) const;
    void abortLocked(const char* nvsResult, const char* nvsError);
    void loadNvsStatus();
    void saveNvsStatus(const char* result, const char* error, uint32_t maxWriteMs, uint32_t minHeap);
    static void hangGuardTimerCallback(void* arg);

    SemaphoreHandle_t otaMutex_ = nullptr;
    std::atomic<bool> otaInProgress_{false};

    EligibilityProvider eligibilityProvider_{};
    BlePauseCallback blePauseCb_{};

    // Guarded by otaMutex_
    OtaState state_ = OtaState::Idle;
    void* activeOwner_ = nullptr;
    uint32_t lastChunkMs_ = 0;
    uint32_t restartRequestedAtMs_ = 0;
    size_t expectedTotalSize_ = 0;
    size_t receivedBytes_ = 0;
    bool updateStarted_ = false;
    uint8_t headerBuf_[512] = {};
    size_t headerBufLen_ = 0;
    uint32_t maxWriteMs_ = 0;
    uint32_t minHeapBytes_ = UINT32_MAX;

    // Rollback verification state (Core 1 setup/loop)
    bool pendingVerify_ = false;
    uint32_t bootGuardStartMs_ = 0;
    uint32_t healthStableSinceMs_ = 0;
    esp_timer_handle_t hangGuardTimer_ = nullptr;

    // Cached NVS status (RAM-only reads for /api/health)
    mutable portMUX_TYPE statusMux_ = portMUX_INITIALIZER_UNLOCKED;
    char runningPartition_[16] = {};
    const char* imgStateStr_ = "UNDEFINED";
    char lastResult_[24] = "none";
    char lastError_[64] = "";
    uint32_t persistedMaxWriteMs_ = 0;
    uint32_t persistedMinHeap_ = 0;
};

} // namespace stridecontrol
