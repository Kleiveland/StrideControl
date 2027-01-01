#pragma once

#include <cstdint>
#include <cstddef>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "../BleServer/BleServerTypes.h"
#include "../ApplicationSnapshot/ApplicationSnapshot.h"

// Forward declarations in global namespace (Zero NimBLE header leakage)
class NimBLEServer;
class NimBLEService;
class NimBLECharacteristic;

namespace stridecontrol {

class FtmsTreadmillCallbackAdapter;

/**
 * @brief GATT server implementation for Fitness Machine Service (0x1826).
 *
 * Implements Treadmill Data (0x2ACD, Notify), Fitness Machine Feature (0x2ACC, Read),
 * Training Status (0x2AD3, Read/Notify), Supported Speed Range (0x2AD4, Read),
 * Supported Inclination Range (0x2AD5, Read), Fitness Machine Control Point
 * (0x2AD9, Write/Indicate, single-owner async Core0<->Core1 queue), and
 * Fitness Machine Status (0x2ADA, Notify).
 */
class FtmsService {
public:
    FtmsService();
    ~FtmsService();

    // Non-copyable, non-movable
    FtmsService(const FtmsService&) = delete;
    FtmsService& operator=(const FtmsService&) = delete;
    FtmsService(FtmsService&&) = delete;
    FtmsService& operator=(FtmsService&&) = delete;

    bool begin(::NimBLEServer* pServer);
    void end();

    void update(uint32_t nowMs, const ApplicationSnapshot& snapshot);
    void handleDisconnect(uint16_t connectionHandle);
    void setMaxSupportedSpeedKmh(float maxKmh);

    // Core 1 <-> Core 0 lock-free fixed-size FreeRTOS queues (zero heap alloc per command)
    bool dequeueControlRequest(FtmsInclineRequest& outReq);
    bool postControlResponse(const FtmsControlResponse& resp);

    // Fitness Machine Status (0x2ADA) producers (safe from Core 0 or Core 1)
    void notifyStatusReset();
    void notifyStatusStoppedOrPaused();
    void notifyStatusTargetInclinationChanged(float targetPct);
    void notifyStatusControlLost();

    // Control ownership snapshot for Core 1 gating
    bool hasControlOwner() const;
    uint32_t getControlSessionId() const;

    FtmsServerStateDto getState() const;

    static constexpr uint16_t kInvalidConnHandle = 0xFFFF;
    static constexpr size_t kControlQueueDepth = 4;
    static constexpr uint32_t kProcedureTimeoutMs = 2500;

private:
    struct PendingCpIndication {
        uint8_t opcode{0};
        uint8_t result{0};
        uint16_t connHandle{kInvalidConnHandle};
        uint32_t controlSessionId{0};
    };

    struct PendingStatusNotification {
        uint8_t payload[4]{};
        uint8_t len{0};
    };

    friend class FtmsTreadmillCallbackAdapter;
    void handleSubscribe(uint16_t connectionHandle, uint16_t subValue);
    void handleSubscribe(NimBLECharacteristic* pCharacteristic, uint16_t connectionHandle, uint16_t subValue);
    void handleControlPointWrite(uint16_t connectionHandle, const uint8_t* data, size_t len);
    void handleIndicationStatus(NimBLECharacteristic* pCharacteristic, int status, int code);
    void enqueueIndicationLocked(uint8_t opcode, uint8_t result, uint16_t connHandle, uint32_t sessionId);
    void enqueueStatusNotification(const uint8_t* data, uint8_t len);
    size_t packTreadmillData(const ApplicationSnapshot& snapshot, uint8_t* outPayload, size_t maxLen) const;
    size_t packTrainingStatus(const ApplicationSnapshot& snapshot, uint8_t* outPayload, size_t maxLen) const;

    static constexpr size_t kMaxPendingIndications = 4;
    static constexpr size_t kMaxPendingStatus = 4;

    mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;

    ::NimBLEServer* pServer_{nullptr};
    ::NimBLEService* pService_{nullptr};
    ::NimBLECharacteristic* pTreadmillDataChar_{nullptr};
    ::NimBLECharacteristic* pFeatureChar_{nullptr};
    ::NimBLECharacteristic* pTrainingStatusChar_{nullptr};
    ::NimBLECharacteristic* pSupportedSpeedRangeChar_{nullptr};
    ::NimBLECharacteristic* pSupportedInclinationRangeChar_{nullptr};
    ::NimBLECharacteristic* pControlPointChar_{nullptr};
    ::NimBLECharacteristic* pMachineStatusChar_{nullptr};
    float maxSupportedSpeedKmh_{25.0f};

    QueueHandle_t requestQueue_{nullptr};
    QueueHandle_t responseQueue_{nullptr};

    BleSubscriptionEntry subscribers_[kMaxTrackedSubscribers]{};
    BleSubscriptionEntry trainingStatusSubscribers_[kMaxTrackedSubscribers]{};
    BleSubscriptionEntry controlPointSubscribers_[kMaxTrackedSubscribers]{};
    BleSubscriptionEntry machineStatusSubscribers_[kMaxTrackedSubscribers]{};

    uint16_t controlOwnerHandle_{kInvalidConnHandle};
    uint32_t controlSessionId_{1};
    uint32_t nextRequestId_{1};
    bool procedureInFlight_{false};
    uint32_t activeProcedureReqId_{0};
    uint32_t activeProcedureStartedMs_{0};
    uint16_t activeProcedureConnHandle_{kInvalidConnHandle};
    uint32_t activeProcedureSessionId_{0};
    uint8_t activeProcedureOpcode_{0};

    PendingCpIndication pendingIndications_[kMaxPendingIndications]{};
    size_t pendingIndicationHead_{0};
    size_t pendingIndicationCount_{0};

    PendingStatusNotification pendingStatus_[kMaxPendingStatus]{};
    size_t pendingStatusHead_{0};
    size_t pendingStatusCount_{0};

    FtmsServerStateDto state_{};
    uint32_t lastNotificationMs_{0};
    uint8_t lastNotifiedTrainingStatus_{0x01};
};

} // namespace stridecontrol

