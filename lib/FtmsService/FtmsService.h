#pragma once

#include <cstdint>
#include <cstddef>
#include <freertos/FreeRTOS.h>
#include "../BleServer/BleServerTypes.h"
#include "../ApplicationSnapshot/ApplicationSnapshot.h"

// Forward declarations in global namespace (Zero NimBLE header leakage)
class NimBLEServer;
class NimBLEService;
class NimBLECharacteristic;

namespace stridecontrol {

class FtmsTreadmillCallbackAdapter;

/**
 * @brief Telemetry-only GATT server implementation for Fitness Machine Service (0x1826).
 *
 * Implements Treadmill Data (0x2ACD, Notify), Fitness Machine Feature (0x2ACC, Read),
 * Training Status (0x2AD3, Read/Notify), and Supported Speed Range (0x2AD4, Read).
 * Strictly telemetry-only for V1; Control Point and Machine Status are omitted.
 * Driven strictly by ApplicationSnapshot telemetry on Core 0 with zero dynamic heap allocation.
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

    FtmsServerStateDto getState() const;

private:
    friend class FtmsTreadmillCallbackAdapter;
    void handleSubscribe(uint16_t connectionHandle, uint16_t subValue);
    void handleSubscribe(NimBLECharacteristic* pCharacteristic, uint16_t connectionHandle, uint16_t subValue);
    size_t packTreadmillData(const ApplicationSnapshot& snapshot, uint8_t* outPayload, size_t maxLen) const;
    size_t packTrainingStatus(const ApplicationSnapshot& snapshot, uint8_t* outPayload, size_t maxLen) const;

    mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;

    ::NimBLEServer* pServer_{nullptr};
    ::NimBLEService* pService_{nullptr};
    ::NimBLECharacteristic* pTreadmillDataChar_{nullptr};
    ::NimBLECharacteristic* pFeatureChar_{nullptr};
    ::NimBLECharacteristic* pTrainingStatusChar_{nullptr};
    ::NimBLECharacteristic* pSupportedSpeedRangeChar_{nullptr};
    float maxSupportedSpeedKmh_{25.0f};

    BleSubscriptionEntry subscribers_[kMaxTrackedSubscribers]{};
    BleSubscriptionEntry trainingStatusSubscribers_[kMaxTrackedSubscribers]{};
    FtmsServerStateDto state_{};
    uint32_t lastNotificationMs_{0};
    uint8_t lastNotifiedTrainingStatus_{0x01};
};

} // namespace stridecontrol

