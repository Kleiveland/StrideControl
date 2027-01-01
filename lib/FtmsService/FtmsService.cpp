#include "FtmsService.h"
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <NimBLEServer.h>
#include <NimBLEService.h>
#include <NimBLECharacteristic.h>
#include <cmath>
#include <cstring>

namespace stridecontrol {

static portMUX_TYPE s_ftmsAdapterMux = portMUX_INITIALIZER_UNLOCKED;

class FtmsTreadmillCallbackAdapter : public NimBLECharacteristicCallbacks {
public:
    FtmsTreadmillCallbackAdapter() = default;
    ~FtmsTreadmillCallbackAdapter() override = default;

    bool bindOwner(FtmsService* newOwner) {
        portENTER_CRITICAL(&s_ftmsAdapterMux);
        if (owner_ != nullptr && owner_ != newOwner) {
            portEXIT_CRITICAL(&s_ftmsAdapterMux);
            return false;
        }
        owner_ = newOwner;
        portEXIT_CRITICAL(&s_ftmsAdapterMux);
        return true;
    }

    void clearOwner(FtmsService* caller) {
        portENTER_CRITICAL(&s_ftmsAdapterMux);
        if (owner_ == caller) {
            owner_ = nullptr;
        }
        portEXIT_CRITICAL(&s_ftmsAdapterMux);
    }

    void onSubscribe(NimBLECharacteristic* pCharacteristic, ble_gap_conn_desc* desc, uint16_t subValue) override {
        portENTER_CRITICAL(&s_ftmsAdapterMux);
        FtmsService* localOwner = owner_;
        portEXIT_CRITICAL(&s_ftmsAdapterMux);

        if (localOwner != nullptr && desc != nullptr) {
            localOwner->handleSubscribe(pCharacteristic, desc->conn_handle, subValue);
        }
    }

    void onWrite(NimBLECharacteristic* pCharacteristic, ble_gap_conn_desc* desc) override {
        portENTER_CRITICAL(&s_ftmsAdapterMux);
        FtmsService* localOwner = owner_;
        portEXIT_CRITICAL(&s_ftmsAdapterMux);

        if (localOwner != nullptr && pCharacteristic != nullptr && desc != nullptr) {
            const std::string val = pCharacteristic->getValue();
            localOwner->handleControlPointWrite(
                desc->conn_handle,
                reinterpret_cast<const uint8_t*>(val.data()),
                val.size()
            );
        }
    }

    void onStatus(NimBLECharacteristic* pCharacteristic, Status s, int code) override {
        portENTER_CRITICAL(&s_ftmsAdapterMux);
        FtmsService* localOwner = owner_;
        portEXIT_CRITICAL(&s_ftmsAdapterMux);

        if (localOwner != nullptr && pCharacteristic != nullptr) {
            localOwner->handleIndicationStatus(pCharacteristic, static_cast<int>(s), code);
        }
    }

private:
    FtmsService* owner_{nullptr};
};

static FtmsTreadmillCallbackAdapter s_ftmsCallbackAdapter;

static inline uint16_t saturatingRoundToUint16(float value, float minVal = 0.0f, float maxVal = 65535.0f) {
    if (!std::isfinite(value) || value <= minVal) return static_cast<uint16_t>(minVal);
    if (value >= maxVal) return static_cast<uint16_t>(maxVal);
    return static_cast<uint16_t>(lroundf(value));
}

static inline uint32_t saturatingRoundToUint24(double value) {
    if (!std::isfinite(value) || value <= 0.0) return 0U;
    if (value >= 16777215.0) return 16777215U;
    return static_cast<uint32_t>(llround(value));
}

static inline int16_t saturatingRoundToInt16(float value, float minVal = -32768.0f, float maxVal = 32767.0f) {
    if (!std::isfinite(value)) return 0;
    if (value <= minVal) return static_cast<int16_t>(minVal);
    if (value >= maxVal) return static_cast<int16_t>(maxVal);
    return static_cast<int16_t>(lroundf(value));
}

FtmsService::FtmsService() {
    requestQueue_ = xQueueCreate(kControlQueueDepth, sizeof(FtmsInclineRequest));
    responseQueue_ = xQueueCreate(kControlQueueDepth, sizeof(FtmsControlResponse));
}

FtmsService::~FtmsService() {
    end();
    if (requestQueue_ != nullptr) {
        vQueueDelete(requestQueue_);
        requestQueue_ = nullptr;
    }
    if (responseQueue_ != nullptr) {
        vQueueDelete(responseQueue_);
        responseQueue_ = nullptr;
    }
}

bool FtmsService::begin(::NimBLEServer* pServer) {
    if (pServer == nullptr) {
        return false;
    }

    portENTER_CRITICAL(&mux_);
    if (state_.initialized) {
        if (pServer_ == pServer) {
            portEXIT_CRITICAL(&mux_);
            return true; // Idempotent success
        }
        portEXIT_CRITICAL(&mux_);
        return false; // Cannot rebind active service to different server
    }
    pServer_ = pServer;
    portEXIT_CRITICAL(&mux_);

    if (!s_ftmsCallbackAdapter.bindOwner(this)) {
        portENTER_CRITICAL(&mux_);
        pServer_ = nullptr;
        portEXIT_CRITICAL(&mux_);
        return false;
    }

    // 1. Create or retrieve primary FTMS Service (0x1826)
    pService_ = pServer_->createService(NimBLEUUID((uint16_t)0x1826));
    if (pService_ == nullptr) {
        pService_ = pServer_->getServiceByUUID(NimBLEUUID((uint16_t)0x1826));
    }
    if (pService_ == nullptr) {
        s_ftmsCallbackAdapter.clearOwner(this);
        portENTER_CRITICAL(&mux_);
        pServer_ = nullptr;
        portEXIT_CRITICAL(&mux_);
        return false;
    }

    // 2. Create Treadmill Data Characteristic (0x2ACD, Notify)
    pTreadmillDataChar_ = pService_->createCharacteristic(
        NimBLEUUID((uint16_t)0x2ACD),
        NIMBLE_PROPERTY::NOTIFY
    );
    if (pTreadmillDataChar_ == nullptr) {
        s_ftmsCallbackAdapter.clearOwner(this);
        portENTER_CRITICAL(&mux_);
        pServer_ = nullptr;
        pService_ = nullptr;
        portEXIT_CRITICAL(&mux_);
        return false;
    }
    pTreadmillDataChar_->setCallbacks(&s_ftmsCallbackAdapter);

    // 3. Create Fitness Machine Feature Characteristic (0x2ACC, Read)
    pFeatureChar_ = pService_->createCharacteristic(
        NimBLEUUID((uint16_t)0x2ACC),
        NIMBLE_PROPERTY::READ
    );
    if (pFeatureChar_ != nullptr) {
        const uint8_t featureBytes[8] = {
            static_cast<uint8_t>(kFtmsMachineFeatures & 0xFF),
            static_cast<uint8_t>((kFtmsMachineFeatures >> 8) & 0xFF),
            static_cast<uint8_t>((kFtmsMachineFeatures >> 16) & 0xFF),
            static_cast<uint8_t>((kFtmsMachineFeatures >> 24) & 0xFF),
            static_cast<uint8_t>(kFtmsTargetSettingFeatures & 0xFF),
            static_cast<uint8_t>((kFtmsTargetSettingFeatures >> 8) & 0xFF),
            static_cast<uint8_t>((kFtmsTargetSettingFeatures >> 16) & 0xFF),
            static_cast<uint8_t>((kFtmsTargetSettingFeatures >> 24) & 0xFF)
        };
        pFeatureChar_->setValue(featureBytes, sizeof(featureBytes));
    }

    // 4. Create Training Status Characteristic (0x2AD3, Read + Notify)
    pTrainingStatusChar_ = pService_->createCharacteristic(
        NimBLEUUID((uint16_t)0x2AD3),
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
    );
    if (pTrainingStatusChar_ == nullptr) {
        s_ftmsCallbackAdapter.clearOwner(this);
        portENTER_CRITICAL(&mux_);
        pServer_ = nullptr;
        pService_ = nullptr;
        pTreadmillDataChar_ = nullptr;
        pFeatureChar_ = nullptr;
        portEXIT_CRITICAL(&mux_);
        return false;
    }
    pTrainingStatusChar_->setCallbacks(&s_ftmsCallbackAdapter);
    const uint8_t initialTrainingStatus[2] = {0x00, 0x01}; // Flags: 0x00, Status: 0x01 (Idle)
    pTrainingStatusChar_->setValue(initialTrainingStatus, sizeof(initialTrainingStatus));

    // 4b. Create Supported Speed Range Characteristic (0x2AD4, Read)
    // FTMS spec: Min Speed (uint16, 0.01 km/h), Max Speed (uint16, 0.01 km/h), Min Increment (uint16, 0.01 km/h)
    pSupportedSpeedRangeChar_ = pService_->createCharacteristic(
        NimBLEUUID((uint16_t)0x2AD4),
        NIMBLE_PROPERTY::READ
    );
    if (pSupportedSpeedRangeChar_ != nullptr) {
        portENTER_CRITICAL(&mux_);
        const float maxKmh = maxSupportedSpeedKmh_;
        portEXIT_CRITICAL(&mux_);
        const uint16_t minRaw = 80U; // 0.80 km/h
        const uint16_t maxRaw = saturatingRoundToUint16(maxKmh * 100.0f, 80.0f, 2500.0f);
        const uint16_t incRaw = 10U; // 0.10 km/h
        const uint8_t rangeBytes[6] = {
            static_cast<uint8_t>(minRaw & 0xFF), static_cast<uint8_t>((minRaw >> 8) & 0xFF),
            static_cast<uint8_t>(maxRaw & 0xFF), static_cast<uint8_t>((maxRaw >> 8) & 0xFF),
            static_cast<uint8_t>(incRaw & 0xFF), static_cast<uint8_t>((incRaw >> 8) & 0xFF)
        };
        pSupportedSpeedRangeChar_->setValue(rangeBytes, sizeof(rangeBytes));
    }

    // 4c. Create Supported Inclination Range Characteristic (0x2AD5, Read)
    // FTMS spec: Min Inclination (sint16, 0.1%), Max Inclination (sint16, 0.1%), Min Increment (uint16, 0.1%)
    pSupportedInclinationRangeChar_ = pService_->createCharacteristic(
        NimBLEUUID((uint16_t)0x2AD5),
        NIMBLE_PROPERTY::READ
    );
    if (pSupportedInclinationRangeChar_ != nullptr) {
        constexpr int16_t minIncRaw = 0;    // 0.0%
        constexpr int16_t maxIncRaw = 150;  // 15.0%
        constexpr uint16_t stepIncRaw = 1;  // 0.1%
        const uint8_t incRangeBytes[6] = {
            static_cast<uint8_t>(minIncRaw & 0xFF), static_cast<uint8_t>((minIncRaw >> 8) & 0xFF),
            static_cast<uint8_t>(maxIncRaw & 0xFF), static_cast<uint8_t>((maxIncRaw >> 8) & 0xFF),
            static_cast<uint8_t>(stepIncRaw & 0xFF), static_cast<uint8_t>((stepIncRaw >> 8) & 0xFF)
        };
        pSupportedInclinationRangeChar_->setValue(incRangeBytes, sizeof(incRangeBytes));
    }

    // 4d. Create Fitness Machine Control Point Characteristic (0x2AD9, Write | Indicate)
    pControlPointChar_ = pService_->createCharacteristic(
        NimBLEUUID((uint16_t)0x2AD9),
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::INDICATE
    );
    if (pControlPointChar_ == nullptr) {
        s_ftmsCallbackAdapter.clearOwner(this);
        portENTER_CRITICAL(&mux_);
        pServer_ = nullptr;
        pService_ = nullptr;
        pTreadmillDataChar_ = nullptr;
        pFeatureChar_ = nullptr;
        pTrainingStatusChar_ = nullptr;
        pSupportedSpeedRangeChar_ = nullptr;
        pSupportedInclinationRangeChar_ = nullptr;
        portEXIT_CRITICAL(&mux_);
        return false;
    }
    pControlPointChar_->setCallbacks(&s_ftmsCallbackAdapter);

    // 4e. Create Fitness Machine Status Characteristic (0x2ADA, Notify)
    pMachineStatusChar_ = pService_->createCharacteristic(
        NimBLEUUID((uint16_t)0x2ADA),
        NIMBLE_PROPERTY::NOTIFY
    );
    if (pMachineStatusChar_ != nullptr) {
        pMachineStatusChar_->setCallbacks(&s_ftmsCallbackAdapter);
    }

    // 5. Start GATT Service
    pService_->start();

    portENTER_CRITICAL(&mux_);
    state_.initialized = true;
    state_.hasTreadmillDataSubscribers = false;
    state_.hasTrainingStatusSubscribers = false;
    state_.hasControlPointSubscribers = false;
    state_.hasMachineStatusSubscribers = false;
    state_.controlOwnerHandle = kInvalidConnHandle;
    state_.lastNotificationMs = 0;
    lastNotificationMs_ = 0;
    lastNotifiedTrainingStatus_ = 0x01;
    controlOwnerHandle_ = kInvalidConnHandle;
    controlSessionId_++;
    if (controlSessionId_ == 0) controlSessionId_ = 1;
    state_.controlSessionId = controlSessionId_;
    procedureInFlight_ = false;
    activeProcedureReqId_ = 0;
    pendingIndicationHead_ = 0;
    pendingIndicationCount_ = 0;
    pendingStatusHead_ = 0;
    pendingStatusCount_ = 0;
    for (auto& sub : subscribers_) {
        sub = BleSubscriptionEntry{};
    }
    for (auto& sub : trainingStatusSubscribers_) {
        sub = BleSubscriptionEntry{};
    }
    for (auto& sub : controlPointSubscribers_) {
        sub = BleSubscriptionEntry{};
    }
    for (auto& sub : machineStatusSubscribers_) {
        sub = BleSubscriptionEntry{};
    }
    portEXIT_CRITICAL(&mux_);

    if (requestQueue_ != nullptr) xQueueReset(requestQueue_);
    if (responseQueue_ != nullptr) xQueueReset(responseQueue_);

    return true;
}

void FtmsService::end() {
    portENTER_CRITICAL(&mux_);
    if (!state_.initialized) {
        portEXIT_CRITICAL(&mux_);
        return;
    }
    state_.initialized = false;
    state_.hasTreadmillDataSubscribers = false;
    state_.hasTrainingStatusSubscribers = false;
    for (auto& sub : subscribers_) {
        sub = BleSubscriptionEntry{};
    }
    for (auto& sub : trainingStatusSubscribers_) {
        sub = BleSubscriptionEntry{};
    }
    for (auto& sub : controlPointSubscribers_) {
        sub = BleSubscriptionEntry{};
    }
    for (auto& sub : machineStatusSubscribers_) {
        sub = BleSubscriptionEntry{};
    }
    state_.hasControlPointSubscribers = false;
    state_.hasMachineStatusSubscribers = false;
    state_.controlOwnerHandle = kInvalidConnHandle;
    controlOwnerHandle_ = kInvalidConnHandle;
    controlSessionId_++;
    if (controlSessionId_ == 0) controlSessionId_ = 1;
    state_.controlSessionId = controlSessionId_;
    procedureInFlight_ = false;
    activeProcedureReqId_ = 0;
    pendingIndicationHead_ = 0;
    pendingIndicationCount_ = 0;
    pendingStatusHead_ = 0;
    pendingStatusCount_ = 0;
    lastNotifiedTrainingStatus_ = 0x01;
    portEXIT_CRITICAL(&mux_);

    if (requestQueue_ != nullptr) xQueueReset(requestQueue_);
    if (responseQueue_ != nullptr) xQueueReset(responseQueue_);

    s_ftmsCallbackAdapter.clearOwner(this);

    portENTER_CRITICAL(&mux_);
    pServer_ = nullptr;
    pService_ = nullptr;
    pTreadmillDataChar_ = nullptr;
    pFeatureChar_ = nullptr;
    pTrainingStatusChar_ = nullptr;
    pSupportedSpeedRangeChar_ = nullptr;
    pSupportedInclinationRangeChar_ = nullptr;
    pControlPointChar_ = nullptr;
    pMachineStatusChar_ = nullptr;
    lastNotificationMs_ = 0;
    portEXIT_CRITICAL(&mux_);
}

void FtmsService::setMaxSupportedSpeedKmh(float maxKmh) {
    if (!std::isfinite(maxKmh)) {
        return;
    }
    if (maxKmh < 0.8f) maxKmh = 0.8f;
    if (maxKmh > 25.0f) maxKmh = 25.0f;

    ::NimBLECharacteristic* localChar = nullptr;
    portENTER_CRITICAL(&mux_);
    maxSupportedSpeedKmh_ = maxKmh;
    if (state_.initialized) {
        localChar = pSupportedSpeedRangeChar_;
    }
    portEXIT_CRITICAL(&mux_);

    if (localChar != nullptr) {
        const uint16_t minRaw = 80U; // 0.80 km/h
        const uint16_t maxRaw = saturatingRoundToUint16(maxKmh * 100.0f, 80.0f, 2500.0f);
        const uint16_t incRaw = 10U; // 0.10 km/h
        const uint8_t rangeBytes[6] = {
            static_cast<uint8_t>(minRaw & 0xFF), static_cast<uint8_t>((minRaw >> 8) & 0xFF),
            static_cast<uint8_t>(maxRaw & 0xFF), static_cast<uint8_t>((maxRaw >> 8) & 0xFF),
            static_cast<uint8_t>(incRaw & 0xFF), static_cast<uint8_t>((incRaw >> 8) & 0xFF)
        };
        localChar->setValue(rangeBytes, sizeof(rangeBytes));
    }
}

void FtmsService::handleSubscribe(uint16_t connectionHandle, uint16_t subValue) {
    handleSubscribe(pTreadmillDataChar_, connectionHandle, subValue);
}

void FtmsService::handleSubscribe(NimBLECharacteristic* pCharacteristic, uint16_t connectionHandle, uint16_t subValue) {
    portENTER_CRITICAL(&mux_);
    if (!state_.initialized) {
        portEXIT_CRITICAL(&mux_);
        return;
    }

    // Notification active if Bit 0 (0x01) is set
    bool active = (subValue & 0x0001) != 0;

    if (pCharacteristic == pControlPointChar_) {
        // Indication active if Bit 1 (0x0002) is set
        const bool indicateActive = (subValue & 0x0002) != 0;
        if (indicateActive) {
            bool found = false;
            for (auto& sub : controlPointSubscribers_) {
                if (sub.active && sub.connectionHandle == connectionHandle) {
                    found = true;
                    break;
                }
            }
            if (!found) {
                for (auto& sub : controlPointSubscribers_) {
                    if (!sub.active) {
                        sub.connectionHandle = connectionHandle;
                        sub.active = true;
                        break;
                    }
                }
            }
        } else {
            for (auto& sub : controlPointSubscribers_) {
                if (sub.connectionHandle == connectionHandle) {
                    sub = BleSubscriptionEntry{};
                }
            }
        }
        bool hasCpSub = false;
        for (const auto& sub : controlPointSubscribers_) {
            if (sub.active) { hasCpSub = true; break; }
        }
        state_.hasControlPointSubscribers = hasCpSub;
    } else if (pCharacteristic == pMachineStatusChar_) {
        if (active) {
            bool found = false;
            for (auto& sub : machineStatusSubscribers_) {
                if (sub.active && sub.connectionHandle == connectionHandle) {
                    found = true;
                    break;
                }
            }
            if (!found) {
                for (auto& sub : machineStatusSubscribers_) {
                    if (!sub.active) {
                        sub.connectionHandle = connectionHandle;
                        sub.active = true;
                        break;
                    }
                }
            }
        } else {
            for (auto& sub : machineStatusSubscribers_) {
                if (sub.connectionHandle == connectionHandle) {
                    sub = BleSubscriptionEntry{};
                }
            }
        }
        bool hasMsSub = false;
        for (const auto& sub : machineStatusSubscribers_) {
            if (sub.active) { hasMsSub = true; break; }
        }
        state_.hasMachineStatusSubscribers = hasMsSub;
    } else if (pCharacteristic == pTrainingStatusChar_) {
        if (active) {
            bool found = false;
            for (auto& sub : trainingStatusSubscribers_) {
                if (sub.active && sub.connectionHandle == connectionHandle) {
                    found = true;
                    break;
                }
            }
            if (!found) {
                for (auto& sub : trainingStatusSubscribers_) {
                    if (!sub.active) {
                        sub.connectionHandle = connectionHandle;
                        sub.active = true;
                        found = true;
                        break;
                    }
                }
            }
        } else {
            for (auto& sub : trainingStatusSubscribers_) {
                if (sub.connectionHandle == connectionHandle) {
                    sub = BleSubscriptionEntry{};
                }
            }
        }

        bool hasSub = false;
        for (const auto& sub : trainingStatusSubscribers_) {
            if (sub.active) {
                hasSub = true;
                break;
            }
        }
        state_.hasTrainingStatusSubscribers = hasSub;
    } else {
        if (active) {
            // Update existing entry or find first empty slot
            bool found = false;
            for (auto& sub : subscribers_) {
                if (sub.active && sub.connectionHandle == connectionHandle) {
                    found = true;
                    break;
                }
            }
            if (!found) {
                for (auto& sub : subscribers_) {
                    if (!sub.active) {
                        sub.connectionHandle = connectionHandle;
                        sub.active = true;
                        found = true;
                        break;
                    }
                }
            }
        } else {
            // Deactivate matching subscription
            for (auto& sub : subscribers_) {
                if (sub.connectionHandle == connectionHandle) {
                    sub = BleSubscriptionEntry{};
                }
            }
        }

        // Recalculate hasTreadmillDataSubscribers
        bool hasSub = false;
        for (const auto& sub : subscribers_) {
            if (sub.active) {
                hasSub = true;
                break;
            }
        }
        state_.hasTreadmillDataSubscribers = hasSub;
    }
    portEXIT_CRITICAL(&mux_);
}

void FtmsService::handleDisconnect(uint16_t connectionHandle) {
    portENTER_CRITICAL(&mux_);
    if (!state_.initialized) {
        portEXIT_CRITICAL(&mux_);
        return;
    }

    for (auto& sub : subscribers_) {
        if (sub.connectionHandle == connectionHandle) {
            sub = BleSubscriptionEntry{};
        }
    }

    bool hasSub = false;
    for (const auto& sub : subscribers_) {
        if (sub.active) {
            hasSub = true;
            break;
        }
    }
    state_.hasTreadmillDataSubscribers = hasSub;

    for (auto& sub : trainingStatusSubscribers_) {
        if (sub.connectionHandle == connectionHandle) {
            sub = BleSubscriptionEntry{};
        }
    }

    bool hasTrainingSub = false;
    for (const auto& sub : trainingStatusSubscribers_) {
        if (sub.active) {
            hasTrainingSub = true;
            break;
        }
    }
    state_.hasTrainingStatusSubscribers = hasTrainingSub;

    for (auto& sub : controlPointSubscribers_) {
        if (sub.connectionHandle == connectionHandle) {
            sub = BleSubscriptionEntry{};
        }
    }
    bool hasCpSub = false;
    for (const auto& sub : controlPointSubscribers_) {
        if (sub.active) { hasCpSub = true; break; }
    }
    state_.hasControlPointSubscribers = hasCpSub;

    for (auto& sub : machineStatusSubscribers_) {
        if (sub.connectionHandle == connectionHandle) {
            sub = BleSubscriptionEntry{};
        }
    }
    bool hasMsSub = false;
    for (const auto& sub : machineStatusSubscribers_) {
        if (sub.active) { hasMsSub = true; break; }
    }
    state_.hasMachineStatusSubscribers = hasMsSub;

    if (controlOwnerHandle_ == connectionHandle) {
        controlOwnerHandle_ = kInvalidConnHandle;
        controlSessionId_++;
        if (controlSessionId_ == 0) controlSessionId_ = 1;
        state_.controlOwnerHandle = kInvalidConnHandle;
        state_.controlSessionId = controlSessionId_;
        procedureInFlight_ = false;
        activeProcedureReqId_ = 0;
    }
    portEXIT_CRITICAL(&mux_);
}

void FtmsService::enqueueIndicationLocked(uint8_t opcode, uint8_t result, uint16_t connHandle, uint32_t sessionId) {
    if (pendingIndicationCount_ >= kMaxPendingIndications) {
        pendingIndicationHead_ = (pendingIndicationHead_ + 1) % kMaxPendingIndications;
        pendingIndicationCount_--;
    }
    const size_t tail = (pendingIndicationHead_ + pendingIndicationCount_) % kMaxPendingIndications;
    pendingIndications_[tail].opcode = opcode;
    pendingIndications_[tail].result = result;
    pendingIndications_[tail].connHandle = connHandle;
    pendingIndications_[tail].controlSessionId = sessionId;
    pendingIndicationCount_++;
}

void FtmsService::enqueueStatusNotification(const uint8_t* data, uint8_t len) {
    if (data == nullptr || len == 0 || len > 4) return;
    portENTER_CRITICAL(&mux_);
    if (!state_.initialized || !state_.hasMachineStatusSubscribers) {
        portEXIT_CRITICAL(&mux_);
        return;
    }
    if (pendingStatusCount_ >= kMaxPendingStatus) {
        pendingStatusHead_ = (pendingStatusHead_ + 1) % kMaxPendingStatus;
        pendingStatusCount_--;
    }
    const size_t tail = (pendingStatusHead_ + pendingStatusCount_) % kMaxPendingStatus;
    memcpy(pendingStatus_[tail].payload, data, len);
    pendingStatus_[tail].len = len;
    pendingStatusCount_++;
    portEXIT_CRITICAL(&mux_);
}

void FtmsService::notifyStatusReset() {
    const uint8_t p[1] = {0x01};
    enqueueStatusNotification(p, sizeof(p));
}

void FtmsService::notifyStatusStoppedOrPaused() {
    const uint8_t p[2] = {0x02, 0x01}; // 0x02 Stopped or Paused by User (0x01 = Stop)
    enqueueStatusNotification(p, sizeof(p));
}

void FtmsService::notifyStatusTargetInclinationChanged(float targetPct) {
    const int16_t rawTenths = saturatingRoundToInt16(targetPct * 10.0f, 0.0f, 150.0f);
    // Exact FTMS spec: 0x06 = Target Inclination Changed (sint16 LE, 0.1%)
    const uint8_t p[3] = {
        0x06,
        static_cast<uint8_t>(rawTenths & 0xFF),
        static_cast<uint8_t>((rawTenths >> 8) & 0xFF)
    };
    enqueueStatusNotification(p, sizeof(p));
}

void FtmsService::notifyStatusControlLost() {
    const uint8_t p[1] = {0xFF};
    enqueueStatusNotification(p, sizeof(p));
}

bool FtmsService::hasControlOwner() const {
    portENTER_CRITICAL(&mux_);
    const bool owned = (controlOwnerHandle_ != kInvalidConnHandle);
    portEXIT_CRITICAL(&mux_);
    return owned;
}

uint32_t FtmsService::getControlSessionId() const {
    portENTER_CRITICAL(&mux_);
    const uint32_t sid = controlSessionId_;
    portEXIT_CRITICAL(&mux_);
    return sid;
}

bool FtmsService::dequeueControlRequest(FtmsInclineRequest& outReq) {
    if (requestQueue_ == nullptr) return false;
    return xQueueReceive(requestQueue_, &outReq, 0) == pdTRUE;
}

bool FtmsService::postControlResponse(const FtmsControlResponse& resp) {
    if (responseQueue_ == nullptr) return false;
    return xQueueSend(responseQueue_, &resp, 0) == pdTRUE;
}

void FtmsService::handleIndicationStatus(NimBLECharacteristic* pCharacteristic, int status, int code) {
    (void)code;
    if (pCharacteristic != pControlPointChar_) return;
    // NimBLECharacteristicCallbacks::Status: SUCCESS_INDICATE = 1, ERROR_INDICATE_* = 2..4
    if (status != 0) {
        portENTER_CRITICAL(&mux_);
        // Indication transaction completed (ack or error)
        if (procedureInFlight_ && activeProcedureOpcode_ != 0x03) {
            procedureInFlight_ = false;
            activeProcedureReqId_ = 0;
        }
        portEXIT_CRITICAL(&mux_);
    }
}

void FtmsService::handleControlPointWrite(uint16_t connectionHandle, const uint8_t* data, size_t len) {
    if (data == nullptr || len == 0) {
        return;
    }

    const uint8_t opcode = data[0];
    static constexpr uint8_t kResSuccess = 0x01;
    static constexpr uint8_t kResOpCodeNotSupported = 0x02;
    static constexpr uint8_t kResInvalidParameter = 0x03;
    static constexpr uint8_t kResOperationFailed = 0x04;
    static constexpr uint8_t kResControlNotPermitted = 0x05;

    FtmsInclineRequest reqToQueue{};
    bool doQueueIncline = false;

    portENTER_CRITICAL(&mux_);
    if (!state_.initialized) {
        portEXIT_CRITICAL(&mux_);
        return;
    }

    switch (opcode) {
        case 0x00: { // Request Control
            if (controlOwnerHandle_ == kInvalidConnHandle || controlOwnerHandle_ == connectionHandle) {
                if (controlOwnerHandle_ != connectionHandle) {
                    controlSessionId_++;
                    if (controlSessionId_ == 0) controlSessionId_ = 1;
                    procedureInFlight_ = false;
                    activeProcedureReqId_ = 0;
                }
                controlOwnerHandle_ = connectionHandle;
                state_.controlOwnerHandle = connectionHandle;
                state_.controlSessionId = controlSessionId_;
                enqueueIndicationLocked(opcode, kResSuccess, connectionHandle, controlSessionId_);
            } else {
                enqueueIndicationLocked(opcode, kResControlNotPermitted, connectionHandle, controlSessionId_);
            }
            break;
        }
        case 0x01: { // Reset
            if (controlOwnerHandle_ == connectionHandle) {
                const uint32_t oldSession = controlSessionId_;
                controlOwnerHandle_ = kInvalidConnHandle;
                controlSessionId_++;
                if (controlSessionId_ == 0) controlSessionId_ = 1;
                state_.controlOwnerHandle = kInvalidConnHandle;
                state_.controlSessionId = controlSessionId_;
                procedureInFlight_ = false;
                activeProcedureReqId_ = 0;
                // Send indication for the caller that just reset, using new session id bypassed via direct flag?
                // Keep caller's connHandle with current controlSessionId_ so update() delivers Reset ACK.
                enqueueIndicationLocked(opcode, kResSuccess, connectionHandle, oldSession);
                portEXIT_CRITICAL(&mux_);
                notifyStatusReset();
                return;
            } else {
                enqueueIndicationLocked(opcode, kResControlNotPermitted, connectionHandle, controlSessionId_);
            }
            break;
        }
        case 0x03: { // Set Target Inclination (sint16 LE, 0.1% resolution) -> async Core 1 authority
            if (len < 3) {
                enqueueIndicationLocked(opcode, kResInvalidParameter, connectionHandle, controlSessionId_);
            } else if (controlOwnerHandle_ != connectionHandle) {
                enqueueIndicationLocked(opcode, kResControlNotPermitted, connectionHandle, controlSessionId_);
            } else if (procedureInFlight_) {
                enqueueIndicationLocked(opcode, kResOperationFailed, connectionHandle, controlSessionId_);
            } else {
                const int16_t rawTenths = static_cast<int16_t>(
                    static_cast<uint16_t>(data[1]) | (static_cast<uint16_t>(data[2]) << 8)
                );
                const uint32_t reqId = ++nextRequestId_;
                reqToQueue.requestId = (reqId == 0) ? ++nextRequestId_ : reqId;
                reqToQueue.connHandle = connectionHandle;
                reqToQueue.controlSessionId = controlSessionId_;
                reqToQueue.opcode = opcode;
                reqToQueue.rawInclineTenths = rawTenths;
                procedureInFlight_ = true;
                activeProcedureReqId_ = reqToQueue.requestId;
                activeProcedureStartedMs_ = millis();
                activeProcedureConnHandle_ = connectionHandle;
                activeProcedureSessionId_ = controlSessionId_;
                activeProcedureOpcode_ = opcode;
                doQueueIncline = true;
            }
            break;
        }
        case 0x07: // Start or Resume
        case 0x08: // Stop or Pause
        default:
            enqueueIndicationLocked(opcode, kResOpCodeNotSupported, connectionHandle, controlSessionId_);
            break;
    }
    portEXIT_CRITICAL(&mux_);

    if (doQueueIncline) {
        if (requestQueue_ == nullptr || xQueueSend(requestQueue_, &reqToQueue, 0) != pdTRUE) {
            portENTER_CRITICAL(&mux_);
            if (activeProcedureReqId_ == reqToQueue.requestId) {
                procedureInFlight_ = false;
                activeProcedureReqId_ = 0;
            }
            enqueueIndicationLocked(opcode, kResOperationFailed, reqToQueue.connHandle, reqToQueue.controlSessionId);
            portEXIT_CRITICAL(&mux_);
        }
    }
}

size_t FtmsService::packTreadmillData(const ApplicationSnapshot& snapshot, uint8_t* outPayload, size_t maxLen) const {
    if (outPayload == nullptr || maxLen < 4) {
        return 0;
    }

    uint16_t flags = 0; // Bit 0 = 0 (Instantaneous Speed Present, Mandatory)

    // Instantaneous Speed (uint16_t, 0.01 km/h) (Runner-Qualified)
    uint16_t rawSpeed = 0;
    const bool exportSpeedValid = snapshot.runner.runnerSpeedValid &&
                                  std::isfinite(snapshot.runner.runnerSpeedKmh) &&
                                  (snapshot.runner.runnerSpeedKmh >= 0.0f);
    const float exportSpeedKmh = exportSpeedValid ? static_cast<float>(snapshot.runner.runnerSpeedKmh) : 0.0f;
    rawSpeed = saturatingRoundToUint16(exportSpeedKmh * 100.0f);

    // Bit 2: Total Distance (uint24_t, 1 meter) — session-relative when a workout is active
    bool hasDistance = false;
    uint32_t rawDistanceM = 0;
    if (snapshot.sessionActive && std::isfinite(snapshot.sessionValidatedDistanceKm) && snapshot.sessionValidatedDistanceKm >= 0.0) {
        hasDistance = true;
        flags |= (1U << 2);
        rawDistanceM = saturatingRoundToUint24(snapshot.sessionValidatedDistanceKm * 1000.0);
    } else if (snapshot.runner.distanceValid && std::isfinite(snapshot.runner.validatedDistanceKm) && snapshot.runner.validatedDistanceKm >= 0.0) {
        hasDistance = true;
        flags |= (1U << 2);
        rawDistanceM = 0;
    }

    // Bit 3: Inclination & Ramp Angle
    bool hasIncline = false;
    int16_t rawIncline = 0;
    int16_t rawRampAngle = 0;
    if (snapshot.incline.positionTrusted && std::isfinite(snapshot.incline.estimatedInclinePct)) {
        hasIncline = true;
        flags |= (1U << 3);
        rawIncline = saturatingRoundToInt16(snapshot.incline.estimatedInclinePct * 10.0f, -750.0f, 750.0f);
        float grade = snapshot.incline.estimatedInclinePct;
        if (grade < -75.0f) grade = -75.0f;
        if (grade > 75.0f) grade = 75.0f;
        float angleDeg = atanf(grade / 100.0f) * (180.0f / 3.14159265358979323846f);
        rawRampAngle = saturatingRoundToInt16(angleDeg * 10.0f, -750.0f, 750.0f);
    }

    // Bit 4: Elevation Gain (uint16_t positive + uint16_t negative, 0.1 meter resolution)
    bool hasElevationGain = false;
    uint16_t rawPosElevGain = 0;
    constexpr uint16_t rawNegElevGain = 0;
    if (snapshot.sessionActive && std::isfinite(snapshot.sessionElevationMeters) && snapshot.sessionElevationMeters >= 0.0) {
        hasElevationGain = true;
        flags |= (1U << 4);
        rawPosElevGain = saturatingRoundToUint16(static_cast<float>(snapshot.sessionElevationMeters * 10.0));
    }

    // Bit 8: Heart Rate (uint8_t, BPM)
    bool hasHeartRate = false;
    uint8_t rawHeartRate = 0;
    if (snapshot.heartRate.heartRateValid && snapshot.heartRate.heartRateBpm >= 1 && snapshot.heartRate.heartRateBpm <= 255) {
        hasHeartRate = true;
        flags |= (1U << 8);
        rawHeartRate = snapshot.heartRate.heartRateBpm;
    }

    // Bit 10: Elapsed Time (uint16_t, 1 second resolution)
    bool hasElapsedTime = false;
    uint16_t rawElapsedSec = 0;
    if (snapshot.sessionActive) {
        hasElapsedTime = true;
        flags |= (1U << 10);
        const uint32_t sec = snapshot.sessionElapsedTimeMs / 1000U;
        rawElapsedSec = (sec > 65535U) ? 65535U : static_cast<uint16_t>(sec);
    }

    size_t requiredLen = 4 + (hasDistance ? 3 : 0) + (hasIncline ? 4 : 0) +
                         (hasElevationGain ? 4 : 0) + (hasHeartRate ? 1 : 0) + (hasElapsedTime ? 2 : 0);
    if (maxLen < requiredLen) {
        return 0;
    }

    size_t cursor = 0;
    // Flags (2 bytes, little-endian)
    outPayload[cursor++] = static_cast<uint8_t>(flags & 0xFF);
    outPayload[cursor++] = static_cast<uint8_t>((flags >> 8) & 0xFF);

    // Speed (2 bytes, little-endian)
    outPayload[cursor++] = static_cast<uint8_t>(rawSpeed & 0xFF);
    outPayload[cursor++] = static_cast<uint8_t>((rawSpeed >> 8) & 0xFF);

    // Distance (3 bytes, uint24_t, little-endian)
    if (hasDistance) {
        outPayload[cursor++] = static_cast<uint8_t>(rawDistanceM & 0xFF);
        outPayload[cursor++] = static_cast<uint8_t>((rawDistanceM >> 8) & 0xFF);
        outPayload[cursor++] = static_cast<uint8_t>((rawDistanceM >> 16) & 0xFF);
    }

    // Inclination (2 bytes) & Ramp Angle (2 bytes)
    if (hasIncline) {
        outPayload[cursor++] = static_cast<uint8_t>(rawIncline & 0xFF);
        outPayload[cursor++] = static_cast<uint8_t>((rawIncline >> 8) & 0xFF);
        outPayload[cursor++] = static_cast<uint8_t>(rawRampAngle & 0xFF);
        outPayload[cursor++] = static_cast<uint8_t>((rawRampAngle >> 8) & 0xFF);
    }

    // Positive Elevation Gain (2 bytes) & Negative Elevation Gain (2 bytes)
    if (hasElevationGain) {
        outPayload[cursor++] = static_cast<uint8_t>(rawPosElevGain & 0xFF);
        outPayload[cursor++] = static_cast<uint8_t>((rawPosElevGain >> 8) & 0xFF);
        outPayload[cursor++] = static_cast<uint8_t>(rawNegElevGain & 0xFF);
        outPayload[cursor++] = static_cast<uint8_t>((rawNegElevGain >> 8) & 0xFF);
    }

    // Heart Rate (1 byte)
    if (hasHeartRate) {
        outPayload[cursor++] = rawHeartRate;
    }

    // Elapsed Time (2 bytes, little-endian)
    if (hasElapsedTime) {
        outPayload[cursor++] = static_cast<uint8_t>(rawElapsedSec & 0xFF);
        outPayload[cursor++] = static_cast<uint8_t>((rawElapsedSec >> 8) & 0xFF);
    }

    return cursor;
}

size_t FtmsService::packTrainingStatus(const ApplicationSnapshot& snapshot, uint8_t* outPayload, size_t maxLen) const {
    if (outPayload == nullptr || maxLen < 2) {
        return 0;
    }
    uint8_t statusValue = 0x01; // Idle
    if (snapshot.sessionActive && snapshot.sessionState != WorkoutSessionState::Idle) {
        switch (snapshot.currentRole) {
            case StepRole::WARMUP:   statusValue = 0x02; break;
            case StepRole::WORK:     statusValue = 0x04; break;
            case StepRole::REST:     statusValue = 0x05; break;
            case StepRole::COOLDOWN: statusValue = 0x0B; break;
            default:                 statusValue = 0x01; break;
        }
    }
    outPayload[0] = 0x00; // Flags: no string present
    outPayload[1] = statusValue;
    return 2;
}

void FtmsService::update(uint32_t nowMs, const ApplicationSnapshot& snapshot) {
    ::NimBLECharacteristic* localChar = nullptr;
    bool shouldNotify = false;

    portENTER_CRITICAL(&mux_);
    if (!state_.initialized) {
        portEXIT_CRITICAL(&mux_);
        return;
    }

    if (state_.hasTreadmillDataSubscribers &&
        static_cast<uint32_t>(nowMs - lastNotificationMs_) >= kFtmsNotificationIntervalMs) {
        shouldNotify = true;
        localChar = pTreadmillDataChar_;
        lastNotificationMs_ = nowMs;
        state_.lastNotificationMs = nowMs;
    }
    portEXIT_CRITICAL(&mux_);

    if (shouldNotify && localChar != nullptr) {
        uint8_t payload[16]{};
        size_t len = packTreadmillData(snapshot, payload, sizeof(payload));
        if (len >= 4) {
            localChar->setValue(payload, len);
            localChar->notify(true);
        }
    }

    // Training Status (0x2AD3) - notify strictly on value transition
    uint8_t trainingPayload[2]{};
    size_t trainingLen = packTrainingStatus(snapshot, trainingPayload, sizeof(trainingPayload));
    if (trainingLen >= 2) {
        const uint8_t currentStatus = trainingPayload[1];
        ::NimBLECharacteristic* localTrainingChar = nullptr;
        bool shouldNotifyTraining = false;

        portENTER_CRITICAL(&mux_);
        if (currentStatus != lastNotifiedTrainingStatus_) {
            lastNotifiedTrainingStatus_ = currentStatus;
            localTrainingChar = pTrainingStatusChar_;
            if (state_.hasTrainingStatusSubscribers) {
                shouldNotifyTraining = true;
            }
        }
        portEXIT_CRITICAL(&mux_);

        if (localTrainingChar != nullptr) {
            localTrainingChar->setValue(trainingPayload, trainingLen);
            if (shouldNotifyTraining) {
                localTrainingChar->notify(true);
            }
        }
    }

    // 1. Drain Core 1 -> Core 0 FTMS Control Point responses (outside critical section)
    if (responseQueue_ != nullptr) {
        FtmsControlResponse resp{};
        while (xQueueReceive(responseQueue_, &resp, 0) == pdTRUE) {
            portENTER_CRITICAL(&mux_);
            if (procedureInFlight_ && resp.requestId == activeProcedureReqId_) {
                procedureInFlight_ = false;
                activeProcedureReqId_ = 0;
            }
            // Only forward indication if connection AND controlSessionId are still current
            if (state_.initialized &&
                resp.connHandle == controlOwnerHandle_ &&
                resp.controlSessionId == controlSessionId_) {
                enqueueIndicationLocked(resp.opcode, resp.result, resp.connHandle, resp.controlSessionId);
            }
            portEXIT_CRITICAL(&mux_);
        }
    }

    // 2. Enforce outstanding procedure timeout (2.5 s)
    portENTER_CRITICAL(&mux_);
    if (state_.initialized && procedureInFlight_ &&
        static_cast<uint32_t>(nowMs - activeProcedureStartedMs_) >= kProcedureTimeoutMs) {
        const uint16_t tConn = activeProcedureConnHandle_;
        const uint32_t tSess = activeProcedureSessionId_;
        const uint8_t tOp = activeProcedureOpcode_;
        procedureInFlight_ = false;
        activeProcedureReqId_ = 0;
        if (tConn == controlOwnerHandle_ && tSess == controlSessionId_) {
            enqueueIndicationLocked(tOp, 0x04 /* Operation Failed */, tConn, tSess);
        }
    }
    portEXIT_CRITICAL(&mux_);

    // 3. Drain Control Point (0x2AD9) indications strictly outside critical section
    PendingCpIndication indToSend[kMaxPendingIndications]{};
    size_t indCount = 0;
    bool hasCpSub = false;
    uint16_t currentOwner = kInvalidConnHandle;
    uint32_t currentSession = 0;
    ::NimBLECharacteristic* localCpChar = nullptr;

    portENTER_CRITICAL(&mux_);
    if (state_.initialized) {
        localCpChar = pControlPointChar_;
        hasCpSub = state_.hasControlPointSubscribers;
        currentOwner = controlOwnerHandle_;
        currentSession = controlSessionId_;
        while (pendingIndicationCount_ > 0 && indCount < kMaxPendingIndications) {
            indToSend[indCount++] = pendingIndications_[pendingIndicationHead_];
            pendingIndicationHead_ = (pendingIndicationHead_ + 1) % kMaxPendingIndications;
            pendingIndicationCount_--;
        }
    }
    portEXIT_CRITICAL(&mux_);

    if (localCpChar != nullptr && hasCpSub) {
        for (size_t i = 0; i < indCount; ++i) {
            const auto& ind = indToSend[i];
            // Reset (0x01) ACK is allowed for the session that just released control;
            // all other responses require matching current owner & sessionId (or Request Control denial).
            const bool isResetAck = (ind.opcode == 0x01 && ind.result == 0x01);
            const bool isDenial = (ind.result == 0x05 || ind.result == 0x02 || ind.result == 0x03);
            if (!isResetAck && !isDenial &&
                (ind.connHandle != currentOwner || ind.controlSessionId != currentSession)) {
                continue; // Drop stale indication
            }
            const uint8_t resp[3] = {0x80, ind.opcode, ind.result};
            localCpChar->setValue(resp, sizeof(resp));
            localCpChar->indicate(resp, sizeof(resp));
        }
    }

    // 4. Drain Fitness Machine Status (0x2ADA) notifications strictly outside critical section
    PendingStatusNotification statusToSend[kMaxPendingStatus]{};
    size_t statusCount = 0;
    bool hasMsSub = false;
    ::NimBLECharacteristic* localMsChar = nullptr;

    portENTER_CRITICAL(&mux_);
    if (state_.initialized) {
        localMsChar = pMachineStatusChar_;
        hasMsSub = state_.hasMachineStatusSubscribers;
        while (pendingStatusCount_ > 0 && statusCount < kMaxPendingStatus) {
            statusToSend[statusCount++] = pendingStatus_[pendingStatusHead_];
            pendingStatusHead_ = (pendingStatusHead_ + 1) % kMaxPendingStatus;
            pendingStatusCount_--;
        }
    }
    portEXIT_CRITICAL(&mux_);

    if (localMsChar != nullptr && hasMsSub) {
        for (size_t i = 0; i < statusCount; ++i) {
            localMsChar->setValue(statusToSend[i].payload, statusToSend[i].len);
            localMsChar->notify(true);
        }
    }
}

FtmsServerStateDto FtmsService::getState() const {
    portENTER_CRITICAL(&mux_);
    FtmsServerStateDto copy = state_;
    portEXIT_CRITICAL(&mux_);
    return copy;
}

} // namespace stridecontrol

