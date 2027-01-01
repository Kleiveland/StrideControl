#pragma once

#include <cstdint>
#include <cstddef>
#include <freertos/FreeRTOS.h>
#include "../BluetoothTypes/BluetoothTypes.h"
#include "../SettingsService/SettingsServiceTypes.h"
#include "BleManagerTypes.h"
#include "../ApplicationSnapshot/ApplicationSnapshot.h"

// Forward declarations in global namespace
class NimBLEScan;
class NimBLEAdvertisedDevice;
class NimBLEServer;
class NimBLEAdvertising;
struct ble_gap_conn_desc;

namespace stridecontrol {

class BleScanCallbackAdapter;
class BleServerCallbackAdapter;
class RscService;
class FtmsService;
class HeartRateService;

/**
 * @brief Dual-role Bluetooth Low Energy subsystem coordinator.
 *
 * Runs non-blocking on Core 0. Owns adapter lifecycle, GAP roles (Central scan,
 * Peripheral advertise), and coordinates HeartRateClient, FtmsService, and RscService.
 *
 * ==============================================================================
 * STRICT V1 LIFETIME & THREADING CONTRACT:
 * ==============================================================================
 * 1. Lifecycle Serialization:
 *    begin() and end() must be externally serialized (e.g. from the main application
 *    orchestrator lifecycle task on Core 0).
 *
 * 2. Listener Context Lifetime:
 *    - Listener context storage (e.g. HeartRateClient, RscService, FtmsService)
 *      must remain valid until BleManager::end() has returned.
 *    - Runtime destruction of a registered listener context before BleManager::end()
 *      returns is prohibited.
 *    - After BleManager::end() returns, NimBLE callback quiescence is established
 *      and listener contexts may be safely destroyed before or after BleManager itself.
 *
 * 3. Unregister Semantics:
 *    unregisterScanListener() removes future dispatch eligibility only; in-flight
 *    completion on another task/core is not guaranteed.
 *
 * 4. Teardown Calling Context:
 *    BleManager::end() must NEVER be called from within a NimBLE host task callback
 *    or listener callback (deadlock hazard in nimble_port_stop).
 * ==============================================================================
 */
class BleManager {
public:
    BleManager();
    ~BleManager();

    // Non-copyable, non-movable
    BleManager(const BleManager&) = delete;
    BleManager& operator=(const BleManager&) = delete;
    BleManager(BleManager&&) = delete;
    BleManager& operator=(BleManager&&) = delete;

    /**
     * @brief Pre-begin attachment for Peripheral GATT services (RscService, FtmsService, HeartRateService).
     * @param [in] rsc Pointer to RscService instance (or nullptr).
     * @param [in] ftms Pointer to FtmsService instance (or nullptr).
     * @param [in] hrs Pointer to HeartRateService instance (or nullptr).
     * @return true if services attached successfully or idempotently re-supplied; false if called while initialized.
     */
    bool attachServices(RscService* rsc, FtmsService* ftms, HeartRateService* hrs = nullptr);

    bool begin(const BleConfig& config);
    void end();

    void update(uint32_t nowMs);
    void updateServices(uint32_t nowMs, const ApplicationSnapshot& snapshot);
    void updateConfig(const BleConfig& config);

    bool startAdvertising();
    void stopAdvertising();
    void setPausedForOta(bool paused);

    bool registerScanListener(BleScanCallback callback, void* context);
    bool unregisterScanListener(BleScanCallback callback, void* context);

    void setScanProfile(BleScanProfile profile);
    bool startScan(BleScanProfile profile = BleScanProfile::Background);
    void stopScan();

    BleState getState() const;
    BleManagerMetrics getMetrics() const;
    BleCoordinatorInternalState getInternalState() const;

private:
    friend class BleScanCallbackAdapter;
    friend class BleServerCallbackAdapter;

    void handleAdvertisedDevice(::NimBLEAdvertisedDevice* advertisedDevice);
    void handleServerConnect(const ::ble_gap_conn_desc* desc);
    void handleServerDisconnect(const ::ble_gap_conn_desc* desc);
    bool buildAndStartAdvertising();

    struct ScanListenerEntry {
        BleScanCallback callback{nullptr};
        void* context{nullptr};
    };

    mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;

    bool isTransitioningLifecycle_{false};
    bool isShuttingDown_{false};

    RscService* rscService_{nullptr};
    FtmsService* ftmsService_{nullptr};
    HeartRateService* heartRateService_{nullptr};

    ScanListenerEntry scanListeners_[4]{};
    ::NimBLEScan* scan_{nullptr};
    ::NimBLEServer* server_{nullptr};
    ::NimBLEAdvertising* advertising_{nullptr};
    BleScanProfile currentScanProfile_{BleScanProfile::Background};

    BleConfig config_{};
    BleState state_{};
    BleManagerMetrics metrics_{};

    BleCoordinatorInternalState internalState_{
        BleCoordinatorInternalState::Uninitialized
    };

    uint16_t activePeripheralHandles_[kMaxPeripheralConnections]{
        kInvalidConnectionHandle,
        kInvalidConnectionHandle
    };

    uint16_t pendingDisconnects_[kMaxPendingServerDisconnects]{};
    size_t pendingDisconnectCount_{0};
    bool disconnectResyncPending_{false};
    bool advertisingRestartPending_{false};
    bool otaPaused_{false};
    bool otaPausePending_{false};
    bool otaResumePending_{false};

    uint32_t lastUpdateMs_{0};
    uint32_t stateEntryMs_{0};
};

} // namespace stridecontrol
