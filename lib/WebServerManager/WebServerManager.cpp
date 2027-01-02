#include "WebServerManager.h"
#include <WiFi.h>
#include <Wire.h>
#include <LittleFS.h>
#include "FileSystemManager.h"
#include "SettingsService.h"
#include "../DiagnosticsLog/DiagnosticsLog.h"
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include "../CsafeInterface/CsafeTypes.h"
#include "../CsafeInterface/CsafeInterface.h"
#include "../ImuInterface/ImuInterface.h"
#include "SystemManager.h"
#include "../HeartRateClient/HeartRateClient.h"
#include "SpeedSensor.h"
#include "SpeedCalibration.h"
#include "../OtaManager/OtaManager.h"
#include "../SessionSeriesRecorder/SessionSeriesRecorder.h"
#include "generated/webui_assets.h"

#if defined(STRIDECONTROL_TESTBENCH)
#include "TestbenchControlRuntime.h"
#include "VirtualRunnerAdapter.h"
#endif

#include <rom/rtc.h>
#include <esp_heap_caps.h>
#include <esp_system.h>

namespace stridecontrol {

static uint32_t getBootId() {
    static const uint32_t s_bootId = []() {
        uint32_t id = esp_random();
        return id != 0 ? id : 1u;
    }();
    return s_bootId;
}

static const char* getUiTag() {
    return webui::kWebUiBundleHash;
}

class EmbeddedAssetResponse final : public AsyncWebServerResponse {
public:
    // 1 TCP MSS (CONFIG_LWIP_TCP_MSS = 1436) stack copy buffer, with a 2 MSS (2872 B)
    // per-connection in-flight cap so receivers ACK immediately instead of hitting
    // TCP Delayed ACK while still halving lwIP send-buffer RAM vs. stock AsyncProgmemResponse.
    static constexpr size_t kChunkBytes = 1436u;
    static constexpr size_t kMaxInFlightBytes = 2u * kChunkBytes; // 2872 B

    explicit EmbeddedAssetResponse(const webui::EmbeddedAsset& asset)
        : content_(asset.data) {
        _code = 200;
        _contentType = asset.contentType;
        _contentLength = asset.len;
        addHeader("Content-Encoding", "gzip");
        addHeader("ETag", asset.etag);
        addHeader("Cache-Control", asset.cacheControl);
        addHeader("Vary", "Accept-Encoding");
        addHeader("Connection", "close");
    }

    bool _sourceValid() const override { return content_ != nullptr; }

    void _respond(AsyncWebServerRequest* request) override {
        _assembleHead(head_, request->version());
        headOffset_ = 0;
        _state = RESPONSE_HEADERS;
        _ack(request, 0, 0);
    }

    size_t _ack(AsyncWebServerRequest* request, size_t len, uint32_t time) override {
        (void)time;
        if (!_sourceValid()) {
            _state = RESPONSE_FAILED;
            request->client()->close();
            return 0;
        }

        _ackedLength += len;
        if (inFlight_ > len) {
            inFlight_ -= len;
        } else {
            inFlight_ = 0;
        }

        if (_state == RESPONSE_WAIT_ACK) {
            if (_ackedLength >= _writtenLength) {
                _state = RESPONSE_END;
            }
            return 0;
        }

        size_t totalWritten = 0;
        uint8_t buf[kChunkBytes];

        while (inFlight_ < kMaxInFlightBytes &&
               (_state == RESPONSE_HEADERS || _state == RESPONSE_CONTENT)) {
            const size_t space = request->client()->space();
            if (space == 0) {
                break;
            }

            size_t budget = kMaxInFlightBytes - inFlight_;
            if (budget > kChunkBytes) {
                budget = kChunkBytes;
            }
            if (budget > space) {
                budget = space;
            }

            if (_state == RESPONSE_HEADERS) {
                const size_t headRem = head_.length() - headOffset_;
                if (headRem == 0) {
                    head_ = emptyString;
                    headOffset_ = 0;
                    _state = (_contentLength == 0) ? RESPONSE_WAIT_ACK : RESPONSE_CONTENT;
                    continue;
                } else if (budget < headRem) {
                    const size_t written = request->client()->write(head_.c_str() + headOffset_, budget);
                    if (written == 0) {
                        break;
                    }
                    headOffset_ += written;
                    _writtenLength += written;
                    inFlight_ += written;
                    totalWritten += written;
                } else {
                    memcpy(buf, head_.c_str() + headOffset_, headRem);

                    const size_t bodyRem = _contentLength - _sentLength;
                    size_t bodyTake = budget - headRem;
                    if (bodyTake > bodyRem) {
                        bodyTake = bodyRem;
                    }
                    if (bodyTake > 0) {
                        memcpy_P(buf + headRem, content_ + _sentLength, bodyTake);
                    }

                    const size_t toWrite = headRem + bodyTake;
                    const size_t written = request->client()->write(reinterpret_cast<const char*>(buf), toWrite);
                    if (written == 0) {
                        break;
                    }
                    _writtenLength += written;
                    inFlight_ += written;
                    totalWritten += written;
                    if (written < headRem) {
                        headOffset_ += written;
                        break;
                    }
                    head_ = emptyString;
                    headOffset_ = 0;
                    _sentLength += (written - headRem);
                    _state = (_sentLength >= _contentLength) ? RESPONSE_WAIT_ACK : RESPONSE_CONTENT;
                }
            } else if (_state == RESPONSE_CONTENT) {
                const size_t bodyRem = _contentLength - _sentLength;
                if (bodyRem == 0) {
                    _state = RESPONSE_WAIT_ACK;
                    if (_ackedLength >= _writtenLength) {
                        _state = RESPONSE_END;
                    }
                    break;
                }

                const size_t toCopy = (bodyRem < budget) ? bodyRem : budget;
                memcpy_P(buf, content_ + _sentLength, toCopy);

                const size_t written = request->client()->write(reinterpret_cast<const char*>(buf), toCopy);
                if (written == 0) {
                    break;
                }
                _sentLength += written;
                _writtenLength += written;
                inFlight_ += written;
                totalWritten += written;

                if (_sentLength >= _contentLength) {
                    _state = RESPONSE_WAIT_ACK;
                }
            }
        }

        return totalWritten;
    }

private:
    const uint8_t* content_{nullptr};
    String head_{};
    size_t headOffset_{0};
    size_t inFlight_{0};
};

static void serveEmbeddedAsset(AsyncWebServerRequest* request, const webui::EmbeddedAsset& asset) {
    if (request->hasHeader("If-None-Match")) {
        const AsyncWebHeader* inm = request->getHeader("If-None-Match");
        if (inm != nullptr && inm->value() == asset.etag) {
            AsyncWebServerResponse* resp = request->beginResponse(304);
            resp->addHeader("ETag", asset.etag);
            resp->addHeader("Cache-Control", asset.cacheControl);
            request->send(resp);
            return;
        }
    }
    request->send(new EmbeddedAssetResponse(asset));
}

struct PsramJsonAllocator : ArduinoJson::Allocator {
    void* allocate(size_t size) override {
        void* p = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        return p ? p : malloc(size);
    }
    void deallocate(void* pointer) override {
        free(pointer);
    }
    void* reallocate(void* ptr, size_t new_size) override {
        void* p = heap_caps_realloc(ptr, new_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        return p ? p : realloc(ptr, new_size);
    }
};
static PsramJsonAllocator s_psramJsonAllocator;

struct PanicBreadcrumb {
    uint32_t magic;
    uint32_t uptimeSec;
    uint32_t freeHeap;
    uint32_t maxAllocHeap;
    uint8_t csafeState;
    uint8_t sessionState;
    char tag[24];
    char lastHttp[24];
};
static constexpr uint32_t kPanicBreadcrumbMagic = 0x54363131UL; // "T611" (v2 with lastHttp)
static RTC_NOINIT_ATTR PanicBreadcrumb s_rtcBreadcrumb;
static PanicBreadcrumb s_prevBootBreadcrumb{};
static bool s_prevBootBreadcrumbValid = false;
static uint32_t s_lastLoggedLowHeap = 15000u;

static void recordBreadcrumbHttp(const char* label) {
    if (label == nullptr) return;
    strncpy(s_rtcBreadcrumb.lastHttp, label, sizeof(s_rtcBreadcrumb.lastHttp) - 1);
    s_rtcBreadcrumb.lastHttp[sizeof(s_rtcBreadcrumb.lastHttp) - 1] = '\0';
}

static void checkLowHeapWatermark(const char* context) {
    const uint32_t curMin = ESP.getMinFreeHeap();
    if (curMin < s_lastLoggedLowHeap) {
        s_lastLoggedLowHeap = curMin;
        DiagnosticsLog::instance().addEntryf(
            "[HeapLow] new min_free=%u free=%u max_alloc=%u ctx=%s",
            static_cast<unsigned>(curMin),
            static_cast<unsigned>(ESP.getFreeHeap()),
            static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
            context ? context : "?");
    }
}

static esp_reset_reason_t s_bootResetReason = ESP_RST_UNKNOWN;
static int s_bootResetCode = 0;
static const char* s_bootResetReasonName = "UNKNOWN";
static bool s_bootResetReasonCaptured = false;

static void captureBootResetReason() {
    if (s_bootResetReasonCaptured) return;
    s_bootResetReasonCaptured = true;

    if (s_rtcBreadcrumb.magic == kPanicBreadcrumbMagic) {
        s_prevBootBreadcrumb = s_rtcBreadcrumb;
        s_prevBootBreadcrumb.tag[sizeof(s_prevBootBreadcrumb.tag) - 1] = '\0';
        s_prevBootBreadcrumb.lastHttp[sizeof(s_prevBootBreadcrumb.lastHttp) - 1] = '\0';
        s_prevBootBreadcrumbValid = true;
    }

    s_bootResetReason = esp_reset_reason();
    s_bootResetCode = static_cast<int>(s_bootResetReason);

    switch (s_bootResetReason) {
        case ESP_RST_POWERON:    s_bootResetReasonName = "POWERON"; break;
        case ESP_RST_EXT:        s_bootResetReasonName = "EXT_PIN"; break;
        case ESP_RST_SW:         s_bootResetReasonName = "SW"; break;
        case ESP_RST_PANIC:      s_bootResetReasonName = "PANIC"; break;
        case ESP_RST_INT_WDT:    s_bootResetReasonName = "INT_WDT"; break;
        case ESP_RST_TASK_WDT:   s_bootResetReasonName = "TASK_WDT"; break;
        case ESP_RST_WDT:        s_bootResetReasonName = "OTHER_WDT"; break;
        case ESP_RST_DEEPSLEEP:  s_bootResetReasonName = "DEEPSLEEP"; break;
        case ESP_RST_BROWNOUT:   s_bootResetReasonName = "BROWNOUT"; break;
        case ESP_RST_SDIO:       s_bootResetReasonName = "SDIO"; break;
        case ESP_RST_UNKNOWN:
        default: {
            RESET_REASON rtcReason = rtc_get_reset_reason(0);
            s_bootResetCode = static_cast<int>(rtcReason);
            if (rtcReason == POWERON_RESET) {
                s_bootResetReasonName = "POWERON";
            } else if (rtcReason == RTC_SW_SYS_RESET || rtcReason == RTC_SW_CPU_RESET) {
                s_bootResetReasonName = "SW";
            } else if (rtcReason == RTCWDT_BROWN_OUT_RESET) {
                s_bootResetReasonName = "BROWNOUT";
            } else if (rtcReason == TG0WDT_SYS_RESET || rtcReason == RTCWDT_SYS_RESET || rtcReason == TG0WDT_CPU_RESET || rtcReason == RTCWDT_CPU_RESET || rtcReason == RTCWDT_RTC_RESET || rtcReason == SUPER_WDT_RESET) {
                s_bootResetReasonName = "INT_WDT";
            } else if (rtcReason == TG1WDT_SYS_RESET || rtcReason == TG1WDT_CPU_RESET) {
                s_bootResetReasonName = "TASK_WDT";
            } else if (rtcReason == USB_UART_CHIP_RESET || rtcReason == USB_JTAG_CHIP_RESET) {
                s_bootResetReasonName = "USB";
            } else {
                s_bootResetReasonName = "UNKNOWN";
            }
            break;
        }
    }
}

const char* resetReasonToString(esp_reset_reason_t reason) {
    switch (reason) {
        case ESP_RST_POWERON:    return "POWERON";
        case ESP_RST_EXT:        return "EXT_PIN";
        case ESP_RST_SW:         return "SW";
        case ESP_RST_PANIC:      return "PANIC";
        case ESP_RST_INT_WDT:    return "INT_WDT";
        case ESP_RST_TASK_WDT:   return "TASK_WDT";
        case ESP_RST_WDT:        return "OTHER_WDT";
        case ESP_RST_DEEPSLEEP:  return "DEEPSLEEP";
        case ESP_RST_BROWNOUT:   return "BROWNOUT";
        case ESP_RST_SDIO:       return "SDIO";
        case ESP_RST_UNKNOWN:
        default:                 return "UNKNOWN";
    }
}

esp_reset_reason_t getBootResetReason() {
    captureBootResetReason();
    return s_bootResetReason;
}

int getBootResetCode() {
    captureBootResetReason();
    return s_bootResetCode;
}

const char* getBootResetReasonName() {
    captureBootResetReason();
    return s_bootResetReasonName;
}

void updatePanicBreadcrumb(uint32_t uptimeSec, uint32_t freeHeap, uint32_t maxAllocHeap,
                           uint8_t csafeState, uint8_t sessionState, const char* tag) {
    captureBootResetReason();
    s_rtcBreadcrumb.magic = kPanicBreadcrumbMagic;
    s_rtcBreadcrumb.uptimeSec = uptimeSec;
    s_rtcBreadcrumb.freeHeap = freeHeap;
    s_rtcBreadcrumb.maxAllocHeap = maxAllocHeap;
    s_rtcBreadcrumb.csafeState = csafeState;
    s_rtcBreadcrumb.sessionState = sessionState;
    if (tag) {
        strncpy(s_rtcBreadcrumb.tag, tag, sizeof(s_rtcBreadcrumb.tag) - 1);
        s_rtcBreadcrumb.tag[sizeof(s_rtcBreadcrumb.tag) - 1] = '\0';
    } else {
        s_rtcBreadcrumb.tag[0] = '\0';
    }
    checkLowHeapWatermark(tag ? tag : "loop");
}

namespace {

struct HttpBodyBuffer {
    size_t capacity;
    size_t received;
    uint8_t* data() { return reinterpret_cast<uint8_t*>(this + 1); }
    const uint8_t* data() const { return reinterpret_cast<const uint8_t*>(this + 1); }
};

const char* inclineCommissioningPhaseToString(InclineCommissioningPhase phase) {
    switch (phase) {
        case InclineCommissioningPhase::Idle: return "Idle";
        case InclineCommissioningPhase::Homing: return "Homing";
        case InclineCommissioningPhase::HomedSettled: return "HomedSettled";
        case InclineCommissioningPhase::MeasuringPoint: return "MeasuringPoint";
        case InclineCommissioningPhase::Complete: return "Complete";
        case InclineCommissioningPhase::Failed: return "Failed";
        case InclineCommissioningPhase::TimedOut: return "TimedOut";
        case InclineCommissioningPhase::Aborted: return "Aborted";
        default: return "Unknown";
    }
}

void handleRequestBodyChunk(AsyncWebServerRequest* request,
                            uint8_t* data,
                            size_t len,
                            size_t index,
                            size_t total,
                            size_t maxLimit,
                            const char* payloadTooLargeJson) {
    if (request == nullptr) {
        return;
    }

    // If an error response was already staged (e.g. 413 or 400 on an earlier chunk), ignore subsequent chunks
    if (request->getResponse() != nullptr) {
        return;
    }

    // Contract 2: Validate non-null data pointer for non-empty fragment
    if (len > 0 && data == nullptr) {
        if (request->_tempObject) {
            free(request->_tempObject);
            request->_tempObject = nullptr;
        }
        request->send(400, "application/json", "{\"error\":\"Null data fragment pointer\"}");
        return;
    }

    if (index == 0) {
        // Contract 3: Handle repeated index == 0 deterministically
        if (request->_tempObject != nullptr) {
            free(request->_tempObject);
            request->_tempObject = nullptr;
            request->send(400, "application/json", "{\"error\":\"Duplicate initial body fragment\"}");
            return;
        }

        // Contract 6 & 8: Enforce maximum body size & defensive integer overflow guard
        if (total > maxLimit || total > (SIZE_MAX - sizeof(HttpBodyBuffer) - 1)) {
            request->send(413, "application/json", payloadTooLargeJson);
            return;
        }

        // Zero-length bodies do not require buffer allocation
        if (total == 0) {
            return;
        }

        void* mem = malloc(sizeof(HttpBodyBuffer) + total + 1);
        if (!mem) {
            request->send(500, "application/json", "{\"error\":\"Memory allocation failed\"}");
            return;
        }

        HttpBodyBuffer* buf = static_cast<HttpBodyBuffer*>(mem);
        buf->capacity = total;
        buf->received = 0;
        buf->data()[total] = '\0';
        request->_tempObject = buf;
    }

    HttpBodyBuffer* buf = static_cast<HttpBodyBuffer*>(request->_tempObject);
    if (!buf) {
        // Allocation failed or was rejected on index == 0
        return;
    }

    // Contract 4: Enforce stable total length on subsequent chunks
    if (index > 0 && total != buf->capacity) {
        free(buf);
        request->_tempObject = nullptr;
        request->send(400, "application/json", "{\"error\":\"Inconsistent total body length\"}");
        return;
    }

    // Contract 1: Strictly contiguous fragment assembly
    if (index != buf->received) {
        free(buf);
        request->_tempObject = nullptr;
        request->send(400, "application/json", "{\"error\":\"Non-contiguous body fragment\"}");
        return;
    }

    // Contract 2: Validate remaining capacity using subtraction
    if (len > (buf->capacity - buf->received)) {
        free(buf);
        request->_tempObject = nullptr;
        request->send(400, "application/json", "{\"error\":\"Body fragment exceeds declared capacity\"}");
        return;
    }

    if (len > 0) {
        memcpy(buf->data() + index, data, len);
        buf->received += len;
    }
}

} // anonymous namespace

WebServerManager::WebServerManager(uint16_t port)
    : server_(port) {}

WebServerManager::~WebServerManager() {
    end();
}

void WebServerManager::attachCommandStager(IControlCommandStager* commandStager) {
    commandStager_ = commandStager;
}

void WebServerManager::attachSystemManager(SystemManager* systemManager) {
    systemManager_ = systemManager;
}

void WebServerManager::attachHeartRateClient(HeartRateClient* hrClient) {
    hrClient_ = hrClient;
}

void WebServerManager::attachSpeedSensor(SpeedSensor* speedSensor) {
    speedSensor_ = speedSensor;
}

void WebServerManager::attachSeriesRecorder(SessionSeriesRecorder* seriesRecorder) {
    seriesRecorder_ = seriesRecorder;
}

#if defined(STRIDECONTROL_TESTBENCH)
void WebServerManager::attachSimulatorRuntime(TestbenchControlRuntime* simRuntime) {
    simRuntime_ = simRuntime;
    commandStager_ = simRuntime;
    if (simRuntime != nullptr && speedSensor_ == nullptr) {
        speedSensor_ = &simRuntime->getSpeedSensor();
    }
}
#endif

bool WebServerManager::begin(const ITelemetryProvider* telemetryProvider, IControlCommandStager* commandStager) {
    if (running_) {
        return true;
    }

    telemetryProvider_ = telemetryProvider;
    if (commandStager != nullptr) {
        commandStager_ = commandStager;
    }
    registerRoutes();
    server_.begin();
    running_ = true;
    Serial.println("[WebServerManager] HTTP server started on port 80.");
    return true;
}

void WebServerManager::end() {
    if (running_) {
        server_.end();
        running_ = false;
        Serial.println("[WebServerManager] HTTP server stopped.");
    }
}

class OtaLockGuardHandler : public AsyncWebHandler {
public:
    bool canHandle(AsyncWebServerRequest* request) const override {
        if (!OtaManager::instance().isOtaInProgress() || request == nullptr) {
            return false;
        }
        const String& url = request->url();
        const WebRequestMethodComposite m = request->method();
        if (url.startsWith("/api/v1/control/")) return true;
        if (url.startsWith("/api/v1/commissioning/")) return true;
        if (url.startsWith("/api/v1/settings") && m != HTTP_GET) return true;
        if (url == "/api/v1/history" && m == HTTP_POST) return true;
        if (url == "/api/v1/backup/restore" && m == HTTP_POST) return true;
        return false;
    }

    void handleRequest(AsyncWebServerRequest* request) override {
        request->send(409, "application/json", "{\"error\":\"ota_in_progress\"}");
    }

    void handleBody(AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) override {
        (void)request; (void)data; (void)len; (void)index; (void)total;
    }
};

struct OtaRequestCtx {
    bool rejected = false;
    int httpStatus = 200;
    const char* errorCode = "";
    const char* errorMessage = "";
};

void WebServerManager::registerRoutes() {
    // 0. Centralized OTA lock guard (blocks control, commissioning, settings writes, history & backup restore with 409)
    server_.addHandler(new OtaLockGuardHandler());

    // POST /api/v1/ota/firmware — Raw binary Wi-Fi OTA (curl --data-binary @firmware.bin, no open CORS)
    server_.on(
        "/api/v1/ota/firmware",
        HTTP_POST,
        [](AsyncWebServerRequest* request) {
            OtaRequestCtx* ctx = static_cast<OtaRequestCtx*>(request->_tempObject);
            if (ctx == nullptr) {
                const String tok = request->hasHeader("X-OTA-Token") ? request->header("X-OTA-Token") : String();
                const int tokStatus = OtaManager::instance().validateToken(tok.c_str());
                if (tokStatus != 200) {
                    const char* err = (tokStatus == 503) ? "{\"error\":\"ota_token_not_configured\"}" : "{\"error\":\"unauthorized\"}";
                    request->send(tokStatus, "application/json", err);
                    return;
                }
                request->send(400, "application/json", "{\"error\":\"empty_body\"}");
                return;
            }
            if (ctx->rejected) {
                char buf[192];
                snprintf(buf, sizeof(buf), "{\"error\":\"%s\",\"message\":\"%s\"}",
                         ctx->errorCode ? ctx->errorCode : "rejected",
                         ctx->errorMessage ? ctx->errorMessage : "");
                request->send(ctx->httpStatus, "application/json", buf);
                return;
            }
            const OtaChunkResult fin = OtaManager::instance().handleFinish(request);
            if (fin.ok) {
                request->send(200, "application/json", "{\"status\":\"ok\",\"rebooting\":true}");
            } else {
                char buf[192];
                snprintf(buf, sizeof(buf), "{\"error\":\"%s\",\"message\":\"%s\"}",
                         fin.errorCode ? fin.errorCode : "finish_failed",
                         fin.errorMessage ? fin.errorMessage : "");
                request->send(fin.httpStatus, "application/json", buf);
            }
        },
        nullptr,
        [](AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
            OtaRequestCtx* ctx = static_cast<OtaRequestCtx*>(request->_tempObject);
            if (index == 0) {
                ctx = new OtaRequestCtx();
                request->_tempObject = ctx;
                request->onDisconnect([request]() {
                    OtaManager::instance().handleDisconnect(request);
                    OtaRequestCtx* c = static_cast<OtaRequestCtx*>(request->_tempObject);
                    if (c != nullptr) {
                        delete c;
                        request->_tempObject = nullptr;
                    }
                });

                const String tok = request->hasHeader("X-OTA-Token") ? request->header("X-OTA-Token") : String();
                const int tokStatus = OtaManager::instance().validateToken(tok.c_str());
                if (tokStatus != 200) {
                    ctx->rejected = true;
                    ctx->httpStatus = tokStatus;
                    ctx->errorCode = (tokStatus == 503) ? "ota_token_not_configured" : "unauthorized";
                    ctx->errorMessage = (tokStatus == 503) ? "OTA_TOKEN not configured in secrets.h" : "Invalid X-OTA-Token";
                    return;
                }
            }
            if (ctx == nullptr || ctx->rejected) {
                return; // Drain remaining body chunks cleanly without touching OTA lock or flash
            }
            const OtaChunkResult res = OtaManager::instance().handleChunk(request, data, len, index, total);
            if (!res.ok) {
                ctx->rejected = true;
                ctx->httpStatus = res.httpStatus;
                ctx->errorCode = res.errorCode;
                ctx->errorMessage = res.errorMessage;
            }
        }
    );

    // GET /api/v1/telemetry
    auto telemetryHandler = [this](AsyncWebServerRequest* request) {
        if (telemetryProvider_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"Telemetry provider not configured\"}");
            return;
        }

        TelemetryReport report{};
        if (!telemetryProvider_->getTelemetry(report)) {
            request->send(503, "application/json", "{\"error\":\"Failed to acquire telemetry\"}");
            return;
        }

        JsonDocument doc(&s_psramJsonAllocator);
        doc["bootId"] = getBootId();
        doc["uiTag"] = getUiTag();
        doc["timestampMs"] = report.timestampMs;
        doc["authority"] = report.authority;
        doc["connectionWarningActive"] = report.connectionWarningActive;
        doc["estopActive"] = report.estopActive;
        doc["settingsRevision"] = SettingsService::instance().getSettingsRevision();

        BleInclineUiState bleIncState = BleInclineUiState::Off;
        float bleIncTarget = 0.0f;
        bool bleIncHasTarget = false;
        if (commandStager_ != nullptr) {
            commandStager_->getBleInclineTelemetry(bleIncState, bleIncTarget, bleIncHasTarget);
        }
        const char* bleIncStateStr = (bleIncState == BleInclineUiState::Active)
            ? "active"
            : (bleIncState == BleInclineUiState::Overridden ? "overridden" : "off");
        doc["ble_incline_state"] = bleIncStateStr;
        if (bleIncHasTarget) {
            doc["ble_incline_target"] = bleIncTarget;
        } else {
            doc["ble_incline_target"] = nullptr;
        }

        JsonObject speed = doc["speed"].to<JsonObject>();
        speed["kmh"] = report.actualSpeedKmh;
        speed["runnerKmh"] = report.runnerSpeedKmh;
        speed["beltDistanceKm"] = report.beltDistanceKm;

        JsonObject incline = doc["incline"].to<JsonObject>();
        incline["pct"] = report.actualInclinePct;
        incline["moving"] = report.inclineMoving;
        incline["positionTrusted"] = report.inclinePositionTrusted;

        JsonObject runner = doc["runner"].to<JsonObject>();
        runner["distanceKm"] = report.runnerDistanceKm;
        runner["speedKmh"] = report.runnerSpeedKmh;
        runner["cadenceSpm"] = report.runnerCadenceSpm;
        runner["cadenceValid"] = report.runnerCadenceValid;
        runner["presence"] = report.runnerPresence;
        runner["distancePauseReason"] = report.runnerDistancePauseReason;

        JsonObject imu = doc["imu"].to<JsonObject>();
        imu["relativeAngleDeg"] = report.imuRelativeAngleDeg;
        imu["deckAngleValid"] = report.imuDeckAngleValid;
        imu["dataValid"] = report.imuDataValid;

        JsonObject session = doc["session"].to<JsonObject>();
        session["state"] = report.sessionState;
        session["isEmergencyStopped"] = report.isEmergencyStopped;
        session["stepIndex"] = report.stepIndex;
        session["stepRemainingMs"] = report.stepRemainingMs;
        session["stepElapsedMs"] = report.stepElapsedMs;
        session["elapsedTimeMs"] = report.totalElapsedTimeMs;
        session["totalElevationMeters"] = report.totalElevationMeters;
        session["totalValidatedDistanceKm"] = report.totalValidatedDistanceKm;
        session["activeUserId"] = report.activeUserId;
        session["hasActiveUser"] = report.hasActiveUser;
        session["currentRole"] = stepRoleName(report.currentRole);
        session["hasUpcomingDragStep"] = report.hasUpcomingDragStep;
        session["stepTargetSpeedKmh"] = report.stepTargetSpeedKmh;
        session["stepSetIncline"] = report.stepSetIncline;
        session["hasSpeedTarget"] = report.hasSpeedTarget;
        session["hasInclineTarget"] = report.hasInclineTarget;
        session["avgHeartRateBpm"] = report.avgHeartRateBpm;
        session["maxHeartRateBpm"] = report.maxHeartRateBpm;
        session["maxSpeedKmh"] = report.maxSpeedKmh;
        session["heartRateEverValid"] = report.heartRateEverValid;
        session["workoutId"] = report.workoutId;
        session["totalStepCount"] = report.totalStepCount;
        session["stepProgressFraction"] = report.stepProgressFraction;
        session["speedAdjustmentPromptActive"] = report.speedAdjustmentPromptActive;
        session["suggestedSpeedDeltaKmh"] = report.suggestedSpeedDeltaKmh;
        session["speedAdjustmentPromptExpiresMs"] = report.speedAdjustmentPromptExpiresMs;
        session["rampPreFireActive"] = report.rampPreFireActive;
        session["awaitingRestartSpeed"] = report.awaitingRestartSpeed;
        session["rampPreFireSpeedChanging"] = report.rampPreFireSpeedChanging;
        session["rampPreFireInclineChanging"] = report.rampPreFireInclineChanging;
        session["rampCancelable"] = report.rampCancelable;
        session["continuationWindowActive"] = report.continuationWindowActive;
        session["continuationWindowRemainingMs"] = report.continuationWindowRemainingMs;
        session["completionAutoFinalizeRemainingMs"] = report.completionAutoFinalizeRemainingMs;
        JsonArray actualDurations = session["actualStepDurationsMs"].to<JsonArray>();
        for (uint8_t i = 0; i < report.stepIndex && i < MAX_EXPANDED_WORKOUT_STEPS; ++i) {
            actualDurations.add(report.actualStepDurationsMs[i]);
        }

        if (report.hasManualPrefix && report.manualDurationMs > 0) {
            JsonObject manSeg = session["manualSegment"].to<JsonObject>();
            manSeg["durationMs"] = report.manualDurationMs;
            JsonArray manProf = manSeg["profile"].to<JsonArray>();
            for (size_t s = 0; s < SPEED_PROFILE_SAMPLES_PER_STEP; ++s) {
                manProf.add(report.manualSpeedProfile[s]);
            }
        }

        JsonArray activeProf = session["activeStepProfile"].to<JsonArray>();
        for (size_t s = 0; s < SPEED_PROFILE_SAMPLES_PER_STEP; ++s) {
            activeProf.add(report.activeStepSpeedProfile[s]);
        }

        JsonArray completedProfiles = session["completedStepProfiles"].to<JsonArray>();
        for (uint8_t i = 0; i < report.completedStepProfilesCount && i < MAX_COMPLETED_STEP_PROFILES; ++i) {
            JsonArray stepProf = completedProfiles.add<JsonArray>();
            for (size_t s = 0; s < SPEED_PROFILE_SAMPLES_PER_STEP; ++s) {
                stepProf.add(report.completedStepProfiles[i][s]);
            }
        }

        JsonObject hr = doc["heartRate"].to<JsonObject>();
        hr["bpm"] = report.heartRateBpm;
        hr["valid"] = report.heartRateValid;
        hr["connected"] = report.heartRateConnected;

        JsonObject csafe = doc["csafe"].to<JsonObject>();
        csafe["machineState"] = csafeMachineStateName(report.csafe.qualifiedState);
        csafe["rawStateByte"] = report.csafe.rawStateByte;
        csafe["online"] = report.csafe.online;
        csafe["linkStatus"] = csafeLinkStatusName(report.csafe.linkStatus);
        csafe["fresh"] = report.csafe.machineStateFresh;

        MaintenanceConfig m = SettingsService::instance().getCachedMaintenanceConfig();
        JsonObject maintenance = doc["maintenance"].to<JsonObject>();
        maintenance["distanceMeters"] = report.maintenanceDistanceMeters;
        maintenance["timeSeconds"] = report.maintenanceTimeSeconds;
        maintenance["savePending"] = report.maintenanceSavePending;
        maintenance["lastLubricationDate"] = m.lastLubricationDate;
        maintenance["lastLubricationTimeSeconds"] = m.lastLubricationTimeSeconds;
        maintenance["lubricationIntervalHours"] = m.lubricationIntervalHours;
        maintenance["lubricationIntervalDays"] = m.lubricationIntervalDays;

        bool due = false;
        if (m.lastLubricationDate[0] != '\0') {
            const uint64_t curTimeSec = std::max(report.maintenanceTimeSeconds, m.totalTimeSeconds);
            const uint64_t lastTimeSec = m.lastLubricationTimeSeconds;
            const uint32_t hoursSince = (curTimeSec >= lastTimeSec) ? static_cast<uint32_t>((curTimeSec - lastTimeSec) / 3600) : 0;
            if (m.lubricationIntervalHours > 0 && hoursSince >= m.lubricationIntervalHours) {
                due = true;
            }
            time_t now = time(nullptr);
            if (!due && now > 1700000000 && m.lubricationIntervalDays > 0) {
                static char s_cachedLubDate[16]{};
                static time_t s_cachedLubTime = static_cast<time_t>(-1);
                if (strncmp(s_cachedLubDate, m.lastLubricationDate, sizeof(s_cachedLubDate)) != 0) {
                    strncpy(s_cachedLubDate, m.lastLubricationDate, sizeof(s_cachedLubDate) - 1);
                    s_cachedLubDate[sizeof(s_cachedLubDate) - 1] = '\0';
                    s_cachedLubTime = static_cast<time_t>(-1);
                    int y = 0, mon = 0, d = 0;
                    if (sscanf(s_cachedLubDate, "%d-%d-%d", &y, &mon, &d) == 3) {
                        struct tm tmService {};
                        tmService.tm_year = y - 1900;
                        tmService.tm_mon = mon - 1;
                        tmService.tm_mday = d;
                        s_cachedLubTime = mktime(&tmService);
                    }
                }
                if (s_cachedLubTime != static_cast<time_t>(-1) && now >= s_cachedLubTime) {
                    uint32_t elapsedDays = static_cast<uint32_t>((now - s_cachedLubTime) / 86400);
                    if (elapsedDays >= m.lubricationIntervalDays) {
                        due = true;
                    }
                }
            }
        }
        maintenance["lubricationDue"] = due;

        doc["elapsedTimeMs"] = report.totalElapsedTimeMs;
        doc["targetSpeedKmh"] = report.targetSpeedKmh;
        doc["targetInclinePct"] = report.targetInclinePct;
        doc["hasSpeedTarget"] = report.hasSpeedTarget;
        doc["hasInclineTarget"] = report.hasInclineTarget;
        doc["speedAdjustState"] = (report.speedAdjustState != nullptr) ? report.speedAdjustState : "idle";
        doc["inclineAdjustState"] = (report.inclineAdjustState != nullptr) ? report.inclineAdjustState : "idle";
        doc["droppedEvents"] = report.droppedEventsCount;

        // Physical macro-button observation (Proposal B)
        doc["physicalButtonCount"] = report.physicalButtonCount;
        if (report.lastPhysicalButtonName != nullptr) {
            JsonObject physBtn = doc["lastPhysicalButton"].to<JsonObject>();
            physBtn["button"] = report.lastPhysicalButtonName;
            physBtn["action"] = report.lastPhysicalButtonAction;
            physBtn["timestampMs"] = report.lastPhysicalButtonTimestampMs;
            physBtn["durationMs"] = report.lastPhysicalButtonDurationMs;
        }

        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        stream->addHeader("Access-Control-Allow-Origin", "*");
        stream->addHeader("Cache-Control", "no-cache");
        serializeJson(doc, *stream);
        request->send(stream);
    };

    server_.on("/api/v1/telemetry", HTTP_GET, telemetryHandler);

    // GET /api/health
    server_.on("/api/health", HTTP_GET, [](AsyncWebServerRequest* request) {
        JsonDocument doc;

        doc["status"] = "OK";

#if defined(STRIDECONTROL_TESTBENCH)
        doc["board"] = "XIAO_ESP32S3";
#else
        doc["board"] = "ESP32-S3-N16R8";
#endif

        doc["uptime_s"] = static_cast<uint32_t>(millis() / 1000UL);
        doc["free_heap"] = ESP.getFreeHeap();
        doc["min_free_heap"] = ESP.getMinFreeHeap();
        doc["max_alloc_heap"] = static_cast<uint32_t>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        doc["free_psram"] = ESP.getFreePsram();
        doc["wifi_rssi"] = WiFi.RSSI();
        doc["reset_reason"] = getBootResetReasonName();
        doc["reset_code"] = getBootResetCode();
        if (s_prevBootBreadcrumbValid) {
            JsonObject prev = doc["prev_boot"].to<JsonObject>();
            prev["uptime_s"] = s_prevBootBreadcrumb.uptimeSec;
            prev["free_heap"] = s_prevBootBreadcrumb.freeHeap;
            prev["max_alloc_heap"] = s_prevBootBreadcrumb.maxAllocHeap;
            prev["csafe_state"] = s_prevBootBreadcrumb.csafeState;
            prev["session_state"] = s_prevBootBreadcrumb.sessionState;
            prev["tag"] = s_prevBootBreadcrumb.tag;
            prev["last_http"] = s_prevBootBreadcrumb.lastHttp;
        }

        TaskHandle_t ctrlTask = xTaskGetHandle("TbControlTask");
        if (!ctrlTask) {
            ctrlTask = xTaskGetHandle("ControlRuntime");
        }
        if (ctrlTask) {
            doc["control_task_stack_hwm"] = static_cast<uint32_t>(uxTaskGetStackHighWaterMark(ctrlTask));
        } else {
            doc["control_task_stack_hwm"] = 0;
        }

        JsonObject tasksHwm = doc["tasks_stack_hwm"].to<JsonObject>();
        const char* taskNames[] = {
            "TbControlTask", "ControlRuntime", "TbBleTask", "BleLifecycle",
            "AppOrchestrator", "ConsoleBuzzer", "ConsolePanel", "ConsoleCommand",
            "async_tcp", "loopTask"
        };
        for (const char* name : taskNames) {
            TaskHandle_t th = xTaskGetHandle(name);
            if (th) {
                tasksHwm[name] = static_cast<uint32_t>(uxTaskGetStackHighWaterMark(th));
            }
        }

        const OtaHealthInfo otaInfo = OtaManager::instance().getHealthInfo();
        JsonObject ota = doc["ota"].to<JsonObject>();
        ota["target_id"] = otaInfo.targetId;
        ota["running_partition"] = otaInfo.runningPartition;
        ota["img_state"] = otaInfo.imgState;
        ota["in_progress"] = otaInfo.inProgress;
        ota["allowed"] = otaInfo.allowed;
        ota["deny_reason"] = otaInfo.denyReason;
        ota["last_result"] = otaInfo.lastResult;
        ota["last_error"] = otaInfo.lastError;
        ota["max_write_ms"] = otaInfo.maxWriteMs;
        ota["min_heap"] = otaInfo.minHeap;
        ota["fw_build"] = otaInfo.fwBuild;
        ota["webui_hash"] = webui::kWebUiBundleHash;

        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        stream->addHeader("Access-Control-Allow-Origin", "*");
        serializeJson(doc, *stream);
        request->send(stream);
    });





    // Captive portal / OS connectivity-check probes
    server_.on("/generate_204", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->send(204);
    });
    server_.on("/gen_204", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->send(204);
    });
    server_.on("/hotspot-detect.html", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->send(200, "text/html", "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>");
    });
    server_.on("/library/test/success.html", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->send(200, "text/html", "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>");
    });
    server_.on("/connecttest.txt", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->send(200, "text/plain", "Microsoft Connect Test");
    });
    server_.on("/ncsi.txt", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->send(200, "text/plain", "Microsoft NCSI");
    });

    // GET /api/settings: Buffer and stream current system settings JSON
    server_.on("/api/settings", HTTP_GET, [](AsyncWebServerRequest* request) {
        const SystemSettings* settings = SettingsService::instance().getActiveSettings();
        String output;
        output.reserve(16384);
        if (settings) {
            SettingsService::serializeSettingsJson(*settings, output);
        } else {
            output = "{}";
        }
        AsyncWebServerResponse* response = request->beginResponse(200, "application/json", output);
        response->addHeader("Access-Control-Allow-Origin", "*");
        response->addHeader("Cache-Control", "no-cache");
        request->send(response);
    });

    // POST /api/settings: Atomic validation and persistence
    server_.on(
        "/api/settings",
        HTTP_POST,
        [](AsyncWebServerRequest* request) {
            if (request->getResponse() != nullptr) {
                if (request->_tempObject) {
                    free(request->_tempObject);
                    request->_tempObject = nullptr;
                }
                return;
            }

            if (!request->_tempObject) {
                request->send(400, "application/json", "{\"error\":\"Missing request body\"}");
                return;
            }

            auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
            if (buffer->received == 0) {
                free(buffer);
                request->_tempObject = nullptr;
                request->send(400, "application/json", "{\"error\":\"Empty payload\"}");
                return;
            }

            if (buffer->received != buffer->capacity) {
                free(buffer);
                request->_tempObject = nullptr;
                request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
                return;
            }

            SystemSettingsPtr candidate = makeSystemSettings();
            if (!candidate) {
                free(buffer);
                request->_tempObject = nullptr;
                request->send(500, "application/json", "{\"error\":\"Memory allocation failed\"}");
                return;
            }

            char errBuf[128] = {};
            bool parseOk = SettingsService::deserializeSettingsJson(
                buffer->data(), buffer->received, *candidate, errBuf, sizeof(errBuf)
            );

            free(buffer);
            request->_tempObject = nullptr;

            if (!parseOk) {
                JsonDocument errDoc;
                errDoc["error"] = errBuf[0] != '\0' ? errBuf : "Invalid JSON payload or schema validation failed";
                AsyncResponseStream* stream = request->beginResponseStream("application/json");
                stream->setCode(400);
                stream->addHeader("Access-Control-Allow-Origin", "*");
                serializeJson(errDoc, *stream);
                request->send(stream);
                return;
            }

            // Preserve preferredHrMac server-side if incoming candidate has it empty,
            // preventing general settings saves (speed/incline/workouts) from clobbering HR pairing.
            const SystemSettings* active = SettingsService::instance().getActiveSettings();
            if (active != nullptr) {
                for (size_t u = 0; u < MAX_USERS; ++u) {
                    if (candidate->users[u].preferredHrMac[0] == '\0' && active->users[u].preferredHrMac[0] != '\0') {
                        strncpy(candidate->users[u].preferredHrMac, active->users[u].preferredHrMac, sizeof(candidate->users[u].preferredHrMac) - 1);
                        candidate->users[u].preferredHrMac[sizeof(candidate->users[u].preferredHrMac) - 1] = '\0';
                    }
                }
            }

            bool saveOk = SettingsService::instance().updateSystemSettings(*candidate, errBuf, sizeof(errBuf));
            if (!saveOk) {
                JsonDocument errDoc;
                errDoc["error"] = errBuf[0] != '\0' ? errBuf : "Failed to persist settings";
                AsyncResponseStream* stream = request->beginResponseStream("application/json");
                stream->setCode(500);
                stream->addHeader("Access-Control-Allow-Origin", "*");
                serializeJson(errDoc, *stream);
                request->send(stream);
                return;
            }

            request->send(200, "application/json", "{\"status\":\"OK\"}");
        },
        nullptr,
        [](AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
            handleRequestBodyChunk(request, data, len, index, total, 32768, "{\"error\":\"Payload too large (max 32KB)\"}");
        }
    );

    // Static Web-UI assets served zero-copy from gzipped PROGMEM arrays in firmware.
    // LittleFS is strictly reserved for persistent user data (history, settings, users, backups).
    for (size_t i = 0; i < webui::kAssetCount; ++i) {
        const webui::EmbeddedAsset* asset = &webui::kAssets[i];
#if !defined(STRIDECONTROL_TESTBENCH)
        if (strcmp(asset->uri, "/simulator.html") == 0) {
            continue;
        }
#endif
        server_.on(asset->uri, HTTP_GET, [asset](AsyncWebServerRequest* request) {
            serveEmbeddedAsset(request, *asset);
        });
        if (strcmp(asset->uri, "/index.html") == 0) {
            server_.on("/", HTTP_GET, [asset](AsyncWebServerRequest* request) {
                serveEmbeddedAsset(request, *asset);
            });
        }
    }

    server_.on("/commissioning.html", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->redirect("/service.html");
    });

#if !defined(STRIDECONTROL_TESTBENCH)
    // Block simulator UI from serving in production firmware
    server_.on("/simulator.html", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->send(404, "text/plain", "Not Found");
    });
#endif

    // -------------------------------------------------------------------------
    // Control Command API Routes (Producer interface into ControlTask queue)
    // -------------------------------------------------------------------------
    auto quickstartHandler = [this](AsyncWebServerRequest* request) {
        if (commandStager_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        ControlCommand cmd{};
        cmd.type = ControlCommandType::QuickStart;
        cmd.timestampMs = millis();
        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/control/quickstart", HTTP_POST, quickstartHandler);

    auto stopHandler = [this](AsyncWebServerRequest* request) {
        if (commandStager_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        ControlCommand cmd{};
        cmd.type = ControlCommandType::Stop;
        cmd.timestampMs = millis();
        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/control/stop", HTTP_POST, stopHandler);

    auto pauseHandler = [this](AsyncWebServerRequest* request) {
        if (commandStager_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        ControlCommand cmd{};
        cmd.type = ControlCommandType::Pause;
        cmd.timestampMs = millis();
        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/control/pause", HTTP_POST, pauseHandler);

    auto resumeHandler = [this](AsyncWebServerRequest* request) {
        if (commandStager_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        ControlCommand cmd{};
        cmd.type = ControlCommandType::Resume;
        cmd.timestampMs = millis();
        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/control/resume", HTTP_POST, resumeHandler);

    auto finalizeHandler = [this](AsyncWebServerRequest* request) {
        if (commandStager_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        ControlCommand cmd{};
        cmd.type = ControlCommandType::FinalizeWorkout;
        cmd.timestampMs = millis();
        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/control/workout/finalize", HTTP_POST, finalizeHandler);

    server_.on(
        "/api/v1/control/workout/cutdrag",
        HTTP_POST,
        [this](AsyncWebServerRequest* request) {
            if (commandStager_ == nullptr) {
                request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
                return;
            }
            ControlCommand cmd{};
            cmd.timestampMs = millis();
            cmd.type = ControlCommandType::CutDrag;
            if (commandStager_->stageCommand(cmd)) {
                request->send(200, "application/json", "{\"status\":\"queued\"}");
            } else {
                request->send(503, "application/json", "{\"error\":\"queue_full\"}");
            }
        }
    );

    server_.on(
        "/api/v1/control/workout/skiptodrag",
        HTTP_POST,
        [this](AsyncWebServerRequest* request) {
            if (commandStager_ == nullptr) {
                request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
                return;
            }
            ControlCommand cmd{};
            cmd.timestampMs = millis();
            cmd.type = ControlCommandType::SkipToNextDrag;
            if (commandStager_->stageCommand(cmd)) {
                request->send(200, "application/json", "{\"status\":\"queued\"}");
            } else {
                request->send(503, "application/json", "{\"error\":\"queue_full\"}");
            }
        }
    );

    auto cancelRampHandler = [this](AsyncWebServerRequest* request) {
        if (commandStager_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        bool cancelable = false;
        if (commandStager_ != nullptr) {
            cancelable = commandStager_->isRampCancelable();
        } else if (telemetryProvider_ != nullptr) {
            TelemetryReport report{};
            if (telemetryProvider_->getTelemetry(report)) {
                cancelable = report.rampCancelable;
            }
        }
        if (!cancelable) {
            request->send(409, "application/json", "{\"error\":\"No cancelable ramp\"}");
            return;
        }
        ControlCommand cmd{};
        cmd.timestampMs = millis();
        cmd.type = ControlCommandType::CancelRamp;
        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/control/workout/cancelramp", HTTP_POST, cancelRampHandler);

    server_.on(
        "/api/v1/system/reboot",
        HTTP_POST,
        [](AsyncWebServerRequest* request) {
            DiagnosticsLog::instance().addEntry("[System] Reboot requested via /api/v1/system/reboot");
            request->send(200, "application/json", "{\"status\":\"rebooting\"}");
            xTaskCreate(
                [](void*) {
                    vTaskDelay(pdMS_TO_TICKS(350));
                    ESP.restart();
                    vTaskDelete(nullptr);
                },
                "sys_reboot",
                2048,
                nullptr,
                1,
                nullptr
            );
        }
    );

    server_.on(
        "/api/v1/control/workout/extendrest",
        HTTP_POST,
        [this](AsyncWebServerRequest* request) {
            if (commandStager_ == nullptr) {
                request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
                return;
            }
            ControlCommand cmd{};
            cmd.timestampMs = millis();
            cmd.type = ControlCommandType::ExtendRest;
            if (commandStager_->stageCommand(cmd)) {
                request->send(200, "application/json", "{\"status\":\"queued\"}");
            } else {
                request->send(503, "application/json", "{\"error\":\"queue_full\"}");
            }
        }
    );

    server_.on(
        "/api/v1/control/workout/extendcooldown",
        HTTP_POST,
        [this](AsyncWebServerRequest* request) {
            if (commandStager_ == nullptr) {
                request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
                return;
            }
            ControlCommand cmd{};
            cmd.timestampMs = millis();
            cmd.type = ControlCommandType::ExtendCooldown;
            if (commandStager_->stageCommand(cmd)) {
                request->send(200, "application/json", "{\"status\":\"queued\"}");
            } else {
                request->send(503, "application/json", "{\"error\":\"queue_full\"}");
            }
        }
    );

    server_.on(
        "/api/v1/control/workout/continuemanual",
        HTTP_POST,
        [this](AsyncWebServerRequest* request) {
            if (commandStager_ == nullptr) {
                request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
                return;
            }
            ControlCommand cmd{};
            cmd.timestampMs = millis();
            cmd.type = ControlCommandType::ContinueAsManual;
            if (commandStager_->stageCommand(cmd)) {
                request->send(200, "application/json", "{\"status\":\"queued\"}");
            } else {
                request->send(503, "application/json", "{\"error\":\"queue_full\"}");
            }
        }
    );

    server_.on(
        "/api/v1/control/workout/acceptspeedshift",
        HTTP_POST,
        [this](AsyncWebServerRequest* request) {
            if (commandStager_ == nullptr) {
                request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
                return;
            }
            ControlCommand cmd{};
            cmd.timestampMs = millis();
            cmd.type = ControlCommandType::AcceptSpeedShift;
            if (commandStager_->stageCommand(cmd)) {
                request->send(200, "application/json", "{\"status\":\"queued\"}");
            } else {
                request->send(503, "application/json", "{\"error\":\"queue_full\"}");
            }
        }
    );

    server_.on(
        "/api/v1/control/workout/rejectspeedshift",
        HTTP_POST,
        [this](AsyncWebServerRequest* request) {
            if (commandStager_ == nullptr) {
                request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
                return;
            }
            ControlCommand cmd{};
            cmd.timestampMs = millis();
            cmd.type = ControlCommandType::RejectSpeedShift;
            if (commandStager_->stageCommand(cmd)) {
                request->send(200, "application/json", "{\"status\":\"queued\"}");
            } else {
                request->send(503, "application/json", "{\"error\":\"queue_full\"}");
            }
        }
    );

    auto commandBodyBuffer = [](AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
        handleRequestBodyChunk(request, data, len, index, total, 2048, "{\"error\":\"Payload too large\"}");
    };

    auto speedHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            return;
        }

        if (commandStager_ == nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        bool hasTarget = false;
        float targetSpeed = 0.0f;
        bool hasDelta = false;
        float deltaSpeed = 0.0f;

        if (request->_tempObject) {
            auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
            if (buffer->received != buffer->capacity) {
                free(buffer);
                request->_tempObject = nullptr;
                request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
                return;
            }
            if (buffer->received > 0) {
                JsonDocument doc;
                DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
                if (!err) {
                    if (doc["speed"].is<JsonVariantConst>()) {
                        hasTarget = true;
                        targetSpeed = doc["speed"].as<float>();
                    } else if (doc["delta"].is<JsonVariantConst>()) {
                        hasDelta = true;
                        deltaSpeed = doc["delta"].as<float>();
                    } else if (doc["deltaSpeed"].is<JsonVariantConst>()) {
                        hasDelta = true;
                        deltaSpeed = doc["deltaSpeed"].as<float>();
                    }
                }
            }
            free(buffer);
            request->_tempObject = nullptr;
        }
        if (!hasTarget && !hasDelta) {
            if (request->hasParam("speed")) {
                hasTarget = true;
                targetSpeed = request->getParam("speed")->value().toFloat();
            } else if (request->hasParam("delta")) {
                hasDelta = true;
                deltaSpeed = request->getParam("delta")->value().toFloat();
            } else if (request->hasParam("deltaSpeed")) {
                hasDelta = true;
                deltaSpeed = request->getParam("deltaSpeed")->value().toFloat();
            }
        }

        if (!hasTarget && !hasDelta) {
            request->send(400, "application/json", "{\"error\":\"Missing speed or delta parameter\"}");
            return;
        }

        ControlCommand cmd{};
        cmd.timestampMs = millis();
        if (hasTarget) {
            cmd.type = ControlCommandType::SetSpeed;
            cmd.data.target.speedKmh = targetSpeed;
        } else {
            cmd.type = ControlCommandType::StepSpeed;
            cmd.data.stepSpeed.deltaSpeedKmh = deltaSpeed;
        }

        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/control/speed", HTTP_POST, speedHandler, nullptr, commandBodyBuffer);

    // POST /api/v1/control/button - virtual keyboard key injection (Proposal A)
    auto buttonHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) { free(request->_tempObject); request->_tempObject = nullptr; }
            return;
        }
        if (commandStager_ == nullptr) {
            if (request->_tempObject) { free(request->_tempObject); request->_tempObject = nullptr; }
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        char btnBuf[32] = {};
        if (request->_tempObject) {
            auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
            if (buffer->received == buffer->capacity && buffer->received > 0) {
                JsonDocument doc;
                if (!deserializeJson(doc, buffer->data(), buffer->received)) {
                    const char* parsed = doc["button"] | "";
                    if (parsed[0] != '\0') {
                        strncpy(btnBuf, parsed, sizeof(btnBuf) - 1);
                        btnBuf[sizeof(btnBuf) - 1] = '\0';
                    }
                }
            }
            free(buffer);
            request->_tempObject = nullptr;
        }
        if (btnBuf[0] == '\0' && request->hasParam("button")) {
            const AsyncWebParameter* p = request->getParam("button");
            if (p != nullptr) {
                strncpy(btnBuf, p->value().c_str(), sizeof(btnBuf) - 1);
                btnBuf[sizeof(btnBuf) - 1] = '\0';
            }
        }
        if (btnBuf[0] == '\0') {
            request->send(400, "application/json", "{\"error\":\"missing button parameter\"}");
            return;
        }
        const char* btnStr = btnBuf;
        ButtonId btnId = ButtonId::Unknown;
        if      (strcmp(btnStr, "Num0")           == 0) btnId = ButtonId::Num0;
        else if (strcmp(btnStr, "Num1")           == 0) btnId = ButtonId::Num1;
        else if (strcmp(btnStr, "Num2")           == 0) btnId = ButtonId::Num2;
        else if (strcmp(btnStr, "Num3")           == 0) btnId = ButtonId::Num3;
        else if (strcmp(btnStr, "Num4")           == 0) btnId = ButtonId::Num4;
        else if (strcmp(btnStr, "Num5")           == 0) btnId = ButtonId::Num5;
        else if (strcmp(btnStr, "Num6")           == 0) btnId = ButtonId::Num6;
        else if (strcmp(btnStr, "Num7")           == 0) btnId = ButtonId::Num7;
        else if (strcmp(btnStr, "Num8")           == 0) btnId = ButtonId::Num8;
        else if (strcmp(btnStr, "Num9")           == 0) btnId = ButtonId::Num9;
        else if (strcmp(btnStr, "Enter")          == 0) btnId = ButtonId::Enter;
        else if (strcmp(btnStr, "Clear")          == 0) btnId = ButtonId::Clear;
        else if (strcmp(btnStr, "InstantSpeed")   == 0) btnId = ButtonId::InstantSpeed;
        else if (strcmp(btnStr, "InstantIncline") == 0) btnId = ButtonId::InstantIncline;
        else if (strcmp(btnStr, "SpeedPlus")      == 0) btnId = ButtonId::SpeedPlus;
        else if (strcmp(btnStr, "SpeedMinus")     == 0) btnId = ButtonId::SpeedMinus;
        if (btnId == ButtonId::Unknown) {
            request->send(400, "application/json", "{\"error\":\"unknown_button\"}");
            return;
        }
        ControlCommand cmd{};
        cmd.type = ControlCommandType::PressButton;
        cmd.timestampMs = millis();
        cmd.data.pressButton.button = btnId;
        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/control/button", HTTP_POST, buttonHandler, nullptr, commandBodyBuffer);

    auto workoutSelectHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            return;
        }

        if (commandStager_ == nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        bool hasUserId = false;
        uint8_t userId = 0;
        bool hasWorkoutId = false;
        uint16_t workoutId = 0;

        if (request->_tempObject) {
            auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
            if (buffer->received != buffer->capacity) {
                free(buffer);
                request->_tempObject = nullptr;
                request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
                return;
            }
            if (buffer->received > 0) {
                JsonDocument doc;
                DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
                if (!err) {
                    if (doc["userId"].is<JsonVariantConst>()) {
                        hasUserId = true;
                        userId = doc["userId"].as<uint8_t>();
                    }
                    if (doc["workoutId"].is<JsonVariantConst>()) {
                        hasWorkoutId = true;
                        workoutId = doc["workoutId"].as<uint16_t>();
                    }
                }
            }
            free(buffer);
            request->_tempObject = nullptr;
        }

        if (!hasUserId || !hasWorkoutId) {
            request->send(400, "application/json", "{\"error\":\"Missing userId or workoutId\"}");
            return;
        }

        const SystemSettings* current = SettingsService::instance().getActiveSettings();
        if (current != nullptr) {
            SystemSettingsPtr candidate = makeSystemSettings();
            if (candidate) {
                *candidate = *current;
                int userIdx = -1;
                for (size_t i = 0; i < MAX_USERS; ++i) {
                    if (candidate->users[i].id == userId) {
                        userIdx = static_cast<int>(i);
                        break;
                    }
                }
                if (userIdx >= 0) {
                    UserProfile& user = candidate->users[userIdx];
                    int targetWorkoutIdx = -1;
                    uint32_t maxLastUsed = 0;
                    for (size_t i = 0; i < user.workoutCount; ++i) {
                        if (user.workouts[i].id == workoutId) {
                            targetWorkoutIdx = static_cast<int>(i);
                        }
                        if (user.workouts[i].lastUsedTimestamp > maxLastUsed) {
                            maxLastUsed = user.workouts[i].lastUsedTimestamp;
                        }
                    }
                    if (targetWorkoutIdx >= 0) {
                        user.workouts[targetWorkoutIdx].lastUsedTimestamp = maxLastUsed + 1;
                        user.selectedWorkoutId = workoutId;
                        char errBuf[128] = {};
                        if (SettingsService::instance().updateSystemSettings(*candidate, errBuf, sizeof(errBuf))) {
                            SettingsService::instance().commitUsersJson();
                        }
                    }
                }
            }
        }

        ControlCommand cmd{};
        cmd.timestampMs = millis();
        cmd.type = ControlCommandType::ArmWorkout;
        cmd.data.arm.userId = userId;
        cmd.data.arm.workoutId = workoutId;

        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/control/workout/select", HTTP_POST, workoutSelectHandler, nullptr, commandBodyBuffer);
    server_.on("/api/settings/workout/select", HTTP_POST, workoutSelectHandler, nullptr, commandBodyBuffer);
    server_.on("/api/v1/settings/workout/select", HTTP_POST, workoutSelectHandler, nullptr, commandBodyBuffer);

    auto workoutSaveHandler = [this](AsyncWebServerRequest* request) {
            if (request->getResponse() != nullptr) {
                if (request->_tempObject) { free(request->_tempObject); request->_tempObject = nullptr; }
                return;
            }
            if (!request->_tempObject) {
                request->send(400, "application/json", "{\"error\":\"Missing body\"}");
                return;
            }
            auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
            if (buffer->received != buffer->capacity) {
                free(buffer);
                request->_tempObject = nullptr;
                request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
                return;
            }
            JsonDocument doc;
            DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
            free(buffer);
            request->_tempObject = nullptr;

            if (err || !doc["userId"].is<JsonVariantConst>() || !doc["workout"].is<JsonVariantConst>()) {
                request->send(400, "application/json", "{\"error\":\"Invalid or missing userId/workout\"}");
                return;
            }

            const uint8_t userId = doc["userId"].as<uint8_t>();
            JsonObjectConst wObj = doc["workout"].as<JsonObjectConst>();

            const SystemSettings* current = SettingsService::instance().getActiveSettings();
            if (current == nullptr) {
                request->send(500, "application/json", "{\"error\":\"Settings unavailable\"}");
                return;
            }
            SystemSettingsPtr candidate = makeSystemSettings();
            if (!candidate) {
                request->send(500, "application/json", "{\"error\":\"Memory allocation failed\"}");
                return;
            }
            *candidate = *current;

            // Find the target user by id
            int userIdx = -1;
            for (size_t i = 0; i < MAX_USERS; ++i) {
                if (candidate->users[i].id == userId) { userIdx = static_cast<int>(i); break; }
            }
            if (userIdx < 0) {
                request->send(404, "application/json", "{\"error\":\"User not found\"}");
                return;
            }
            UserProfile& user = candidate->users[userIdx];

            // Parse the incoming workout JSON into a WorkoutDefinition
            WorkoutDefinition parsed{};
            const uint16_t incomingId = wObj["id"] | static_cast<uint16_t>(0);
            const char* wName = wObj["name"] | "";
            strncpy(parsed.name, wName, sizeof(parsed.name) - 1);
            parsed.name[sizeof(parsed.name) - 1] = '\0';

            uint32_t maxLastUsed = 0;
            for (size_t i = 0; i < user.workoutCount; ++i) {
                if (user.workouts[i].lastUsedTimestamp > maxLastUsed) {
                    maxLastUsed = user.workouts[i].lastUsedTimestamp;
                }
            }
            parsed.lastUsedTimestamp = maxLastUsed + 1;

            JsonArrayConst segArr = wObj["segments"].as<JsonArrayConst>();
            parsed.segmentCount = std::min(segArr.size(), MAX_SEGMENTS_PER_WORKOUT);
            for (size_t sIdx = 0; sIdx < parsed.segmentCount; ++sIdx) {
                JsonObjectConst segObj = segArr[sIdx];
                WorkoutSegment& seg = parsed.segments[sIdx];
                seg.id = segObj["id"] | static_cast<uint16_t>(sIdx + 1);
                seg.type = parseSegmentType(segObj["type"] | "SINGLE_STEP");
                seg.repetitions = segObj["repetitions"] | 1;
                seg.startSpeedKmh = segObj["startSpeedKmh"] | 0.0f;
                seg.speedProgressionPerRepKmh = segObj["speedProgressionPerRepKmh"] | 0.0f;

                JsonArrayConst stArr = segObj["steps"].as<JsonArrayConst>();
                seg.stepCount = std::min(stArr.size(), MAX_STEPS_PER_GROUP);
                for (size_t stIdx = 0; stIdx < seg.stepCount; ++stIdx) {
                    JsonObjectConst stObj = stArr[stIdx];
                    WorkoutStep& st = seg.steps[stIdx];
                    st.id = stObj["id"] | static_cast<uint16_t>(stIdx + 1);
                    st.role = parseStepRole(stObj["role"] | "WORK");
                    st.durationType = parseDurationType(stObj["durationType"] | "TIME_SECONDS");
                    st.durationValue = stObj["durationValue"] | 0;
                    st.speedMode = parseSpeedMode(stObj["speedMode"] | "FIXED");
                    st.targetSpeedKmh = stObj["targetSpeedKmh"] | 0.0f;
                    if (stObj["speedProgressionPerRepKmh"].is<float>() && st.role == StepRole::WORK) {
                        st.speedProgressionPerRepKmh = stObj["speedProgressionPerRepKmh"].as<float>();
                        st.hasSpeedProgression = true;
                    } else {
                        st.speedProgressionPerRepKmh = 0.0f;
                        st.hasSpeedProgression = false;
                    }
                    st.targetInclinePct = stObj["targetInclinePct"] | 0;
                    st.setIncline = stObj["setIncline"] | false;
                }
            }

            // Find-or-append by id; assign a new id if this is a brand-new workout
            int targetSlot = -1;
            uint16_t maxExistingId = 0;
            for (size_t i = 0; i < user.workoutCount; ++i) {
                if (incomingId != 0 && user.workouts[i].id == incomingId) { targetSlot = static_cast<int>(i); }
                if (user.workouts[i].id > maxExistingId) { maxExistingId = user.workouts[i].id; }
            }
            if (targetSlot < 0) {
                if (user.workoutCount >= MAX_WORKOUTS_PER_USER) {
                    request->send(409, "application/json", "{\"error\":\"Workout limit reached\"}");
                    return;
                }
                targetSlot = static_cast<int>(user.workoutCount);
                user.workoutCount++;
                parsed.id = (incomingId != 0) ? incomingId : (maxExistingId + 1);
            } else {
                parsed.id = incomingId;
            }
            user.workouts[targetSlot] = parsed;

            char errBuf[128] = {};
            if (SettingsService::instance().updateSystemSettings(*candidate, errBuf, sizeof(errBuf))) {
                const bool saved = SettingsService::instance().commitUsersJson();
                if (saved) {
                    JsonDocument respDoc;
                    respDoc["status"] = "saved";
                    respDoc["workoutId"] = parsed.id;
                    String resp;
                    serializeJson(respDoc, resp);
                    request->send(200, "application/json", resp);
                } else {
                    request->send(500, "application/json", "{\"error\":\"failed_to_persist_json\"}");
                }
            } else {
                JsonDocument respDoc;
                respDoc["error"] = errBuf[0] ? errBuf : "Validation or persistence failed";
                String resp;
                serializeJson(respDoc, resp);
                request->send(400, "application/json", resp);
            }
    };
    auto workoutBodyBuffer = [](AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
        handleRequestBodyChunk(request, data, len, index, total, 4096, "{\"error\":\"Payload too large\"}");
    };
    auto workoutDeleteHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) { free(request->_tempObject); request->_tempObject = nullptr; }
            return;
        }
        if (!request->_tempObject) {
            request->send(400, "application/json", "{\"error\":\"Missing body\"}");
            return;
        }
        auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
        if (buffer->received != buffer->capacity) {
            free(buffer);
            request->_tempObject = nullptr;
            request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
            return;
        }
        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
        free(buffer);
        request->_tempObject = nullptr;

        if (err || !doc["userId"].is<JsonVariantConst>() || !doc["workoutId"].is<JsonVariantConst>()) {
            request->send(400, "application/json", "{\"error\":\"Invalid or missing userId/workoutId\"}");
            return;
        }

        const uint8_t userId = doc["userId"].as<uint8_t>();
        const uint16_t workoutId = doc["workoutId"].as<uint16_t>();

        if (telemetryProvider_ != nullptr) {
            TelemetryReport report{};
            if (telemetryProvider_->getTelemetry(report)) {
                if (strcmp(report.sessionState, "Running") == 0) {
                    request->send(409, "application/json", "{\"error\":\"Session running\"}");
                    return;
                }
            }
        }
#if defined(STRIDECONTROL_TESTBENCH)
        if (simRuntime_ != nullptr && simRuntime_->getTelemetry(millis()).sessionSnapshot.state == WorkoutSessionState::Running) {
            request->send(409, "application/json", "{\"error\":\"Session running\"}");
            return;
        }
#endif

        const SystemSettings* current = SettingsService::instance().getActiveSettings();
        if (current == nullptr) {
            request->send(500, "application/json", "{\"error\":\"Settings unavailable\"}");
            return;
        }
        SystemSettingsPtr candidate = makeSystemSettings();
        if (!candidate) {
            request->send(500, "application/json", "{\"error\":\"Memory allocation failed\"}");
            return;
        }
        *candidate = *current;

        int userIdx = -1;
        for (size_t i = 0; i < MAX_USERS; ++i) {
            if (candidate->users[i].id == userId) {
                userIdx = static_cast<int>(i);
                break;
            }
        }
        if (userIdx < 0) {
            request->send(404, "application/json", "{\"error\":\"User not found\"}");
            return;
        }
        UserProfile& user = candidate->users[userIdx];

        int workoutIdx = -1;
        for (size_t i = 0; i < user.workoutCount; ++i) {
            if (user.workouts[i].id == workoutId) {
                workoutIdx = static_cast<int>(i);
                break;
            }
        }
        if (workoutIdx < 0) {
            request->send(404, "application/json", "{\"error\":\"Workout not found\"}");
            return;
        }

        for (size_t i = static_cast<size_t>(workoutIdx); i + 1 < user.workoutCount; ++i) {
            user.workouts[i] = user.workouts[i + 1];
        }
        if (user.workoutCount > 0) {
            user.workouts[user.workoutCount - 1] = WorkoutDefinition{};
            user.workoutCount--;
        }

        const uint16_t fallbackId = (user.workoutCount > 0) ? user.workouts[0].id : 0;
        if (user.selectedWorkoutId == workoutId) {
            user.selectedWorkoutId = fallbackId;
        }
        for (size_t r = 0; r < user.recentWorkoutIds.size(); ++r) {
            if (user.recentWorkoutIds[r] == workoutId) {
                user.recentWorkoutIds[r] = fallbackId;
            }
        }
        if (user.recentWorkoutIds[1] == user.recentWorkoutIds[0]) {
            user.recentWorkoutIds[1] = 0;
        }

        char errBuf[128] = {};
        if (SettingsService::instance().updateSystemSettings(*candidate, errBuf, sizeof(errBuf))) {
            const bool saved = SettingsService::instance().commitUsersJson();
            if (saved) {
                JsonDocument respDoc;
                respDoc["status"] = "deleted";
                respDoc["workoutId"] = workoutId;
                String resp;
                serializeJson(respDoc, resp);
                request->send(200, "application/json", resp);
            } else {
                request->send(500, "application/json", "{\"error\":\"failed_to_persist_json\"}");
            }
        } else {
            JsonDocument respDoc;
            respDoc["error"] = errBuf[0] ? errBuf : "Validation or persistence failed";
            String resp;
            serializeJson(respDoc, resp);
            request->send(400, "application/json", resp);
        }
    };
    server_.on("/api/v1/settings/workout/delete", HTTP_POST, workoutDeleteHandler, nullptr, workoutBodyBuffer);
    server_.on("/api/v1/workouts/delete", HTTP_POST, workoutDeleteHandler, nullptr, workoutBodyBuffer);
    server_.on("/api/settings/workout/delete", HTTP_POST, workoutDeleteHandler, nullptr, workoutBodyBuffer);

    server_.on("/api/v1/settings/workout", HTTP_POST, workoutSaveHandler, nullptr, workoutBodyBuffer);
    server_.on("/api/v1/workouts/save", HTTP_POST, workoutSaveHandler, nullptr, workoutBodyBuffer);

    auto historyBodyBuffer = [](AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
        if (total > 8192) {
            if (index == 0) {
                request->send(400, "application/json", "{\"error\":\"Payload too large (max 8192 bytes)\"}");
            }
            return;
        }
        handleRequestBodyChunk(request, data, len, index, total, 8192, "{\"error\":\"Payload too large\"}");
    };

    auto historyPostHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) { free(request->_tempObject); request->_tempObject = nullptr; }
            return;
        }
        if (!request->_tempObject) {
            request->send(400, "application/json", "{\"error\":\"Missing body\"}");
            return;
        }
        auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
        if (buffer->received != buffer->capacity || buffer->received > 8192) {
            free(buffer);
            request->_tempObject = nullptr;
            request->send(400, "application/json", "{\"error\":\"Payload too large or incomplete\"}");
            return;
        }

        if (telemetryProvider_ != nullptr) {
            TelemetryReport report{};
            if (telemetryProvider_->getTelemetry(report)) {
                if (strcmp(report.sessionState, "Running") == 0) {
                    free(buffer);
                    request->_tempObject = nullptr;
                    request->send(409, "application/json", "{\"error\":\"Session running\"}");
                    return;
                }
            }
        }
#if defined(STRIDECONTROL_TESTBENCH)
        if (simRuntime_ != nullptr && simRuntime_->getTelemetry(millis()).sessionSnapshot.state == WorkoutSessionState::Running) {
            free(buffer);
            request->_tempObject = nullptr;
            request->send(409, "application/json", "{\"error\":\"Session running\"}");
            return;
        }
#endif

        recordBreadcrumbHttp("POST /history");
        JsonDocument incomingDoc(&s_psramJsonAllocator);
        DeserializationError err = deserializeJson(incomingDoc, buffer->data(), buffer->received);
        free(buffer);
        request->_tempObject = nullptr;

        if (err || !incomingDoc["userId"].is<uint8_t>() || !incomingDoc["entry"].is<JsonObject>()) {
            request->send(400, "application/json", "{\"error\":\"Invalid request body\"}");
            return;
        }

        const uint8_t userId = incomingDoc["userId"].as<uint8_t>();
        JsonObject incomingEntry = incomingDoc["entry"].as<JsonObject>();
        const char* entryId = incomingEntry["id"] | "";
        if (strlen(entryId) == 0) {
            request->send(400, "application/json", "{\"error\":\"Missing entry id\"}");
            return;
        }

        char path[32];
        snprintf(path, sizeof(path), "/hist_%u.json", userId);
        char tmpPath[32];
        snprintf(tmpPath, sizeof(tmpPath), "/hist_%u.json.tmp", userId);

        JsonDocument existingDoc(&s_psramJsonAllocator);
        if (LittleFS.exists(path)) {
            File f = LittleFS.open(path, "r");
            if (!f) {
                request->send(500, "application/json", "{\"error\":\"Failed to open existing history\"}");
                return;
            }
            DeserializationError existErr = deserializeJson(existingDoc, f);
            f.close();
            if (existErr || !existingDoc.is<JsonArray>() || existingDoc.overflowed()) {
                request->send(500, "application/json", "{\"error\":\"Existing history corrupted or overflowed\"}");
                return;
            }
        }

        struct HistoryEntryRef {
            double startedAt;
            bool isIncoming;
            size_t existingIndex;
            HistoryEntryRef(double sa, bool inc, size_t idx)
                : startedAt(sa), isIncoming(inc), existingIndex(idx) {}
        };
        std::vector<HistoryEntryRef> entries;

        double incomingStartedAt = incomingEntry["startedAt"] | 0.0;
        entries.push_back({incomingStartedAt, true, 0});

        if (existingDoc.is<JsonArray>()) {
            JsonArrayConst arr = existingDoc.as<JsonArrayConst>();
            for (size_t i = 0; i < arr.size(); ++i) {
                JsonObjectConst e = arr[i];
                const char* id = e["id"] | "";
                if (strcmp(id, entryId) != 0) {
                    double sa = e["startedAt"] | 0.0;
                    entries.push_back({sa, false, i});
                }
            }
        }

        std::stable_sort(entries.begin(), entries.end(), [](const HistoryEntryRef& a, const HistoryEntryRef& b) {
            return a.startedAt > b.startedAt;
        });

        JsonDocument outDoc(&s_psramJsonAllocator);
        JsonArray outArr = outDoc.to<JsonArray>();
        JsonArrayConst existingArr = existingDoc.as<JsonArrayConst>();

        for (size_t i = 0; i < entries.size() && i < 5; ++i) {
            if (entries[i].isIncoming) {
                outArr.add(incomingEntry);
            } else {
                outArr.add(existingArr[entries[i].existingIndex]);
            }
        }

        if (outDoc.overflowed()) {
            request->send(500, "application/json", "{\"error\":\"Output history overflowed\"}");
            return;
        }

        File tmpFile = LittleFS.open(tmpPath, "w");
        if (!tmpFile) {
            request->send(500, "application/json", "{\"error\":\"Failed to open tmp file\"}");
            return;
        }

        size_t bytesWritten = serializeJson(outDoc, tmpFile);
        tmpFile.flush();
        tmpFile.close();

        if (bytesWritten == 0) {
            LittleFS.remove(tmpPath);
            request->send(500, "application/json", "{\"error\":\"Failed to write history\"}");
            return;
        }

        // Atomic replacement: LittleFS rename replaces an existing target atomically without
        // removing the old file first (eliminates zero-file power-loss window).
        if (!LittleFS.rename(tmpPath, path)) {
            char bakPath[40];
            snprintf(bakPath, sizeof(bakPath), "/hist_%u.bak", static_cast<unsigned>(userId));
            LittleFS.remove(bakPath);
            bool movedOld = LittleFS.exists(path) ? LittleFS.rename(path, bakPath) : true;
            if (!movedOld || !LittleFS.rename(tmpPath, path)) {
                if (movedOld && LittleFS.exists(bakPath) && !LittleFS.exists(path)) {
                    LittleFS.rename(bakPath, path);
                }
                LittleFS.remove(tmpPath);
                request->send(500, "application/json", "{\"error\":\"Atomic rename failed\"}");
                return;
            }
            LittleFS.remove(bakPath);
        }

        // Best-effort 1 Hz binary series persistence (never fails the history POST)
        bool seriesSaved = false;
        if (seriesRecorder_ != nullptr) {
            const uint32_t entryDurationSec = incomingEntry["summary"]["s"] | 0U;
            seriesSaved = seriesRecorder_->saveIfMatching(LittleFS, userId, entryId, entryDurationSec);
        }

        // Prune series files for entries that fell out of the 5 most recent
        for (size_t i = 5; i < entries.size(); ++i) {
            if (!entries[i].isIncoming) {
                const char* droppedId = existingArr[entries[i].existingIndex]["id"] | "";
                SessionSeriesRecorder::removeSeriesFile(LittleFS, userId, droppedId);
            }
        }

        JsonDocument respDoc;
        respDoc["status"] = "saved";
        respDoc["count"] = outArr.size();
        respDoc["series"] = seriesSaved;
        String resp;
        serializeJson(respDoc, resp);
        request->send(200, "application/json", resp);
    };

    auto historyGetHandler = [this](AsyncWebServerRequest* request) {
        if (!request->hasParam("userId")) {
            request->send(400, "application/json", "{\"error\":\"Missing userId\"}");
            return;
        }

        const uint8_t userId = request->getParam("userId")->value().toInt();
        char path[32];
        snprintf(path, sizeof(path), "/hist_%u.json", userId);

        if (!LittleFS.exists(path)) {
            if (request->hasParam("id")) {
                request->send(404, "application/json", "{\"error\":\"Entry not found\"}");
            } else {
                request->send(200, "application/json", "[]");
            }
            return;
        }

        File f = LittleFS.open(path, "r");
        if (!f) {
            if (request->hasParam("id")) {
                request->send(404, "application/json", "{\"error\":\"Entry not found\"}");
            } else {
                request->send(200, "application/json", "[]");
            }
            return;
        }

        recordBreadcrumbHttp("GET /history");
        JsonDocument doc(&s_psramJsonAllocator);
        DeserializationError err = deserializeJson(doc, f);
        f.close();

        if (err || !doc.is<JsonArray>()) {
            if (request->hasParam("id")) {
                request->send(404, "application/json", "{\"error\":\"Entry not found\"}");
            } else {
                request->send(200, "application/json", "[]");
            }
            return;
        }

        JsonArrayConst arr = doc.as<JsonArrayConst>();

        if (request->hasParam("id")) {
            const String targetId = request->getParam("id")->value();
            for (JsonObjectConst entry : arr) {
                if (entry["id"].as<String>() == targetId) {
                    String out;
                    serializeJson(entry, out);
                    AsyncWebServerResponse* resp = request->beginResponse(200, "application/json", out);
                    resp->addHeader("Access-Control-Allow-Origin", "*");
                    resp->addHeader("Cache-Control", "no-cache");
                    request->send(resp);
                    return;
                }
            }
            request->send(404, "application/json", "{\"error\":\"Entry not found\"}");
            return;
        }

        JsonDocument summaryDoc(&s_psramJsonAllocator);
        JsonArray list = summaryDoc.to<JsonArray>();
        for (JsonObjectConst entry : arr) {
            JsonObject item = list.add<JsonObject>();
            for (JsonPairConst kv : entry) {
                const char* k = kv.key().c_str();
                if (strcmp(k, "laps") != 0 && strcmp(k, "samples") != 0) {
                    item[kv.key()] = kv.value();
                }
            }
        }
        String out;
        serializeJson(summaryDoc, out);
        AsyncWebServerResponse* resp = request->beginResponse(200, "application/json", out);
        resp->addHeader("Access-Control-Allow-Origin", "*");
        resp->addHeader("Cache-Control", "no-cache");
        request->send(resp);
    };

    auto historySeriesGetHandler = [](AsyncWebServerRequest* request) {
        if (!request->hasParam("userId") || !request->hasParam("id")) {
            request->send(400, "application/json", "{\"error\":\"Missing userId or id\"}");
            return;
        }
        const uint8_t userId = static_cast<uint8_t>(request->getParam("userId")->value().toInt());
        const String idStr = request->getParam("id")->value();
        char path[80];
        if (!SessionSeriesRecorder::buildSeriesPath(userId, idStr.c_str(), path, sizeof(path))) {
            request->send(400, "application/json", "{\"error\":\"Invalid id\"}");
            return;
        }
        if (!LittleFS.exists(path)) {
            request->send(404, "application/json", "{\"error\":\"Series not found\"}");
            return;
        }
        recordBreadcrumbHttp("GET /history/series");
        AsyncWebServerResponse* resp = request->beginResponse(LittleFS, path, "application/octet-stream");
        resp->addHeader("Access-Control-Allow-Origin", "*");
        resp->addHeader("Cache-Control", "no-cache");
        request->send(resp);
    };

    server_.on("/api/v1/history/series", HTTP_GET, historySeriesGetHandler);
    server_.on("/api/v1/history", HTTP_POST, historyPostHandler, nullptr, historyBodyBuffer);
    server_.on("/api/v1/history", HTTP_GET, historyGetHandler);

    auto setGuiModeHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            return;
        }
        if (commandStager_ == nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        bool hasUserId = false;
        uint8_t userId = 0;
        bool isManual = false;

        if (request->_tempObject) {
            auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
            if (buffer->received != buffer->capacity) {
                free(buffer);
                request->_tempObject = nullptr;
                request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
                return;
            }
            if (buffer->received > 0) {
                JsonDocument doc;
                DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
                if (!err) {
                    if (doc["userId"].is<JsonVariantConst>()) {
                        hasUserId = true;
                        userId = doc["userId"].as<uint8_t>();
                    }
                    if (doc["isManual"].is<JsonVariantConst>()) {
                        isManual = doc["isManual"].as<bool>();
                    }
                }
            }
            free(buffer);
            request->_tempObject = nullptr;
        }

        if (!hasUserId) {
            request->send(400, "application/json", "{\"error\":\"Missing userId\"}");
            return;
        }

        ControlCommand cmd{};
        cmd.timestampMs = millis();
        cmd.type = ControlCommandType::SetGuiMode;
        cmd.data.guiMode.userId = userId;
        cmd.data.guiMode.isManual = isManual;

        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/control/mode", HTTP_POST, setGuiModeHandler, nullptr, commandBodyBuffer);

    auto selectUserHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            return;
        }
        if (commandStager_ == nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        bool hasUserId = false;
        uint8_t userId = 0;

        if (request->_tempObject) {
            auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
            if (buffer->received != buffer->capacity) {
                free(buffer);
                request->_tempObject = nullptr;
                request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
                return;
            }
            if (buffer->received > 0) {
                JsonDocument doc;
                DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
                if (!err) {
                    if (doc["userId"].is<JsonVariantConst>()) {
                        hasUserId = true;
                        userId = doc["userId"].as<uint8_t>();
                    }
                }
            }
            free(buffer);
            request->_tempObject = nullptr;
        }

        if (!hasUserId) {
            request->send(400, "application/json", "{\"error\":\"Missing userId\"}");
            return;
        }

        ControlCommand cmd{};
        cmd.timestampMs = millis();
        cmd.type = ControlCommandType::SelectUser;
        cmd.data.selectUser.userId = userId;

        // Auto-apply selected user's saved preferredHrMac so Polar HR connects automatically
        // without requiring manual sensor search in Setup after a reboot.
        if (hrClient_ != nullptr) {
            const SystemSettings* activeSettings = SettingsService::instance().getActiveSettings();
            if (activeSettings != nullptr) {
                for (size_t i = 0; i < MAX_USERS; ++i) {
                    if (activeSettings->users[i].id == userId) {
                        const char* savedMac = activeSettings->users[i].preferredHrMac;
                        if (savedMac[0] != '\0') {
                            BleConfig bleCfg = hrClient_->getConfig();
                            if (strcasecmp(bleCfg.preferredHrMac, savedMac) != 0 || !bleCfg.autoConnectHr) {
                                strncpy(bleCfg.preferredHrMac, savedMac, sizeof(bleCfg.preferredHrMac) - 1);
                                bleCfg.preferredHrMac[sizeof(bleCfg.preferredHrMac) - 1] = '\0';
                                bleCfg.autoConnectHr = true;
                                hrClient_->updateConfig(bleCfg);
                            }
                        }
                        break;
                    }
                }
            }
        }
        recordBreadcrumbHttp("POST /selectuser");

        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/control/selectuser", HTTP_POST, selectUserHandler, nullptr, commandBodyBuffer);

    auto inclineHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            return;
        }

        if (commandStager_ == nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        bool hasTarget = false;
        float targetIncline = 0.0f;
        bool hasDelta = false;
        float deltaIncline = 0.0f;

        if (request->_tempObject) {
            auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
            if (buffer->received != buffer->capacity) {
                free(buffer);
                request->_tempObject = nullptr;
                request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
                return;
            }
            if (buffer->received > 0) {
                JsonDocument doc;
                DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
                if (!err) {
                    if (doc["incline"].is<JsonVariantConst>()) {
                        hasTarget = true;
                        targetIncline = doc["incline"].as<float>();
                    } else if (doc["delta"].is<JsonVariantConst>()) {
                        hasDelta = true;
                        deltaIncline = doc["delta"].as<float>();
                    } else if (doc["deltaIncline"].is<JsonVariantConst>()) {
                        hasDelta = true;
                        deltaIncline = doc["deltaIncline"].as<float>();
                    }
                }
            }
            free(buffer);
            request->_tempObject = nullptr;
        }
        if (!hasTarget && !hasDelta) {
            if (request->hasParam("incline")) {
                hasTarget = true;
                targetIncline = request->getParam("incline")->value().toFloat();
            } else if (request->hasParam("delta")) {
                hasDelta = true;
                deltaIncline = request->getParam("delta")->value().toFloat();
            } else if (request->hasParam("deltaIncline")) {
                hasDelta = true;
                deltaIncline = request->getParam("deltaIncline")->value().toFloat();
            }
        }

        if (!hasTarget && !hasDelta) {
            request->send(400, "application/json", "{\"error\":\"Missing incline or delta parameter\"}");
            return;
        }

        ControlCommand cmd{};
        cmd.timestampMs = millis();
        if (hasTarget) {
            cmd.type = ControlCommandType::SetIncline;
            cmd.data.target.inclinePct = targetIncline;
        } else {
            cmd.type = ControlCommandType::StepIncline;
            cmd.data.stepIncline.deltaInclinePct = deltaIncline;
        }

        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/control/incline", HTTP_POST, inclineHandler, nullptr, commandBodyBuffer);


    server_.on("/api/v1/diagnostics/log", HTTP_GET, [](AsyncWebServerRequest* request) {
        // Bound default tail and send as a single pre-formatted String response to avoid
        // AsyncResponseStream realloc churn / TASK_WDT stalls on async_tcp.
        size_t tail = 60;
        if (request->hasParam("tail")) {
            const long reqTail = strtol(request->getParam("tail")->value().c_str(), nullptr, 10);
            if (reqTail > 0 && reqTail <= 150) {
                tail = static_cast<size_t>(reqTail);
            }
        }
        String body;
        DiagnosticsLog::instance().formatTo(body, tail);
        AsyncWebServerResponse* resp = request->beginResponse(200, "text/plain", body);
        resp->addHeader("Cache-Control", "no-cache");
        request->send(resp);
    });

    server_.on("/api/v1/diagnostics/hardware/capture", HTTP_GET, [](AsyncWebServerRequest* request) {
        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        JsonDocument doc;
#if defined(STRIDECONTROL_TESTBENCH)
        doc["ok"] = false;
        doc["error"] = "testbench";
#else
        static constexpr int kO1[5] = {7, 6, 41, 15, 8};
        static constexpr int kO2[8] = {5, 42, 10, 9, 12, 11, 3, 13};
        auto readBus = [](uint8_t& o1, uint8_t& o2) {
            uint8_t a = 0, b = 0;
            for (int i = 0; i < 5; ++i) if (digitalRead(kO1[i])) a |= (1U << i);
            for (int i = 0; i < 8; ++i) if (digitalRead(kO2[i])) b |= (1U << i);
            o1 = a; o2 = b;
        };
        uint32_t hist[32]{};
        struct Edge { uint8_t o1; uint8_t o2; uint32_t durUs; };
        Edge edges[40]{};
        uint8_t edgeCount = 0;
        uint8_t curO1 = 0, curO2 = 0;
        readBus(curO1, curO2);
        uint32_t stateStartUs = micros();
        const uint32_t startUs = stateStartUs;
        while ((micros() - startUs) < 2000UL) {
            uint8_t n1 = 0, n2 = 0;
            readBus(n1, n2);
            hist[n1 & 0x1F]++;
            if (n1 != curO1 || n2 != curO2) {
                const uint32_t nowUs = micros();
                if (edgeCount < 40) edges[edgeCount++] = {curO1, curO2, nowUs - stateStartUs};
                curO1 = n1; curO2 = n2; stateStartUs = nowUs;
            }
            delayMicroseconds(20);
        }
        if (edgeCount < 40) edges[edgeCount++] = {curO1, curO2, micros() - stateStartUs};
        doc["ok"] = true;
        doc["captureWindowMs"] = 2;
        JsonArray pins = doc["o1Pins"].to<JsonArray>();
        for (int i = 0; i < 5; ++i) pins.add(kO1[i]);
        JsonArray hArr = doc["o1Histogram"].to<JsonArray>();
        for (int v = 0; v < 32; ++v) {
            if (hist[v] == 0) continue;
            JsonObject o = hArr.add<JsonObject>();
            char hx[8];
            snprintf(hx, sizeof(hx), "0x%02X", v);
            o["val"] = v; o["hex"] = hx; o["samples"] = hist[v];
        }
        JsonArray tArr = doc["transitions"].to<JsonArray>();
        for (uint8_t i = 0; i < edgeCount; ++i) {
            JsonObject o = tArr.add<JsonObject>();
            char h1[8], h2[8];
            snprintf(h1, sizeof(h1), "0x%02X", edges[i].o1);
            snprintf(h2, sizeof(h2), "0x%02X", edges[i].o2);
            o["o1"] = h1; o["o2"] = h2; o["durUs"] = edges[i].durUs;
        }
#endif
        serializeJson(doc, *stream);
        request->send(stream);
    });

    server_.on("/api/v1/diagnostics/hardware/i2cscan", HTTP_GET, [this](AsyncWebServerRequest* request) {
        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        JsonDocument doc;
#if defined(STRIDECONTROL_TESTBENCH)
        doc["ok"] = false;
        doc["error"] = "testbench";
#else
        // Avoid direct unsynchronized Wire I2C transactions from async_tcp while Core 0 owns the IMU bus.
        doc["ok"] = true;
        doc["sda"] = 47;
        doc["scl"] = 48;
        doc["cached"] = true;
        JsonArray found = doc["found"].to<JsonArray>();
        if (systemManager_ != nullptr) {
            if (auto* orch = systemManager_->getOrchestrator()) {
                const auto snap = orch->getSnapshot();
                if (snap.imu.initialized && snap.imu.connected) {
                    JsonObject o = found.add<JsonObject>();
                    o["addr"] = "0x6A";
                    o["whoAmI"] = "0x6C";
                    o["isLsm6dsox"] = true;
                    o["sampleSequence"] = snap.imu.sampleSequence;
                    o["i2cReadErrorCount"] = snap.imu.i2cReadErrorCount;
                    o["axG"] = snap.imu.accelLongitudinalG;
                    o["ayG"] = snap.imu.accelVerticalG;
                    o["azG"] = snap.imu.accelLateralG;
                    o["magG"] = snap.imu.accelerationMagnitudeG;
                }
            }
        }
#endif
        serializeJson(doc, *stream);
        request->send(stream);
    });

    server_.on("/api/v1/diagnostics/hardware/csafe", HTTP_POST, [](AsyncWebServerRequest* request) {
        if (!request->hasParam("cmd")) {
            request->send(400, "application/json", "{\"ok\":false,\"error\":\"missing cmd hex\"}");
            return;
        }
        const unsigned long val = strtoul(request->getParam("cmd")->value().c_str(), nullptr, 16);
        if (val > 0xFF) {
            request->send(400, "application/json", "{\"ok\":false,\"error\":\"invalid cmd\"}");
            return;
        }
        const bool ok = CsafeInterface::sendShortCommandActive(static_cast<uint8_t>(val));
        request->send(ok ? 200 : 400, "application/json", ok ? "{\"ok\":true}" : "{\"ok\":false}");
    });

    server_.on("/api/v1/diagnostics/hardware", HTTP_GET, [this](AsyncWebServerRequest* request) {
        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        JsonDocument doc;
        doc["timestampMs"] = millis();
#if defined(STRIDECONTROL_TESTBENCH)
        doc["mode"] = "testbench";
#else
        doc["mode"] = "production";
        static constexpr int kO1Pins[5] = {7, 6, 41, 15, 8};
        static constexpr int kO2Pins[8] = {5, 42, 10, 9, 12, 11, 3, 13};
        static constexpr int kWatchPins[17] = {7, 6, 41, 15, 8, 4, 5, 42, 10, 9, 12, 11, 3, 13, 46, 14, 16};
        uint8_t prev[17]{};
        uint16_t toggles[17]{};
        for (int i = 0; i < 17; ++i) prev[i] = digitalRead(kWatchPins[i]) ? 1 : 0;
        const uint32_t sampleStartUs = micros();
        while ((micros() - sampleStartUs) < 2000UL) {
            for (int i = 0; i < 17; ++i) {
                const uint8_t cur = digitalRead(kWatchPins[i]) ? 1 : 0;
                if (cur != prev[i]) {
                    toggles[i]++;
                    prev[i] = cur;
                }
            }
            delayMicroseconds(40);
        }
        doc["sampleWindowMs"] = 2;

        JsonObject inputs = doc["inputs"].to<JsonObject>();
        inputs["speed46"] = prev[14];
        inputs["speed46Toggles"] = toggles[14];
        inputs["incline14"] = prev[15];
        inputs["incline14Toggles"] = toggles[15];
        inputs["buzzer16"] = prev[16];
        inputs["buzzer16Toggles"] = toggles[16];
        inputs["estop18"] = digitalRead(18) ? 1 : 0;

        JsonObject ctrl = doc["control"].to<JsonObject>();
        ctrl["txsOe2"] = digitalRead(2) ? 1 : 0;
        ctrl["mute45"] = digitalRead(45) ? 1 : 0;
        ctrl["reserve8"] = prev[5];
        ctrl["reserve8Toggles"] = toggles[5];

        JsonObject x4 = doc["x4"].to<JsonObject>();
        x4["speedMinus38"] = digitalRead(38) ? 1 : 0;
        x4["speedPlus39"] = digitalRead(39) ? 1 : 0;
        x4["inclinePlus1"] = digitalRead(1) ? 1 : 0;
        x4["inclineMinus21"] = digitalRead(21) ? 1 : 0;

        JsonArray o1Arr = doc["o1"].to<JsonArray>();
        for (int i = 0; i < 5; ++i) {
            JsonObject p = o1Arr.add<JsonObject>();
            p["idx"] = i;
            p["pin"] = kO1Pins[i];
            p["level"] = prev[i];
            p["toggles"] = toggles[i];
        }
        JsonArray o2Arr = doc["o2"].to<JsonArray>();
        for (int i = 0; i < 8; ++i) {
            JsonObject p = o2Arr.add<JsonObject>();
            p["idx"] = i;
            p["pin"] = kO2Pins[i];
            p["level"] = prev[6 + i];
            p["toggles"] = toggles[6 + i];
        }
#endif
        if (telemetryProvider_) {
            TelemetryReport rep{};
            if (telemetryProvider_->getTelemetry(rep)) {
                JsonObject t = doc["telemetry"].to<JsonObject>();
                t["speedKmh"] = rep.actualSpeedKmh;
                t["inclinePct"] = rep.actualInclinePct;
                t["estopActive"] = rep.estopActive;
                t["physicalButtonCount"] = rep.physicalButtonCount;
                t["runnerPresence"] = rep.runnerPresence ? rep.runnerPresence : "UNKNOWN";
                t["csafeOnline"] = rep.csafe.online;
                t["csafeState"] = csafeMachineStateName(rep.csafe.qualifiedState);
                t["csafeReportedState"] = csafeMachineStateName(rep.csafe.reportedState);
                t["csafeRawByte"] = rep.csafe.rawStateByte;
                t["csafeTx"] = rep.csafe.transmittedStatusRequestCount;
                t["csafeRxBytes"] = rep.csafe.receivedByteCount;
                t["csafeValidFrames"] = rep.csafe.validStateFrameCount;
                t["csafeCrcErrors"] = rep.csafe.checksumErrorCount;
                t["csafeUnknownPayload"] = rep.csafe.unknownPayloadCount;
                t["csafeTimeouts"] = rep.csafe.responseTimeoutCount;
                char csafeHex[96]{};
                size_t hpos = 0;
                for (uint8_t i = 0; i < rep.csafe.lastCompleteFrame.rawLength && hpos + 4 < sizeof(csafeHex); ++i) {
                    hpos += snprintf(csafeHex + hpos, sizeof(csafeHex) - hpos, "%02X ", rep.csafe.lastCompleteFrame.rawData[i]);
                }
                t["csafeLastHex"] = csafeHex;
                const ImuState imu = ImuInterface::getActiveState();
                JsonObject ji = doc["imu"].to<JsonObject>();
                ji["status"] = imuStatusName(imu.status);
                ji["dataValid"] = imu.dataValid;
                ji["deckAngleValid"] = imu.deckAngleValid;
                ji["axG"] = imu.accelLongitudinalG;
                ji["ayG"] = imu.accelLateralG;
                ji["azG"] = imu.accelVerticalG;
                ji["magG"] = imu.accelerationMagnitudeG;
                ji["rawAngleDeg"] = imu.rawDeckAngleDeg;
                ji["filteredAngleDeg"] = imu.filteredDeckAngleDeg;
                ji["relativeAngleDeg"] = imu.relativeDeckAngleDeg;
                ji["zeroAngleDeg"] = imu.zeroAngleDeg;
                ji["varianceDeg2"] = imu.angleVarianceDeg2;
                ji["invalidSamples"] = imu.invalidSampleCount;
                const InclineState inc = InclineSensor::getActiveState();
                JsonObject jinc = doc["incline"].to<JsonObject>();
                jinc["status"] = inclineStatusName(inc.status);
                jinc["moving"] = inc.moving;
                jinc["homed"] = inc.homed;
                jinc["positionTrusted"] = inc.positionTrusted;
                jinc["expectedDirection"] = inclineDirectionName(inc.expectedDirection);
                jinc["estimatedInclinePct"] = inc.estimatedInclinePct;
                jinc["movementPulseCount"] = inc.movementPulseCount;
                jinc["acceptedPulseCount"] = inc.acceptedPulseCount;
                jinc["rejectedPulseCount"] = inc.rejectedPulseCount;
                jinc["lastPulseAgeMs"] = inc.lastPulseAgeMs;
                const SpeedSensorState spd = SpeedSensor::getActiveState();
                JsonObject jspd = doc["speed"].to<JsonObject>();
                jspd["status"] = speedSensorStatusName(spd.status);
                jspd["signalPresent"] = spd.signalPresent;
                jspd["measurementValid"] = spd.measurementValid;
                jspd["frequencyHz"] = spd.frequencyHz;
                jspd["speedKmh"] = spd.speedKmh;
                jspd["pulseIntervalUs"] = spd.pulseIntervalUs;
                jspd["acceptedPulseCount"] = spd.acceptedPulseCount;
                jspd["rejectedGlitchCount"] = spd.rejectedGlitchCount;
                jspd["rejectedLockoutCount"] = spd.rejectedLockoutCount;
                jspd["lastPulseAgeMs"] = spd.lastPulseAgeMs;
            }
        }
        if (systemManager_) {
            const char* btnName = nullptr;
            const char* btnAction = nullptr;
            uint32_t btnTs = 0, btnDur = 0, btnCount = 0;
            systemManager_->getControlRuntime().getLastPhysicalButton(btnName, btnAction, btnTs, btnDur, btnCount);
            JsonObject lb = doc["lastPhysicalButton"].to<JsonObject>();
            lb["name"] = btnName ? btnName : "none";
            lb["action"] = btnAction ? btnAction : "none";
            lb["timestampMs"] = btnTs;
            lb["durationMs"] = btnDur;
            lb["count"] = btnCount;
            if (auto* orch = systemManager_->getOrchestrator()) {
                const ApplicationSnapshot appSnap = orch->getSnapshot();
                const RunnerDynamicsState& r = appSnap.runner;
                JsonObject jr = doc["runner"].to<JsonObject>();
                jr["presence"] = runnerPresenceName(r.presence);
                jr["activity"] = runnerActivityName(r.activity);
                jr["confidence"] = runnerConfidenceName(r.confidence);
                jr["distancePauseReason"] = runnerDistancePauseReasonName(r.distancePauseReason);
                jr["imuInputValid"] = r.imuInputValid;
                jr["speedInputValid"] = r.speedInputValid;
                jr["csafeInputValid"] = r.csafeInputValid;
                jr["inputDataValid"] = r.inputDataValid;
                jr["imuDataAgeMs"] = r.imuDataAgeMs;
                jr["lastStepAgeMs"] = r.lastStepAgeMs;
                jr["detectedImpactCount"] = r.detectedImpactCount;
                jr["sessionStepCount"] = r.sessionStepCount;
                jr["rejectedIntervalCount"] = r.rejectedIntervalCount;
                jr["noiseFloorG"] = r.noiseFloorG;
                jr["effectiveThresholdG"] = r.effectiveThresholdG;
                jr["thresholdSaturated"] = r.thresholdSaturated;
                jr["lastPeakMagnitudeG"] = r.lastPeakMagnitudeG;
                jr["rawSignalG"] = r.rawSignalG;
                jr["baselineG"] = r.baselineG;
                jr["dynamicSignalG"] = r.dynamicSignalG;
                jr["streamDiscontinuityCount"] = r.streamDiscontinuityCount;
                jr["presenceTransitionCount"] = r.presenceTransitionCount;
                jr["validatedDistanceKm"] = r.validatedDistanceKm;
                jr["distanceAccumulationEnabled"] = r.distanceAccumulationEnabled;
                jr["speedCreditEnabled"] = r.speedCreditEnabled;
            }
        }
        serializeJson(doc, *stream);
        request->send(stream);
    });

    server_.on("/api/v1/diagnostics/runner", HTTP_GET, [this](AsyncWebServerRequest* request) {
        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        JsonDocument doc;
        doc["timestampMs"] = millis();
        if (systemManager_) {
            if (auto* orch = systemManager_->getOrchestrator()) {
                if (auto* rd = orch->getRunnerDynamics()) {
                    const RunnerDynamicsState st = rd->getState();
                    const RunnerDynamicsDiagnostics dg = rd->getDiagnostics();
                    JsonObject js = doc["state"].to<JsonObject>();
                    js["presence"] = runnerPresenceName(st.presence);
                    js["activity"] = runnerActivityName(st.activity);
                    js["distancePauseReason"] = runnerDistancePauseReasonName(st.distancePauseReason);
                    js["validatedDistanceKm"] = st.validatedDistanceKm;
                    js["sessionStepCount"] = st.sessionStepCount;
                    js["detectedImpactCount"] = st.detectedImpactCount;
                    js["rejectedIntervalCount"] = st.rejectedIntervalCount;
                    js["presenceTransitionCount"] = st.presenceTransitionCount;
                    js["lastStepAgeMs"] = st.lastStepAgeMs;
                    js["noiseFloorG"] = st.noiseFloorG;
                    js["effectiveThresholdG"] = st.effectiveThresholdG;
                    js["thresholdSaturated"] = st.thresholdSaturated;
                    js["lastPeakMagnitudeG"] = st.lastPeakMagnitudeG;
                    js["streamDiscontinuityCount"] = st.streamDiscontinuityCount;
                    js["opMutexSkipCount"] = dg.opMutexSkipCount;
                    js["sideRailResumeTimeoutCount"] = dg.sideRailResumeTimeoutCount;
                    js["irregularResumeRejectCount"] = dg.irregularResumeRejectCount;
                    js["activePauseReason"] = runnerDistancePauseReasonName(dg.activePauseReason);
                    js["activePauseDurationMs"] = dg.activePauseDurationMs;
                    js["transitionLogCount"] = dg.transitionLogCount;
                    js["transitionLogDroppedCount"] = dg.transitionLogDroppedCount;

                    JsonArray ps = doc["pauseStats"].to<JsonArray>();
                    for (size_t i = 0; i < kRunnerDistancePauseReasonCount; ++i) {
                        const auto& s = dg.pauseStats[i];
                        if (s.transitionCount == 0 && s.totalDurationMs == 0 && s.excludedBeltDistanceKm <= 0.0) {
                            continue;
                        }
                        JsonObject o = ps.add<JsonObject>();
                        o["reason"] = runnerDistancePauseReasonName(static_cast<RunnerDistancePauseReason>(i));
                        o["count"] = s.transitionCount;
                        o["totalMs"] = s.totalDurationMs;
                        o["longestMs"] = s.longestIntervalMs;
                        o["excludedKm"] = s.excludedBeltDistanceKm;
                    }

                    RunnerPresenceTransitionEntry entries[kRunnerPresenceTransitionLogCapacity]{};
                    uint32_t dropped = 0;
                    const size_t n = rd->copyPresenceTransitions(entries, kRunnerPresenceTransitionLogCapacity, &dropped);
                    doc["dropped"] = dropped;
                    JsonArray tr = doc["transitions"].to<JsonArray>();
                    for (size_t i = 0; i < n; ++i) {
                        const auto& e = entries[i];
                        JsonObject o = tr.add<JsonObject>();
                        o["t"] = e.timestampMs;
                        o["from"] = runnerPresenceName(e.previousPresence);
                        o["to"] = runnerPresenceName(e.newPresence);
                        o["pause"] = runnerDistancePauseReasonName(e.distancePauseReason);
                        o["stepAge"] = e.lastStepAgeMs;
                        o["spd"] = e.beltSpeedKmh;
                        o["nf"] = e.noiseFloorG;
                        o["thr"] = e.effectiveThresholdG;
                        o["pk"] = e.lastPeakMagnitudeG;
                        o["imuAge"] = e.imuDataAgeMs;
                        o["disc"] = e.streamDiscontinuityCount;
                    }
                }
            }
        }
        serializeJson(doc, *stream);
        request->send(stream);
    });

    server_.on("/api/v1/diagnostics/hardware/pulse", HTTP_POST, [this](AsyncWebServerRequest* request) {
#if defined(STRIDECONTROL_TESTBENCH)
        request->send(400, "application/json", "{\"ok\":false,\"error\":\"testbench\"}");
#else
        if (!request->hasParam("ch")) {
            request->send(400, "application/json", "{\"ok\":false,\"error\":\"missing ch\"}");
            return;
        }
        if (commandStager_ == nullptr) {
            request->send(503, "application/json", "{\"ok\":false,\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        const String ch = request->getParam("ch")->value();
        int pin = -1;
        ButtonId btn = ButtonId::Unknown;
        if (ch == "speed_minus") { pin = 38; btn = ButtonId::SpeedMinus; }
        else if (ch == "speed_plus") { pin = 39; btn = ButtonId::SpeedPlus; }
        else if (ch == "incline_plus") { pin = 1; btn = ButtonId::InclinePlus; }
        else if (ch == "incline_minus") { pin = 21; btn = ButtonId::InclineMinus; }
        if (pin < 0 || btn == ButtonId::Unknown) {
            request->send(400, "application/json", "{\"ok\":false,\"error\":\"invalid ch\"}");
            return;
        }
        // Route via ControlRuntime -> ConsoleInterface (non-blocking on async_tcp; no delay(80))
        ControlCommand cmd{};
        cmd.type = ControlCommandType::PressButton;
        cmd.timestampMs = millis();
        cmd.data.pressButton.button = btn;
        if (!commandStager_->stageCommand(cmd)) {
            request->send(503, "application/json", "{\"ok\":false,\"error\":\"queue_full\"}");
            return;
        }
        char buf[96];
        snprintf(buf, sizeof(buf), "{\"ok\":true,\"ch\":\"%s\",\"pin\":%d,\"queued\":true}", ch.c_str(), pin);
        request->send(200, "application/json", buf);
#endif
    });

    server_.on("/api/v1/config/ble", HTTP_GET, [](AsyncWebServerRequest* request) {
        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        JsonDocument doc;
        const bool kickr = SettingsService::instance().getBleKickrRunName();
        doc["bleStackEnabled"] = SettingsService::instance().getBleStackEnabled();
        doc["ble_kickr_run_name"] = kickr;
        doc["advertisedDeviceName"] = kickr ? "KICKR RUN" : "Sportsmaster T610";
        serializeJson(doc, *stream);
        request->send(stream);
    });




    auto capabilitiesSpeedHandler = [this](AsyncWebServerRequest* request) {
        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        stream->addHeader("Access-Control-Allow-Origin", "*");
        stream->addHeader("Cache-Control", "no-cache");
        float maxAchievableSpeedKmh = 25.0f;
        bool verified = false;
        if (systemManager_ != nullptr) {
            maxAchievableSpeedKmh = systemManager_->getMaxAchievableSpeedKmh();
            verified = systemManager_->isMaxAchievableSpeedVerified();
        } else if (commandStager_ != nullptr) {
            maxAchievableSpeedKmh = commandStager_->getMaxAchievableSpeedKmh();
            verified = commandStager_->isMaxAchievableSpeedVerified();
        } else {
            SpeedConfig cfg = SettingsService::instance().getSpeedConfig();
            maxAchievableSpeedKmh = cfg.maxAchievableSpeedKmh;
            verified = cfg.maxAchievableSpeedVerified;
        }
        JsonDocument doc;
        doc["minSpeedKmh"] = 0.8f;
        doc["maxAchievableSpeedKmh"] = maxAchievableSpeedKmh;
        doc["verified"] = verified;
        doc["deadTimeMs"] = SettingsService::instance().getRampCalibrationConfig().deadTimeMs;
        serializeJson(doc, *stream);
        request->send(stream);
    };
    server_.on("/api/v1/capabilities/speed", HTTP_GET, capabilitiesSpeedHandler);

    // GET /api/v1/calibration/speed: Return SpeedConfig (sensor factor, max speed, command points)
    auto speedCalibrationGetHandler = [this](AsyncWebServerRequest* request) {
        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        stream->addHeader("Access-Control-Allow-Origin", "*");
        stream->addHeader("Cache-Control", "no-cache");
        SpeedConfig cfg = SettingsService::instance().getSpeedConfig();
        float sensorFactor = cfg.sensorCalibrationFactor;
        if (speedSensor_ != nullptr) {
            sensorFactor = speedSensor_->getCalibrationFactor();
        }
        JsonDocument doc;
        doc["sensorCalibrationFactor"] = sensorFactor;
        doc["kmhPerHz"] = cfg.kmhPerHz;
        doc["maxAchievableSpeedKmh"] = cfg.maxAchievableSpeedKmh;
        doc["maxAchievableSpeedVerified"] = cfg.maxAchievableSpeedVerified;
        doc["commandMapValid"] = cfg.commandMapValid;
        doc["pointCount"] = cfg.pointCount;
        JsonArray pts = doc["points"].to<JsonArray>();
        for (size_t i = 0; i < cfg.pointCount; ++i) {
            JsonObject p = pts.add<JsonObject>();
            p["measuredPhysicalSpeedKmh"] = cfg.points[i].measuredPhysicalSpeedKmh;
            p["treadmillCommandKmh"] = cfg.points[i].treadmillCommandKmh;
        }
        serializeJson(doc, *stream);
        request->send(stream);
    };
    // GET /api/v1/calibration/speed/learning/log: Return read-only automatic learning audit log
    server_.on("/api/v1/calibration/speed/learning/log", HTTP_GET, [this](AsyncWebServerRequest* request) {
        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        stream->addHeader("Access-Control-Allow-Origin", "*");
        stream->addHeader("Cache-Control", "no-cache");
        JsonDocument doc;
        JsonArray arr = doc["entries"].to<JsonArray>();
        if (commandStager_ != nullptr) {
            std::array<SpeedAdaptationLogEntry, 8> entries{};
            const uint8_t count = commandStager_->getSpeedAdaptationLog(entries.data(), static_cast<uint8_t>(entries.size()));
            for (uint8_t i = 0; i < count; ++i) {
                JsonObject obj = arr.add<JsonObject>();
                obj["timestampMs"] = entries[i].timestampMs;
                obj["measuredPhysicalSpeedKmh"] = entries[i].measuredPhysicalSpeedKmh;
                obj["previousCommandKmh"] = entries[i].previousCommandKmh;
                obj["newCommandKmh"] = entries[i].newCommandKmh;
                obj["deltaKmh"] = entries[i].deltaKmh;
                obj["accumulatedSteadySeconds"] = entries[i].accumulatedSteadySeconds;
                obj["confidencePct"] = entries[i].confidencePct;
            }
            doc["count"] = count;
        } else {
            doc["count"] = 0;
        }
        serializeJson(doc, *stream);
        request->send(stream);
    });




    // GET /api/v1/calibration/speed/calculate?speed=X: Query calculateCommand result
    server_.on("/api/v1/calibration/speed/calculate", HTTP_GET, [this](AsyncWebServerRequest* request) {
        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        stream->addHeader("Access-Control-Allow-Origin", "*");
        stream->addHeader("Cache-Control", "no-cache");
        float targetSpd = 0.0f;
        if (request->hasParam("speed")) {
            targetSpd = request->getParam("speed")->value().toFloat();
        }
        SpeedCalibrationResult res{};
        if (commandStager_ != nullptr) {
            res = commandStager_->calculateSpeedCommand(targetSpd);
        } else {
            SpeedCalibration tempCal;
            tempCal.setConfiguration(SettingsService::instance().getSpeedConfig());
            res = tempCal.calculateCommand(targetSpd);
        }
        JsonDocument doc;
        doc["desiredPhysicalSpeedKmh"] = res.desiredPhysicalSpeedKmh;
        doc["treadmillCommandKmh"] = res.treadmillCommandKmh;
        doc["status"] = static_cast<uint8_t>(res.status);
        serializeJson(doc, *stream);
        request->send(stream);
    });




    // GET /api/v1/calibration/speed: Return SpeedConfig (sensor factor, max speed, command points)
    server_.on("/api/v1/calibration/speed", HTTP_GET, speedCalibrationGetHandler);

    // POST /api/v1/calibration/speed/sensor: Save one-point sensor calibration factor
    auto speedSensorCalHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            return;
        }
        if (!request->_tempObject) {
            request->send(400, "application/json", "{\"error\":\"Missing body\"}");
            return;
        }
        auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
        if (buffer->received != buffer->capacity) {
            free(buffer);
            request->_tempObject = nullptr;
            request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
            return;
        }
        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
        free(buffer);
        request->_tempObject = nullptr;

        if (err) {
            request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
            return;
        }

        float factor = 1.0f;
        if (doc["factor"].is<JsonVariantConst>()) {
            factor = doc["factor"].as<float>();
        } else if (doc["systemSpeedKmh"].is<JsonVariantConst>() && doc["externalSpeedKmh"].is<JsonVariantConst>()) {
            float sysSpd = doc["systemSpeedKmh"].as<float>();
            float extSpd = doc["externalSpeedKmh"].as<float>();
            if (!std::isfinite(sysSpd) || sysSpd <= 0.0f || !std::isfinite(extSpd) || extSpd <= 0.0f) {
                request->send(400, "application/json", "{\"error\":\"Speeds must be positive finite numbers\"}");
                return;
            }
            factor = extSpd / sysSpd;
        } else {
            request->send(400, "application/json", "{\"error\":\"Missing factor or speed pair\"}");
            return;
        }

        if (!std::isfinite(factor) || factor < 0.5f || factor > 2.0f) {
            request->send(400, "application/json", "{\"error\":\"Calibration factor must be between 0.5 and 2.0\"}");
            return;
        }

        const bool saved = SettingsService::instance().saveSpeedSensorCalibrationFactor(factor);
        if (!saved) {
            request->send(500, "application/json", "{\"error\":\"Failed to persist sensor calibration factor\"}");
            return;
        }

        if (speedSensor_ != nullptr) {
            speedSensor_->setCalibrationFactor(factor);
        }

        JsonDocument resp;
        resp["status"] = "saved";
        resp["factor"] = factor;
        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        serializeJson(resp, *stream);
        request->send(stream);
    };
    server_.on("/api/v1/calibration/speed/sensor", HTTP_POST, speedSensorCalHandler, nullptr, commandBodyBuffer);

    // POST /api/v1/calibration/speed/table: Save full SpeedConfig points table
    auto speedTableSaveHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            return;
        }
        if (!request->_tempObject) {
            request->send(400, "application/json", "{\"error\":\"Missing body\"}");
            return;
        }
        auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
        if (buffer->received != buffer->capacity) {
            free(buffer);
            request->_tempObject = nullptr;
            request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
            return;
        }
        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
        free(buffer);
        request->_tempObject = nullptr;

        if (err) {
            request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
            return;
        }

        char errBuf[128] = {};
        bool validationFailed = false;
        SpeedConfig savedCfg{};
        const bool saved = SettingsService::instance().updateSpeedConfigAtomic(
            [&](SpeedConfig& candidate) -> bool {
                if (doc["maxAchievableSpeedKmh"].is<JsonVariantConst>()) {
                    candidate.maxAchievableSpeedKmh = doc["maxAchievableSpeedKmh"].as<float>();
                }
                if (doc["maxAchievableSpeedVerified"].is<JsonVariantConst>()) {
                    candidate.maxAchievableSpeedVerified = doc["maxAchievableSpeedVerified"].as<bool>();
                }
                if (doc["commandMapValid"].is<JsonVariantConst>()) {
                    candidate.commandMapValid = doc["commandMapValid"].as<bool>();
                }
                if (doc["points"].is<JsonArray>()) {
                    JsonArray arr = doc["points"].as<JsonArray>();
                    candidate.pointCount = std::min(arr.size(), kMaxSpeedCalibrationPoints);
                    for (size_t i = 0; i < candidate.pointCount; ++i) {
                        candidate.points[i].measuredPhysicalSpeedKmh = arr[i]["measuredPhysicalSpeedKmh"] | 0.0f;
                        candidate.points[i].treadmillCommandKmh = arr[i]["treadmillCommandKmh"] | 0.0f;
                    }
                } else if (doc["points"].is<JsonVariantConst>() && doc["points"].isNull()) {
                    candidate.pointCount = 0;
                    candidate.commandMapValid = false;
                }
                if (!SpeedCalibration::validateCandidate(candidate, errBuf, sizeof(errBuf))) {
                    validationFailed = true;
                    return false;
                }
                return true;
            },
            &savedCfg
        );

        if (validationFailed) {
            JsonDocument errDoc;
            errDoc["error"] = errBuf[0] != '\0' ? errBuf : "Validation failed";
            AsyncResponseStream* stream = request->beginResponseStream("application/json");
            stream->setCode(400);
            serializeJson(errDoc, *stream);
            request->send(stream);
            return;
        }
        if (!saved) {
            request->send(500, "application/json", "{\"error\":\"Failed to save speed configuration\"}");
            return;
        }

        if (commandStager_ != nullptr) {
            commandStager_->onSpeedConfigUpdated(savedCfg);
        }
        if (systemManager_ != nullptr) {
            systemManager_->onSpeedConfigUpdated(savedCfg);
        }

        request->send(200, "application/json", "{\"status\":\"saved\"}");
    };
    server_.on("/api/v1/calibration/speed/table", HTTP_POST, speedTableSaveHandler, nullptr, commandBodyBuffer);

    auto bleConfigPostHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            return;
        }
        if (!request->_tempObject) {
            request->send(400, "application/json", "{\"error\":\"Missing body\"}");
            return;
        }
        auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
        if (buffer->received != buffer->capacity) {
            free(buffer);
            request->_tempObject = nullptr;
            request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
            return;
        }
        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
        free(buffer);
        request->_tempObject = nullptr;
        if (err) {
            request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
            return;
        }
        const bool hasStack = doc["bleStackEnabled"].is<bool>();
        const bool hasKickr = doc["ble_kickr_run_name"].is<bool>();
        if (!hasStack && !hasKickr) {
            request->send(400, "application/json", "{\"error\":\"Missing bleStackEnabled or ble_kickr_run_name\"}");
            return;
        }
        bool ok = true;
        if (hasStack) {
            ok = SettingsService::instance().saveBleStackEnabled(doc["bleStackEnabled"].as<bool>()) && ok;
        }
        if (hasKickr) {
            ok = SettingsService::instance().saveBleKickrRunName(doc["ble_kickr_run_name"].as<bool>()) && ok;
        }
        request->send(ok ? 200 : 500, "application/json", ok ? "{\"status\":\"saved\"}" : "{\"error\":\"save_failed\"}");
    };
    server_.on("/api/v1/config/ble", HTTP_POST, bleConfigPostHandler, nullptr, commandBodyBuffer);

    // POST /api/v1/ble/incline-override  {"override": true|false}
    server_.on(
        "/api/v1/ble/incline-override",
        HTTP_POST,
        [this](AsyncWebServerRequest* request) {
            if (request->getResponse() != nullptr) {
                if (request->_tempObject) { free(request->_tempObject); request->_tempObject = nullptr; }
                return;
            }
            if (request->_tempObject == nullptr) {
                request->send(400, "application/json", "{\"error\":\"Missing body\"}");
                return;
            }
            auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
            if (buffer->received != buffer->capacity) {
                free(buffer);
                request->_tempObject = nullptr;
                request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
                return;
            }
            JsonDocument doc;
            DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
            free(buffer);
            request->_tempObject = nullptr;
            if (err || !doc["override"].is<bool>()) {
                request->send(400, "application/json", "{\"error\":\"Invalid or missing override boolean\"}");
                return;
            }
            if (commandStager_ == nullptr) {
                request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
                return;
            }
            const bool ov = doc["override"].as<bool>();
            commandStager_->setBleInclineOverride(ov);
            request->send(200, "application/json", ov ? "{\"override\":true}" : "{\"override\":false}");
        },
        nullptr,
        commandBodyBuffer
    );

    server_.on("/api/v1/heartrate/scan/start", HTTP_POST, [this](AsyncWebServerRequest* request) {
        if (hrClient_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"heart_rate_client_unavailable\"}");
            return;
        }
        hrClient_->startScan();
        request->send(200, "application/json", "{\"status\":\"ok\"}");
    });

    server_.on("/api/v1/heartrate/scan/results", HTTP_GET, [this](AsyncWebServerRequest* request) {
        if (hrClient_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"heart_rate_client_unavailable\"}");
            return;
        }
        BleScanResult results[HeartRateClient::kMaxScanResults];
        size_t count = hrClient_->getScanResults(results, HeartRateClient::kMaxScanResults);

        char connectedMac[18] = {};
        HeartRateState hrState = hrClient_->getState();
        if (hrState.connectionState == HeartRateConnectionState::Connected) {
            const char* liveAddr = (hrState.connectedAddress[0] != '\0')
                ? hrState.connectedAddress
                : hrState.sensorAddress;
            if (liveAddr[0] == '\0') {
                const auto* settings = SettingsService::instance().getActiveSettings();
                if (settings != nullptr) {
                    uint8_t targetUserId = 1;
                    if (telemetryProvider_ != nullptr) {
                        TelemetryReport r{};
                        if (telemetryProvider_->getTelemetry(r) && r.hasActiveUser && r.activeUserId != 0) {
                            targetUserId = r.activeUserId;
                        }
                    }
                    for (size_t u = 0; u < MAX_USERS; ++u) {
                        if (settings->users[u].id == targetUserId) {
                            liveAddr = settings->users[u].preferredHrMac;
                            break;
                        }
                    }
                }
            }
            strncpy(connectedMac, liveAddr, sizeof(connectedMac) - 1);
            connectedMac[sizeof(connectedMac) - 1] = '\0';
        }

        JsonDocument doc;
        JsonArray arr = doc.to<JsonArray>();
        for (size_t i = 0; i < count; ++i) {
            if (results[i].advertisesHeartRateService && results[i].address[0] != '\0') {
                if (connectedMac[0] != '\0' && strcasecmp(results[i].address, connectedMac) == 0) {
                    continue;
                }
                JsonObject obj = arr.add<JsonObject>();
                obj["address"] = results[i].address;
                obj["name"] = results[i].name;
                obj["rssiDbm"] = results[i].rssiDbm;
            }
        }

        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        stream->addHeader("Access-Control-Allow-Origin", "*");
        stream->addHeader("Cache-Control", "no-cache");
        serializeJson(doc, *stream);
        request->send(stream);
    });




    auto hrSaveHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            return;
        }
        if (!request->_tempObject) {
            request->send(400, "application/json", "{\"error\":\"Missing body\"}");
            return;
        }
        auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
        if (buffer->received != buffer->capacity) {
            free(buffer);
            request->_tempObject = nullptr;
            request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
            return;
        }

        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
        free(buffer);
        request->_tempObject = nullptr;

        if (err || !doc["address"].is<JsonVariantConst>()) {
            request->send(400, "application/json", "{\"error\":\"Invalid JSON or missing address\"}");
            return;
        }

        const char* address = doc["address"] | "";
        if (address[0] == '\0') {
            request->send(400, "application/json", "{\"error\":\"Empty address\"}");
            return;
        }

        uint8_t targetUserId = 0;
        if (doc["userId"].is<JsonVariantConst>()) {
            targetUserId = doc["userId"].as<uint8_t>();
        } else if (telemetryProvider_ != nullptr) {
            TelemetryReport r{};
            if (telemetryProvider_->getTelemetry(r) && r.hasActiveUser && r.activeUserId != 0) {
                targetUserId = r.activeUserId;
            }
        }
        if (targetUserId == 0) {
            const auto* settings = SettingsService::instance().getActiveSettings();
            if (settings != nullptr) {
                targetUserId = settings->users[0].id;
            } else {
                targetUserId = 1;
            }
        }

        SystemSettingsPtr candidate = makeSystemSettings();
        if (!candidate) {
            request->send(500, "application/json", "{\"error\":\"out_of_memory\"}");
            return;
        }
        const SystemSettings* active = SettingsService::instance().getActiveSettings();
        if (active != nullptr) {
            *candidate = *active;
        }

        bool userFound = false;
        for (size_t i = 0; i < MAX_USERS; ++i) {
            if (candidate->users[i].id == targetUserId) {
                strncpy(candidate->users[i].preferredHrMac, address, sizeof(candidate->users[i].preferredHrMac) - 1);
                candidate->users[i].preferredHrMac[sizeof(candidate->users[i].preferredHrMac) - 1] = '\0';
                userFound = true;
                break;
            }
        }

        if (!userFound) {
            request->send(404, "application/json", "{\"error\":\"User not found\"}");
            return;
        }

        char errBuf[128] = {};
        if (!SettingsService::instance().updateSystemSettings(*candidate, errBuf, sizeof(errBuf))) {
            JsonDocument errDoc;
            errDoc["error"] = errBuf[0] ? errBuf : "Failed to persist settings";
            String resp;
            serializeJson(errDoc, resp);
            request->send(500, "application/json", resp);
            return;
        }
        SettingsService::instance().commitUsersJson();

        if (hrClient_ != nullptr) {
            hrClient_->stopScan();
            BleConfig bleCfg = hrClient_->getConfig();
            strncpy(bleCfg.preferredHrMac, address, sizeof(bleCfg.preferredHrMac) - 1);
            bleCfg.preferredHrMac[sizeof(bleCfg.preferredHrMac) - 1] = '\0';
            bleCfg.autoConnectHr = true;
            hrClient_->updateConfig(bleCfg);
        }

        request->send(200, "application/json", "{\"status\":\"ok\"}");
    };
    server_.on("/api/v1/heartrate/save", HTTP_POST, hrSaveHandler, nullptr, commandBodyBuffer);

    auto hrForgetHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            return;
        }

        uint8_t targetUserId = 0;
        if (request->_tempObject) {
            auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
            if (buffer->received > 0 && buffer->received <= buffer->capacity) {
                JsonDocument doc;
                if (!deserializeJson(doc, buffer->data(), buffer->received)) {
                    if (doc["userId"].is<JsonVariantConst>()) {
                        targetUserId = doc["userId"].as<uint8_t>();
                    }
                }
            }
            free(buffer);
            request->_tempObject = nullptr;
        }

        if (targetUserId == 0 && telemetryProvider_ != nullptr) {
            TelemetryReport r{};
            if (telemetryProvider_->getTelemetry(r) && r.hasActiveUser && r.activeUserId != 0) {
                targetUserId = r.activeUserId;
            }
        }
        if (targetUserId == 0) {
            const auto* settings = SettingsService::instance().getActiveSettings();
            if (settings != nullptr) {
                targetUserId = settings->users[0].id;
            } else {
                targetUserId = 1;
            }
        }

        SystemSettingsPtr candidate = makeSystemSettings();
        if (!candidate) {
            request->send(500, "application/json", "{\"error\":\"out_of_memory\"}");
            return;
        }
        const SystemSettings* active = SettingsService::instance().getActiveSettings();
        if (active != nullptr) {
            *candidate = *active;
        }

        bool userFound = false;
        for (size_t i = 0; i < MAX_USERS; ++i) {
            if (candidate->users[i].id == targetUserId) {
                candidate->users[i].preferredHrMac[0] = '\0';
                userFound = true;
                break;
            }
        }

        if (!userFound) {
            request->send(404, "application/json", "{\"error\":\"User not found\"}");
            return;
        }

        char errBuf[128] = {};
        if (!SettingsService::instance().updateSystemSettings(*candidate, errBuf, sizeof(errBuf))) {
            JsonDocument errDoc;
            errDoc["error"] = errBuf[0] ? errBuf : "Failed to persist settings";
            String resp;
            serializeJson(errDoc, resp);
            request->send(500, "application/json", resp);
            return;
        }
        SettingsService::instance().commitUsersJson();

        if (hrClient_ != nullptr) {
            BleConfig bleCfg = hrClient_->getConfig();
            bleCfg.preferredHrMac[0] = '\0';
            bleCfg.autoConnectHr = false;
            hrClient_->updateConfig(bleCfg);
            hrClient_->disconnect();
        }

        request->send(200, "application/json", "{\"status\":\"ok\"}");
    };
    server_.on("/api/v1/heartrate/forget", HTTP_POST, hrForgetHandler, nullptr, commandBodyBuffer);

    // GET /api/v1/heartrate/status
    auto hrStatusHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            return;
        }

        uint8_t targetUserId = 0;
        if (telemetryProvider_ != nullptr) {
            TelemetryReport r{};
            if (telemetryProvider_->getTelemetry(r) && r.hasActiveUser && r.activeUserId != 0) {
                targetUserId = r.activeUserId;
            }
        }
        if (targetUserId == 0) {
            const auto* settings = SettingsService::instance().getActiveSettings();
            if (settings != nullptr) {
                targetUserId = settings->users[0].id;
            } else {
                targetUserId = 1;
            }
        }

        const char* savedAddress = "";
        const SystemSettings* active = SettingsService::instance().getActiveSettings();
        if (active != nullptr) {
            for (size_t i = 0; i < MAX_USERS; ++i) {
                if (active->users[i].id == targetUserId) {
                    savedAddress = active->users[i].preferredHrMac;
                    break;
                }
            }
        }

        bool connected = false;
        uint8_t batteryPercent = 0;
        bool batteryValid = false;
        String sensorName = "";
        String liveAddress = "";
        uint8_t hrBpm = 0;
        bool hrValid = false;
        uint32_t dataAgeMs = 0;
        HeartRateClientMetrics hrMetrics{};
        if (hrClient_ != nullptr) {
            HeartRateState hrState = hrClient_->getState();
            hrMetrics = hrClient_->getMetrics();
            connected = (hrState.connectionState == HeartRateConnectionState::Connected);
            hrBpm = hrState.heartRateBpm;
            hrValid = hrState.heartRateValid;
            dataAgeMs = hrState.dataAgeMs;
            batteryPercent = hrState.batteryPercent;
            batteryValid = hrState.batteryPercentValid;
            if (hrState.sensorName[0] != '\0') {
                sensorName = hrState.sensorName;
            }
            if (hrState.connectedAddress[0] != '\0') {
                liveAddress = hrState.connectedAddress;
            } else if (hrState.sensorAddress[0] != '\0') {
                liveAddress = hrState.sensorAddress;
            }
        }

        const char* finalAddress = savedAddress;
        if (connected && liveAddress.length() > 0) {
            finalAddress = liveAddress.c_str();
        }

        JsonDocument doc;
        doc["savedAddress"] = finalAddress;
        doc["connected"] = connected;
        doc["bpm"] = hrBpm;
        doc["valid"] = hrValid;
        doc["dataAgeMs"] = dataAgeMs;
        doc["totalSamplesReceived"] = hrMetrics.totalSamplesReceived;
        doc["droppedOrInvalidPackets"] = hrMetrics.droppedOrInvalidPackets;
        doc["disconnectEvents"] = hrMetrics.disconnectEvents;
        doc["lastRssiDbm"] = hrMetrics.lastRssiDbm;
        doc["batteryPercent"] = batteryPercent;
        doc["batteryValid"] = batteryValid;
        if (sensorName.length() > 0) {
            doc["name"] = sensorName;
        }
        String resp;
        serializeJson(doc, resp);
        request->send(200, "application/json", resp);
    };
    server_.on("/api/v1/heartrate/status", HTTP_GET, hrStatusHandler);

    // POST /api/v1/commissioning/ramptest/start
    auto rampTestStartHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            return;
        }

        if (commandStager_ == nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }

        if (!request->_tempObject) {
            request->send(400, "application/json", "{\"error\":\"Missing body\"}");
            return;
        }
        auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
        if (buffer->received != buffer->capacity) {
            free(buffer);
            request->_tempObject = nullptr;
            request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
            return;
        }

        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
        free(buffer);
        request->_tempObject = nullptr;

        if (err || !doc["startSpeedKmh"].is<JsonVariantConst>() || !doc["targetSpeedKmh"].is<JsonVariantConst>()) {
            request->send(400, "application/json", "{\"error\":\"Invalid or missing startSpeedKmh or targetSpeedKmh\"}");
            return;
        }

        ControlCommand cmd{};
        cmd.type = ControlCommandType::StartRampCalibrationTest;
        cmd.timestampMs = millis();
        cmd.data.rampTest.startSpeedKmh = doc["startSpeedKmh"].as<float>();
        cmd.data.rampTest.targetSpeedKmh = doc["targetSpeedKmh"].as<float>();

        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/commissioning/ramptest/start", HTTP_POST, rampTestStartHandler, nullptr, commandBodyBuffer);

    // GET /api/v1/calibration/ramp
    server_.on("/api/v1/calibration/ramp", HTTP_GET, [](AsyncWebServerRequest* request) {
        const RampCalibrationConfig cfg = SettingsService::instance().getRampCalibrationConfig();
        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        stream->addHeader("Access-Control-Allow-Origin", "*");
        stream->addHeader("Cache-Control", "no-cache");
        JsonDocument doc;
        doc["calibrated"] = cfg.calibrated;
        doc["deadTimeMs"] = cfg.deadTimeMs;
        doc["loadMultiplier"] = cfg.loadMultiplier;
        JsonArray accel = doc["accelMsPerKmh"].to<JsonArray>();
        JsonArray decel = doc["decelMsPerKmh"].to<JsonArray>();
        for (int i = 0; i < 3; ++i) {
            accel.add(cfg.accelMsPerKmh[i]);
            decel.add(cfg.decelMsPerKmh[i]);
        }
        serializeJson(doc, *stream);
        request->send(stream);
    });

    // POST /api/v1/commissioning/imu/zero
    server_.on("/api/v1/commissioning/imu/zero", HTTP_POST, [this](AsyncWebServerRequest* request) {
        if (systemManager_ != nullptr) {
            if (auto* orch = systemManager_->getOrchestrator()) {
                const ApplicationSnapshot snap = orch->getSnapshot();
                if (!snap.imu.deckAngleValid || !std::isfinite(snap.imu.relativeDeckAngleDeg)) {
                    request->send(400, "application/json", "{\"error\":\"imu_angle_not_valid\"}");
                    return;
                }
                const float newZeroDeg = snap.imu.relativeDeckAngleDeg + snap.imu.zeroAngleDeg;
                if (!std::isfinite(newZeroDeg) || newZeroDeg < -45.0f || newZeroDeg > 45.0f) {
                    request->send(400, "application/json", "{\"error\":\"imu_angle_out_of_range\"}");
                    return;
                }
                InclineConfig incCfg = SettingsService::instance().getInclineConfig();
                incCfg.imuZeroAngleDeg = newZeroDeg;
                if (!SettingsService::instance().saveInclineConfig(incCfg)) {
                    request->send(500, "application/json", "{\"error\":\"nvs_save_failed\"}");
                    return;
                }
                orch->requestInclineCommissioningAction(false, true);
                char buf[96];
                snprintf(buf, sizeof(buf), "{\"status\":\"imu_zeroed\",\"imuZeroAngleDeg\":%.3f}", newZeroDeg);
                request->send(200, "application/json", buf);
                return;
            }
        }
        request->send(503, "application/json", "{\"error\":\"orchestrator_unavailable\"}");
    });

    // GET /api/v1/commissioning/ramptest/status
    server_.on("/api/v1/commissioning/ramptest/status", HTTP_GET, [this](AsyncWebServerRequest* request) {
        if (commandStager_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }

        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        stream->addHeader("Cache-Control", "no-cache");
        JsonDocument doc;
        doc["active"] = commandStager_->isRampTestActive();
        doc["complete"] = commandStager_->isRampTestComplete();
        doc["timedOut"] = commandStager_->didRampTestTimeOut();
        doc["deadTimeMs"] = commandStager_->getRampTestDeadTimeMs();
        doc["totalMs"] = commandStager_->getRampTestTotalMs();
        serializeJson(doc, *stream);
        request->send(stream);
    });




    // POST /api/v1/commissioning/ramptest/save
    auto rampTestSaveHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            return;
        }

        if (!request->_tempObject) {
            request->send(400, "application/json", "{\"error\":\"Missing body\"}");
            return;
        }
        auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
        if (buffer->received != buffer->capacity) {
            free(buffer);
            request->_tempObject = nullptr;
            request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
            return;
        }

        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
        free(buffer);
        request->_tempObject = nullptr;

        if (err || !doc["zone"].is<JsonVariantConst>() || !doc["direction"].is<JsonVariantConst>() ||
            !doc["rampMsPerKmh"].is<JsonVariantConst>() || !doc["deadTimeMs"].is<JsonVariantConst>()) {
            request->send(400, "application/json", "{\"error\":\"Invalid or missing parameters\"}");
            return;
        }

        const int zone = doc["zone"].as<int>();
        const char* direction = doc["direction"] | "";
        const float rampMsPerKmh = doc["rampMsPerKmh"].as<float>();
        const uint32_t deadTimeMs = doc["deadTimeMs"].as<uint32_t>();

        if (zone < 0 || zone > 2 || (strcmp(direction, "accel") != 0 && strcmp(direction, "decel") != 0)) {
            request->send(400, "application/json", "{\"error\":\"Invalid zone or direction\"}");
            return;
        }

        RampCalibrationConfig cfg = SettingsService::instance().getRampCalibrationConfig();
        if (strcmp(direction, "accel") == 0) {
            cfg.accelMsPerKmh[zone] = rampMsPerKmh;
        } else {
            cfg.decelMsPerKmh[zone] = rampMsPerKmh;
        }
        cfg.deadTimeMs = deadTimeMs;
        cfg.calibrated = true;
        cfg.calibratedAtMs = millis();
#if defined(STRIDECONTROL_TESTBENCH)
        cfg.source = CalibrationSource::Simulated;
#else
        cfg.source = CalibrationSource::PhysicalCommissioning;
#endif

        const bool ok = SettingsService::instance().saveRampCalibrationConfig(cfg);
        request->send(ok ? 200 : 500, "application/json",
            ok ? String("{\"status\":\"saved\",\"source\":\"") + (cfg.source == CalibrationSource::Simulated ? "Simulated" : "PhysicalCommissioning") + "\"}"
               : "{\"error\":\"save_failed\"}");
    };
    server_.on("/api/v1/commissioning/ramptest/save", HTTP_POST, rampTestSaveHandler, nullptr, commandBodyBuffer);

    // =======================================================================
    // HOLD-BUTTON AUTOREPEAT CALIBRATION ENDPOINTS
    // =======================================================================

    // GET /api/v1/calibration/hold
    server_.on("/api/v1/calibration/hold", HTTP_GET, [](AsyncWebServerRequest* request) {
        const HoldCalibrationConfig cfg = SettingsService::instance().getHoldCalibrationConfig();
        JsonDocument doc;
        auto fill = [&](const char* key, const HoldAxisCalibration& a) {
            JsonObject o = doc[key].to<JsonObject>();
            o["initialDelayMs"] = a.initialDelayMs;
            o["repeatStepMs"]   = a.repeatStepMs;
        };
        fill("speedUp",     cfg.speedUp);
        fill("speedDown",   cfg.speedDown);
        fill("inclineUp",   cfg.inclineUp);
        fill("inclineDown", cfg.inclineDown);
        doc["calibrated"] = cfg.calibrated;
        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        serializeJson(doc, *stream);
        request->send(stream);
    });

    // POST /api/v1/calibration/hold
    auto holdCalSaveHandler = [this](AsyncWebServerRequest* request) {
        if (!request->_tempObject) {
            request->send(400, "application/json", "{\"error\":\"missing_body\"}");
            return;
        }
        auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
        if (buffer->received != buffer->capacity) {
            free(buffer);
            request->_tempObject = nullptr;
            request->send(400, "application/json", "{\"error\":\"incomplete_body\"}");
            return;
        }
        JsonDocument doc;
        const DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
        free(buffer);
        request->_tempObject = nullptr;
        if (err) {
            request->send(400, "application/json", "{\"error\":\"invalid_json\"}");
            return;
        }
        HoldCalibrationConfig cfg = SettingsService::instance().getHoldCalibrationConfig();
        auto readAxis = [&](const char* key, HoldAxisCalibration& a) {
            if (doc[key].is<JsonObject>()) {
                JsonObject o = doc[key].as<JsonObject>();
                if (!o["initialDelayMs"].isNull()) a.initialDelayMs = o["initialDelayMs"].as<uint16_t>();
                if (!o["repeatStepMs"].isNull())   a.repeatStepMs   = o["repeatStepMs"].as<uint16_t>();
            }
        };
        readAxis("speedUp",     cfg.speedUp);
        readAxis("speedDown",   cfg.speedDown);
        readAxis("inclineUp",   cfg.inclineUp);
        readAxis("inclineDown", cfg.inclineDown);
        cfg.calibrated = doc["calibrated"] | true;

        char errBuf[96]{};
        if (!SettingsService::validateHoldCalibrationConfig(cfg, errBuf, sizeof(errBuf))) {
            JsonDocument rdoc;
            rdoc["error"] = errBuf;
            AsyncResponseStream* stream = request->beginResponseStream("application/json");
            stream->setCode(400);
            serializeJson(rdoc, *stream);
            request->send(stream);
            return;
        }
        const bool ok = SettingsService::instance().saveHoldCalibrationConfig(cfg);
        if (ok && systemManager_ != nullptr) {
            systemManager_->getControlRuntime().onHoldConfigUpdated(cfg);
        }
        request->send(ok ? 200 : 500, "application/json", ok ? "{\"status\":\"saved\"}" : "{\"error\":\"save_failed\"}");
    };
    server_.on("/api/v1/calibration/hold", HTTP_POST, holdCalSaveHandler, nullptr, commandBodyBuffer);

    // =======================================================================
    // DEAD-TIME CALIBRATION ENDPOINTS
    // =======================================================================

    // POST /api/v1/calibration/deadtime/arm
    auto deadTimeArmHandler = [this](AsyncWebServerRequest* request) {
        if (commandStager_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        ControlCommand cmd{};
        cmd.type = ControlCommandType::ArmDeadTimeMeasurement;
        cmd.timestampMs = millis();
        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"armed\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/calibration/deadtime/arm", HTTP_POST, deadTimeArmHandler);

    // GET /api/v1/calibration/deadtime/status
    server_.on("/api/v1/calibration/deadtime/status", HTTP_GET, [this](AsyncWebServerRequest* request) {
        if (commandStager_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }

        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        stream->addHeader("Access-Control-Allow-Origin", "*");
        stream->addHeader("Cache-Control", "no-cache");
        JsonDocument doc;
        doc["phase"] = deadTimePhaseToString(commandStager_->getDeadTimeTrackerPhase());
        doc["measuredDeadTimeMs"] = commandStager_->getMeasuredDeadTimeMs();
        doc["countdownDurationMs"] = commandStager_->getDeadTimeCountdownDurationMs();
        doc["motorDeadTimeMs"] = commandStager_->getDeadTimeMotorLagMs();
        doc["savedDeadTimeMs"] = SettingsService::instance().getRampCalibrationConfig().deadTimeMs;
        serializeJson(doc, *stream);
        request->send(stream);
    });




    // POST /api/v1/calibration/deadtime/save
    auto deadTimeSaveHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            return;
        }

        uint32_t deadTimeMs = 0;
        if (request->_tempObject) {
            auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
            if (buffer->received == buffer->capacity && buffer->received > 0) {
                JsonDocument doc;
                DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
                if (!err && (doc["deadTimeMs"].is<uint32_t>() || doc["deadTimeMs"].is<int>() || doc["deadTimeMs"].is<long>() || doc["deadTimeMs"].is<float>())) {
                    deadTimeMs = doc["deadTimeMs"].as<uint32_t>();
                }
            }
            free(buffer);
            request->_tempObject = nullptr;
        }

        if (deadTimeMs == 0 && commandStager_ != nullptr) {
            deadTimeMs = commandStager_->getMeasuredDeadTimeMs();
        }

        if (deadTimeMs == 0) {
            request->send(400, "application/json", "{\"error\":\"No valid dead time to save\"}");
            return;
        }

        RampCalibrationConfig cfg = SettingsService::instance().getRampCalibrationConfig();
        cfg.deadTimeMs = deadTimeMs;
        cfg.calibrated = true;
        cfg.calibratedAtMs = millis();
#if defined(STRIDECONTROL_TESTBENCH)
        cfg.source = CalibrationSource::Simulated;
#else
        cfg.source = CalibrationSource::PhysicalCommissioning;
#endif

        char errBuf[64]{0};
        if (!SettingsService::validateRampCalibrationConfig(cfg, errBuf, sizeof(errBuf))) {
            JsonDocument errDoc;
            errDoc["error"] = String("Validation failed: ") + (errBuf[0] ? errBuf : "invalid bounds");
            AsyncResponseStream* stream = request->beginResponseStream("application/json");
            stream->setCode(400);
            serializeJson(errDoc, *stream);
            request->send(stream);
            return;
        }

        const bool ok = SettingsService::instance().saveRampCalibrationConfig(cfg);
        request->send(ok ? 200 : 500, "application/json",
            ok ? String("{\"status\":\"saved\",\"deadTimeMs\":") + deadTimeMs + "}"
               : "{\"error\":\"save_failed\"}");
    };
    server_.on("/api/v1/calibration/deadtime/save", HTTP_POST, deadTimeSaveHandler, nullptr, commandBodyBuffer);

    // POST /api/v1/calibration/deadtime/abort
    auto deadTimeAbortHandler = [this](AsyncWebServerRequest* request) {
        if (commandStager_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        ControlCommand cmd{};
        cmd.type = ControlCommandType::AbortDeadTimeMeasurement;
        cmd.timestampMs = millis();
        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"aborted\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/calibration/deadtime/abort", HTTP_POST, deadTimeAbortHandler);

    // POST /api/v1/commissioning/incline/homing/start
    auto inclineHomingStartHandler = [this](AsyncWebServerRequest* request) {
        if (commandStager_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        ControlCommand cmd{};
        cmd.type = ControlCommandType::StartInclineHoming;
        cmd.timestampMs = millis();
        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/commissioning/incline/homing/start", HTTP_POST, inclineHomingStartHandler);

    // POST /api/v1/commissioning/incline/measure/start
    auto inclineMeasureStartHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            return;
        }

        if (commandStager_ == nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }

        if (!request->_tempObject) {
            request->send(400, "application/json", "{\"error\":\"Missing body\"}");
            return;
        }
        auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
        if (buffer->received != buffer->capacity) {
            free(buffer);
            request->_tempObject = nullptr;
            request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
            return;
        }

        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
        free(buffer);
        request->_tempObject = nullptr;

        if (err || !doc["commandedPct"].is<float>() || !doc["direction"].is<const char*>()) {
            request->send(400, "application/json", "{\"error\":\"Invalid or missing commandedPct or direction\"}");
            return;
        }

        const char* dirStr = doc["direction"] | "";
        InclineDirection dir = InclineDirection::Unknown;
        if (strcmp(dirStr, "up") == 0 || strcmp(dirStr, "Up") == 0) {
            dir = InclineDirection::Up;
        } else if (strcmp(dirStr, "down") == 0 || strcmp(dirStr, "Down") == 0) {
            dir = InclineDirection::Down;
        } else {
            request->send(400, "application/json", "{\"error\":\"Invalid direction, must be up or down\"}");
            return;
        }

        ControlCommand cmd{};
        cmd.type = ControlCommandType::StartInclineMeasurePoint;
        cmd.timestampMs = millis();
        cmd.data.inclineMeasurePoint.commandedPct = doc["commandedPct"].as<float>();
        cmd.data.inclineMeasurePoint.expectedDirection = static_cast<uint8_t>(dir);

        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/commissioning/incline/measure/start", HTTP_POST, inclineMeasureStartHandler, nullptr, commandBodyBuffer);

    // GET /api/v1/commissioning/incline/status
    server_.on("/api/v1/commissioning/incline/status", HTTP_GET, [this](AsyncWebServerRequest* request) {
        if (commandStager_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }

        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        stream->addHeader("Cache-Control", "no-cache");
        JsonDocument doc;
        doc["phase"] = inclineCommissioningPhaseToString(commandStager_->getInclineCommissioningPhase());
        doc["pointCount"] = commandStager_->getInclineCommissioningPointCount();
        doc["timedOut"] = commandStager_->didInclineCommissioningTimeOut();
        serializeJson(doc, *stream);
        request->send(stream);
    });




    // POST /api/v1/commissioning/incline/save
    auto inclineSaveHandler = [this](AsyncWebServerRequest* request) {
        if (commandStager_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        ControlCommand cmd{};
        cmd.type = ControlCommandType::SaveInclineCalibration;
        cmd.timestampMs = millis();
        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/commissioning/incline/save", HTTP_POST, inclineSaveHandler);

    // POST /api/v1/commissioning/incline/abort
    auto inclineAbortHandler = [this](AsyncWebServerRequest* request) {
        if (commandStager_ == nullptr) {
            request->send(503, "application/json", "{\"error\":\"control_runtime_unavailable\"}");
            return;
        }
        ControlCommand cmd{};
        cmd.type = ControlCommandType::AbortInclineCommissioning;
        cmd.timestampMs = millis();
        if (commandStager_->stageCommand(cmd)) {
            request->send(200, "application/json", "{\"status\":\"queued\"}");
        } else {
            request->send(503, "application/json", "{\"error\":\"queue_full\"}");
        }
    };
    server_.on("/api/v1/commissioning/incline/abort", HTTP_POST, inclineAbortHandler);

    // =======================================================================
    // PHASE 5: REAL MAINTENANCE & BACKUP/RESTORE ENDPOINTS
    // =======================================================================

    // GET /api/v1/maintenance
    server_.on("/api/v1/maintenance", HTTP_GET, [](AsyncWebServerRequest* request) {
        AsyncResponseStream* stream = request->beginResponseStream("application/json");
        stream->addHeader("Access-Control-Allow-Origin", "*");
        stream->addHeader("Cache-Control", "no-cache");
        MaintenanceConfig m = SettingsService::instance().getCachedMaintenanceConfig();
        JsonDocument doc;
        doc["totalDistanceMeters"] = m.totalDistanceMeters;
        doc["totalTimeSeconds"] = m.totalTimeSeconds;
        doc["lastLubricationDate"] = m.lastLubricationDate;
        doc["lastLubricationTimeSeconds"] = m.lastLubricationTimeSeconds;
        doc["lubricationIntervalHours"] = m.lubricationIntervalHours;
        doc["lubricationIntervalDays"] = m.lubricationIntervalDays;
        serializeJson(doc, *stream);
        request->send(stream);
    });




    // POST /api/v1/maintenance
    auto maintenancePostHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            return;
        }

        if (!request->_tempObject) {
            request->send(400, "application/json", "{\"error\":\"Missing request body\"}");
            return;
        }

        auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
        if (buffer->received == 0 || buffer->received != buffer->capacity) {
            free(buffer);
            request->_tempObject = nullptr;
            request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
            return;
        }

        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
        free(buffer);
        request->_tempObject = nullptr;

        if (err) {
            request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
            return;
        }

        MaintenanceConfig candidate = SettingsService::instance().getMaintenanceConfig();
        bool hasTotals = false;
        if (doc["totalDistanceMeters"].is<uint64_t>()) {
            candidate.totalDistanceMeters = doc["totalDistanceMeters"].as<uint64_t>();
            hasTotals = true;
        }
        if (doc["totalTimeSeconds"].is<uint64_t>()) {
            candidate.totalTimeSeconds = doc["totalTimeSeconds"].as<uint64_t>();
            hasTotals = true;
        }
        if (doc["lastLubricationDate"].is<const char*>()) {
            const char* dStr = doc["lastLubricationDate"].as<const char*>();
            strncpy(candidate.lastLubricationDate, dStr ? dStr : "", sizeof(candidate.lastLubricationDate) - 1);
            candidate.lastLubricationDate[sizeof(candidate.lastLubricationDate) - 1] = '\0';
        }
        if (doc["lastLubricationTimeSeconds"].is<uint64_t>()) {
            candidate.lastLubricationTimeSeconds = doc["lastLubricationTimeSeconds"].as<uint64_t>();
        }
        if (doc["lubricationIntervalHours"].is<uint32_t>()) {
            candidate.lubricationIntervalHours = doc["lubricationIntervalHours"].as<uint32_t>();
        }
        if (doc["lubricationIntervalDays"].is<uint32_t>()) {
            candidate.lubricationIntervalDays = doc["lubricationIntervalDays"].as<uint32_t>();
        }

        char errBuf[128]{};
        if (!SettingsService::validateMaintenanceConfig(candidate, errBuf, sizeof(errBuf))) {
            JsonDocument errDoc;
            errDoc["error"] = errBuf[0] != '\0' ? errBuf : "Validation failed";
            AsyncResponseStream* stream = request->beginResponseStream("application/json");
            stream->setCode(400);
            serializeJson(errDoc, *stream);
            request->send(stream);
            return;
        }

        bool ok = SettingsService::instance().saveMaintenanceConfig(candidate);
        if (!ok) {
            request->send(500, "application/json", "{\"error\":\"Failed to save maintenance config\"}");
            return;
        }

        if (hasTotals) {
            if (commandStager_ != nullptr) {
                commandStager_->onMaintenanceConfigUpdated(candidate);
            }
            if (systemManager_ != nullptr) {
                systemManager_->onMaintenanceConfigUpdated(candidate);
            }
        }

        request->send(200, "application/json", "{\"status\":\"saved\"}");
    };
    server_.on("/api/v1/maintenance", HTTP_POST, maintenancePostHandler, nullptr, commandBodyBuffer);

    // GET /api/v1/backup/export
    server_.on("/api/v1/backup/export", HTTP_GET, [](AsyncWebServerRequest* request) {
        String scope = "complete";
        if (request->hasParam("scope") && request->getParam("scope")->value() == "machine") {
            scope = "machine";
        }

        char timeBuf[32];
        time_t now = time(nullptr);
        if (now > 1700000000) {
            struct tm tmInfo;
            gmtime_r(&now, &tmInfo);
            strftime(timeBuf, sizeof(timeBuf), "%Y-%m-%dT%H:%M:%SZ", &tmInfo);
        } else {
            snprintf(timeBuf, sizeof(timeBuf), "millis_%lu", static_cast<unsigned long>(millis()));
        }

        JsonDocument doc;
        doc["schema"] = "stridecontrol-backup";
        doc["schemaVersion"] = 1;
        doc["scope"] = scope;
        doc["createdAt"] = timeBuf;
        doc["createdAtMs"] = millis();

        JsonObject manifest = doc["manifest"].to<JsonObject>();
        manifest["product"] = "StrideControl";
        manifest["firmwareVersion"] = "1.0.0";
        manifest["schemaVersion"] = 1;
        manifest["scope"] = scope;
        manifest["generatedAt"] = timeBuf;
        manifest["generatedAtMs"] = millis();

        // SpeedConfig
        SpeedConfig spd = SettingsService::instance().getSpeedConfig();
        JsonObject spdObj = doc["speed"].to<JsonObject>();
        spdObj["sensorCalibrationFactor"] = spd.sensorCalibrationFactor;
        spdObj["kmhPerHz"] = spd.kmhPerHz;
        spdObj["maxAchievableSpeedKmh"] = spd.maxAchievableSpeedKmh;
        spdObj["maxAchievableSpeedVerified"] = spd.maxAchievableSpeedVerified;
        spdObj["commandMapValid"] = spd.commandMapValid;
        spdObj["pointCount"] = spd.pointCount;
        JsonArray spdPts = spdObj["points"].to<JsonArray>();
        for (size_t i = 0; i < spd.pointCount; ++i) {
            JsonObject p = spdPts.add<JsonObject>();
            p["measuredPhysicalSpeedKmh"] = spd.points[i].measuredPhysicalSpeedKmh;
            p["treadmillCommandKmh"] = spd.points[i].treadmillCommandKmh;
        }

        // InclineConfig
        InclineConfig inc = SettingsService::instance().getInclineConfig();
        JsonObject incObj = doc["incline"].to<JsonObject>();
        incObj["maxAchievableInclinePct"] = inc.maxAchievableInclinePct;
        incObj["maxAchievableInclineVerified"] = inc.maxAchievableInclineVerified;
        incObj["imuZeroAngleDeg"] = inc.imuZeroAngleDeg;
        incObj["commandMapValid"] = inc.commandMapValid;
        incObj["source"] = static_cast<uint8_t>(inc.source);
        incObj["calibratedAtMs"] = inc.calibratedAtMs;
        incObj["pointCount"] = inc.pointCount;
        JsonArray incPts = incObj["points"].to<JsonArray>();
        for (size_t i = 0; i < inc.pointCount; ++i) {
            JsonObject p = incPts.add<JsonObject>();
            p["measuredActualInclinePct"] = inc.points[i].measuredActualInclinePct;
            p["treadmillCommandPct"] = inc.points[i].treadmillCommandPct;
        }

        // MaintenanceConfig
        MaintenanceConfig m = SettingsService::instance().getCachedMaintenanceConfig();
        JsonObject mObj = doc["maintenance"].to<JsonObject>();
        mObj["totalDistanceMeters"] = m.totalDistanceMeters;
        mObj["totalTimeSeconds"] = m.totalTimeSeconds;
        mObj["lastLubricationDate"] = m.lastLubricationDate;
        mObj["lastLubricationTimeSeconds"] = m.lastLubricationTimeSeconds;
        mObj["lubricationIntervalHours"] = m.lubricationIntervalHours;
        mObj["lubricationIntervalDays"] = m.lubricationIntervalDays;

        // RampCalibrationConfig
        RampCalibrationConfig r = SettingsService::instance().getRampCalibrationConfig();
        JsonObject rObj = doc["ramp"].to<JsonObject>();
        rObj["deadTimeMs"] = r.deadTimeMs;
        JsonArray aArr = rObj["accelMsPerKmh"].to<JsonArray>();
        JsonArray dArr = rObj["decelMsPerKmh"].to<JsonArray>();
        for (int i = 0; i < 3; ++i) {
            aArr.add(r.accelMsPerKmh[i]);
            dArr.add(r.decelMsPerKmh[i]);
        }
        rObj["loadMultiplier"] = r.loadMultiplier;
        rObj["calibrated"] = r.calibrated;
        rObj["source"] = static_cast<uint8_t>(r.source);
        rObj["calibratedAtMs"] = r.calibratedAtMs;

        // HoldCalibrationConfig
        HoldCalibrationConfig h = SettingsService::instance().getHoldCalibrationConfig();
        JsonObject hObj = doc["hold"].to<JsonObject>();
        auto writeHoldAxis = [&](const char* key, const HoldAxisCalibration& ax) {
            JsonObject ao = hObj[key].to<JsonObject>();
            ao["initialDelayMs"] = ax.initialDelayMs;
            ao["repeatStepMs"] = ax.repeatStepMs;
        };
        writeHoldAxis("speedUp", h.speedUp);
        writeHoldAxis("speedDown", h.speedDown);
        writeHoldAxis("inclineUp", h.inclineUp);
        writeHoldAxis("inclineDown", h.inclineDown);
        hObj["calibrated"] = h.calibrated;

        // BleConfig
        JsonObject bleObj = doc["ble"].to<JsonObject>();
        bleObj["bleStackEnabled"] = SettingsService::instance().getBleStackEnabled();
        bleObj["ble_kickr_run_name"] = SettingsService::instance().getBleKickrRunName();

        // SystemSettings (Users)
        JsonArray usersArr = doc["users"].to<JsonArray>();
        if (scope == "complete") {
            const SystemSettings* settings = SettingsService::instance().getActiveSettings();
            if (settings != nullptr) {
                for (size_t uIdx = 0; uIdx < MAX_USERS; ++uIdx) {
                    const UserProfile& u = settings->users[uIdx];
                    JsonObject uObj = usersArr.add<JsonObject>();
                    uObj["id"] = u.id;
                    uObj["name"] = u.name;
                    uObj["hvileSpeedKmh"] = u.hvileSpeedKmh;
                    uObj["dragSpeedKmh"] = u.dragSpeedKmh;
                    uObj["preferredHrMac"] = u.preferredHrMac;

                    JsonArray spdKeys = uObj["speedQuickKeys"].to<JsonArray>();
                    for (float k : u.speedQuickKeys) spdKeys.add(k);

                    JsonArray incKeys = uObj["inclineQuickKeys"].to<JsonArray>();
                    for (uint8_t k : u.inclineQuickKeys) incKeys.add(k);

                    uObj["selectedWorkoutId"] = u.selectedWorkoutId;

                    JsonArray recArr = uObj["recentWorkoutIds"].to<JsonArray>();
                    for (uint16_t rId : u.recentWorkoutIds) recArr.add(rId);

                    JsonArray wArr = uObj["workouts"].to<JsonArray>();
                    for (size_t wIdx = 0; wIdx < u.workoutCount; ++wIdx) {
                        const WorkoutDefinition& w = u.workouts[wIdx];
                        JsonObject wObj = wArr.add<JsonObject>();
                        wObj["id"] = w.id;
                        wObj["name"] = w.name;
                        wObj["lastUsedTimestamp"] = w.lastUsedTimestamp;

                        JsonArray segArr = wObj["segments"].to<JsonArray>();
                        for (size_t sIdx = 0; sIdx < w.segmentCount; ++sIdx) {
                            const WorkoutSegment& seg = w.segments[sIdx];
                            JsonObject segObj = segArr.add<JsonObject>();
                            segObj["id"] = seg.id;
                            segObj["type"] = segmentTypeName(seg.type);
                            segObj["repetitions"] = seg.repetitions;
                            segObj["startSpeedKmh"] = seg.startSpeedKmh;
                            segObj["speedProgressionPerRepKmh"] = seg.speedProgressionPerRepKmh;

                            JsonArray stArr = segObj["steps"].to<JsonArray>();
                            for (size_t stepIdx = 0; stepIdx < seg.stepCount; ++stepIdx) {
                                const WorkoutStep& st = seg.steps[stepIdx];
                                JsonObject stObj = stArr.add<JsonObject>();
                                stObj["id"] = st.id;
                                stObj["role"] = stepRoleName(st.role);
                                stObj["durationType"] = durationTypeName(st.durationType);
                                stObj["durationValue"] = st.durationValue;
                                stObj["speedMode"] = speedModeName(st.speedMode);
                                stObj["targetSpeedKmh"] = st.targetSpeedKmh;
                                if (st.hasSpeedProgression && st.role == StepRole::WORK) {
                                    stObj["speedProgressionPerRepKmh"] = st.speedProgressionPerRepKmh;
                                }
                                stObj["targetInclinePct"] = st.targetInclinePct;
                                stObj["setIncline"] = st.setIncline;
                            }
                        }
                    }
                }
            }
        }

        // Write to LittleFS temp file and serve via AsyncFileResponse to avoid AsyncResponseStream
        // buffer truncation on large (>5.5 KB) complete backup payloads.
        const char* exportPath = "/backup_export.tmp";
        File outFile = LittleFS.open(exportPath, "w");
        if (!outFile) {
            request->send(500, "application/json", "{\"error\":\"Failed to open backup export file\"}");
            return;
        }
        const size_t written = serializeJson(doc, outFile);
        outFile.flush();
        outFile.close();
        if (written == 0) {
            LittleFS.remove(exportPath);
            request->send(500, "application/json", "{\"error\":\"Failed to serialize backup export\"}");
            return;
        }

        AsyncWebServerResponse* resp = request->beginResponse(LittleFS, exportPath, "application/json");
        resp->addHeader("Access-Control-Allow-Origin", "*");
        resp->addHeader("Cache-Control", "no-cache");
        request->send(resp);
    });




    // Body buffer for backup restore (up to 64KB)
    auto backupBodyBuffer = [](AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
        handleRequestBodyChunk(request, data, len, index, total, 65536, "{\"error\":\"Payload too large (max 64KB)\"}");
    };

    // POST /api/v1/backup/restore
    auto backupRestoreHandler = [this](AsyncWebServerRequest* request) {
        if (request->getResponse() != nullptr) {
            if (request->_tempObject) {
                free(request->_tempObject);
                request->_tempObject = nullptr;
            }
            return;
        }

        if (!request->_tempObject) {
            request->send(400, "application/json", "{\"error\":\"Missing request body\"}");
            return;
        }

        auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
        if (buffer->received == 0 || buffer->received != buffer->capacity) {
            free(buffer);
            request->_tempObject = nullptr;
            request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
            return;
        }

        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
        free(buffer);
        request->_tempObject = nullptr;

        if (err) {
            request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
            return;
        }

        // Schema validation
        int schemaVer = doc["schemaVersion"] | doc["manifest"]["schemaVersion"] | 0;
        if (schemaVer != 1) {
            request->send(400, "application/json", "{\"error\":\"Unsupported schema version (expected 1)\"}");
            return;
        }

        char errBuf[128]{};

        // 1. Pre-flight parse and validate SpeedConfig
        bool hasSpeed = doc["speed"].is<JsonObjectConst>();
        SpeedConfig candSpeed = SettingsService::instance().getSpeedConfig();
        if (hasSpeed) {
            JsonObjectConst sObj = doc["speed"].as<JsonObjectConst>();
            if (sObj["sensorCalibrationFactor"].is<float>()) {
                candSpeed.sensorCalibrationFactor = sObj["sensorCalibrationFactor"].as<float>();
            }
            if (sObj["kmhPerHz"].is<float>()) {
                candSpeed.kmhPerHz = sObj["kmhPerHz"].as<float>();
            }
            if (sObj["maxAchievableSpeedKmh"].is<float>()) {
                candSpeed.maxAchievableSpeedKmh = sObj["maxAchievableSpeedKmh"].as<float>();
            }
            if (sObj["maxAchievableSpeedVerified"].is<bool>()) {
                candSpeed.maxAchievableSpeedVerified = sObj["maxAchievableSpeedVerified"].as<bool>();
            }
            if (sObj["commandMapValid"].is<bool>()) {
                candSpeed.commandMapValid = sObj["commandMapValid"].as<bool>();
            }
            if (sObj["points"].is<JsonArrayConst>()) {
                JsonArrayConst pts = sObj["points"].as<JsonArrayConst>();
                candSpeed.pointCount = std::min(pts.size(), kMaxSpeedCalibrationPoints);
                for (size_t i = 0; i < candSpeed.pointCount; ++i) {
                    candSpeed.points[i].measuredPhysicalSpeedKmh = pts[i]["measuredPhysicalSpeedKmh"] | 0.0f;
                    candSpeed.points[i].treadmillCommandKmh = pts[i]["treadmillCommandKmh"] | 0.0f;
                }
            }
            if (!SpeedCalibration::validateCandidate(candSpeed, errBuf, sizeof(errBuf))) {
                JsonDocument errDoc;
                errDoc["error"] = String("SpeedConfig validation failed: ") + (errBuf[0] ? errBuf : "invalid bounds");
                AsyncResponseStream* stream = request->beginResponseStream("application/json");
                stream->setCode(400);
                serializeJson(errDoc, *stream);
                request->send(stream);
                return;
            }
        }

        // 2. Pre-flight parse and validate InclineConfig
        bool hasIncline = doc["incline"].is<JsonObjectConst>();
        InclineConfig candIncline = SettingsService::instance().getInclineConfig();
        if (hasIncline) {
            JsonObjectConst iObj = doc["incline"].as<JsonObjectConst>();
            if (iObj["maxAchievableInclinePct"].is<float>()) {
                candIncline.maxAchievableInclinePct = iObj["maxAchievableInclinePct"].as<float>();
            }
            if (iObj["maxAchievableInclineVerified"].is<bool>()) {
                candIncline.maxAchievableInclineVerified = iObj["maxAchievableInclineVerified"].as<bool>();
            }
            if (iObj["imuZeroAngleDeg"].is<float>()) {
                const float z = iObj["imuZeroAngleDeg"].as<float>();
                if (std::isfinite(z) && z >= -45.0f && z <= 45.0f) {
                    candIncline.imuZeroAngleDeg = z;
                }
            }
            if (iObj["commandMapValid"].is<bool>()) {
                candIncline.commandMapValid = iObj["commandMapValid"].as<bool>();
            }
            if (iObj["source"].is<uint8_t>()) {
                candIncline.source = static_cast<CalibrationSource>(iObj["source"].as<uint8_t>());
            }
            if (iObj["calibratedAtMs"].is<uint32_t>()) {
                candIncline.calibratedAtMs = iObj["calibratedAtMs"].as<uint32_t>();
            }
            if (iObj["points"].is<JsonArrayConst>()) {
                JsonArrayConst pts = iObj["points"].as<JsonArrayConst>();
                candIncline.pointCount = std::min(pts.size(), static_cast<size_t>(kMaxInclineCalibrationPoints));
                for (size_t i = 0; i < candIncline.pointCount; ++i) {
                    candIncline.points[i].measuredActualInclinePct = pts[i]["measuredActualInclinePct"] | 0.0f;
                    candIncline.points[i].treadmillCommandPct = pts[i]["treadmillCommandPct"] | 0.0f;
                }
            }
            if (!SettingsService::validateInclineConfig(candIncline, errBuf, sizeof(errBuf))) {
                JsonDocument errDoc;
                errDoc["error"] = String("InclineConfig validation failed: ") + (errBuf[0] ? errBuf : "invalid bounds");
                AsyncResponseStream* stream = request->beginResponseStream("application/json");
                stream->setCode(400);
                serializeJson(errDoc, *stream);
                request->send(stream);
                return;
            }
        }

        // 3. Pre-flight parse and validate MaintenanceConfig
        bool hasMaint = doc["maintenance"].is<JsonObjectConst>();
        MaintenanceConfig candMaint = SettingsService::instance().getMaintenanceConfig();
        if (hasMaint) {
            JsonObjectConst mObj = doc["maintenance"].as<JsonObjectConst>();
            if (mObj["totalDistanceMeters"].is<uint64_t>()) {
                candMaint.totalDistanceMeters = mObj["totalDistanceMeters"].as<uint64_t>();
            }
            if (mObj["totalTimeSeconds"].is<uint64_t>()) {
                candMaint.totalTimeSeconds = mObj["totalTimeSeconds"].as<uint64_t>();
            }
            if (mObj["lastLubricationDate"].is<const char*>()) {
                const char* dStr = mObj["lastLubricationDate"].as<const char*>();
                strncpy(candMaint.lastLubricationDate, dStr ? dStr : "", sizeof(candMaint.lastLubricationDate) - 1);
                candMaint.lastLubricationDate[sizeof(candMaint.lastLubricationDate) - 1] = '\0';
            }
            if (mObj["lastLubricationTimeSeconds"].is<uint64_t>()) {
                candMaint.lastLubricationTimeSeconds = mObj["lastLubricationTimeSeconds"].as<uint64_t>();
            }
            if (mObj["lubricationIntervalHours"].is<uint32_t>()) {
                candMaint.lubricationIntervalHours = mObj["lubricationIntervalHours"].as<uint32_t>();
            }
            if (mObj["lubricationIntervalDays"].is<uint32_t>()) {
                candMaint.lubricationIntervalDays = mObj["lubricationIntervalDays"].as<uint32_t>();
            }
            if (!SettingsService::validateMaintenanceConfig(candMaint, errBuf, sizeof(errBuf))) {
                JsonDocument errDoc;
                errDoc["error"] = String("MaintenanceConfig validation failed: ") + (errBuf[0] ? errBuf : "invalid bounds");
                AsyncResponseStream* stream = request->beginResponseStream("application/json");
                stream->setCode(400);
                serializeJson(errDoc, *stream);
                request->send(stream);
                return;
            }
        }

        // 4. Pre-flight parse and validate RampCalibrationConfig
        bool hasRamp = doc["ramp"].is<JsonObjectConst>();
        RampCalibrationConfig candRamp = SettingsService::instance().getRampCalibrationConfig();
        if (hasRamp) {
            JsonObjectConst rObj = doc["ramp"].as<JsonObjectConst>();
            if (rObj["deadTimeMs"].is<uint32_t>()) {
                candRamp.deadTimeMs = rObj["deadTimeMs"].as<uint32_t>();
            }
            if (rObj["accelMsPerKmh"].is<JsonArrayConst>()) {
                JsonArrayConst a = rObj["accelMsPerKmh"].as<JsonArrayConst>();
                for (size_t i = 0; i < 3 && i < a.size(); ++i) candRamp.accelMsPerKmh[i] = a[i] | 1000.0f;
            }
            if (rObj["decelMsPerKmh"].is<JsonArrayConst>()) {
                JsonArrayConst d = rObj["decelMsPerKmh"].as<JsonArrayConst>();
                for (size_t i = 0; i < 3 && i < d.size(); ++i) candRamp.decelMsPerKmh[i] = d[i] | 1000.0f;
            }
            if (rObj["loadMultiplier"].is<float>()) {
                candRamp.loadMultiplier = rObj["loadMultiplier"].as<float>();
            }
            if (rObj["calibrated"].is<bool>()) {
                candRamp.calibrated = rObj["calibrated"].as<bool>();
            }
            if (rObj["source"].is<uint8_t>()) {
                candRamp.source = static_cast<CalibrationSource>(rObj["source"].as<uint8_t>());
            }
            if (rObj["calibratedAtMs"].is<uint32_t>()) {
                candRamp.calibratedAtMs = rObj["calibratedAtMs"].as<uint32_t>();
            }
            if (!SettingsService::validateRampCalibrationConfig(candRamp, errBuf, sizeof(errBuf))) {
                JsonDocument errDoc;
                errDoc["error"] = String("RampCalibrationConfig validation failed: ") + (errBuf[0] ? errBuf : "invalid bounds");
                AsyncResponseStream* stream = request->beginResponseStream("application/json");
                stream->setCode(400);
                serializeJson(errDoc, *stream);
                request->send(stream);
                return;
            }
        }

        // 4b. Pre-flight parse and validate HoldCalibrationConfig
        bool hasHold = doc["hold"].is<JsonObjectConst>();
        HoldCalibrationConfig candHold = SettingsService::instance().getHoldCalibrationConfig();
        if (hasHold) {
            JsonObjectConst hObj = doc["hold"].as<JsonObjectConst>();
            auto parseHoldAxis = [&](const char* key, HoldAxisCalibration& ax) {
                if (hObj[key].is<JsonObjectConst>()) {
                    JsonObjectConst ao = hObj[key].as<JsonObjectConst>();
                    if (ao["initialDelayMs"].is<uint16_t>()) ax.initialDelayMs = ao["initialDelayMs"].as<uint16_t>();
                    if (ao["repeatStepMs"].is<uint16_t>())   ax.repeatStepMs   = ao["repeatStepMs"].as<uint16_t>();
                }
            };
            parseHoldAxis("speedUp",     candHold.speedUp);
            parseHoldAxis("speedDown",   candHold.speedDown);
            parseHoldAxis("inclineUp",   candHold.inclineUp);
            parseHoldAxis("inclineDown", candHold.inclineDown);
            if (hObj["calibrated"].is<bool>()) {
                candHold.calibrated = hObj["calibrated"].as<bool>();
            }
            if (!SettingsService::validateHoldCalibrationConfig(candHold, errBuf, sizeof(errBuf))) {
                JsonDocument errDoc;
                errDoc["error"] = String("HoldCalibrationConfig validation failed: ") + (errBuf[0] ? errBuf : "invalid bounds");
                AsyncResponseStream* stream = request->beginResponseStream("application/json");
                stream->setCode(400);
                serializeJson(errDoc, *stream);
                request->send(stream);
                return;
            }
        }

        // 5. Pre-flight parse and validate BleConfig
        bool hasBle = doc["ble"].is<JsonObjectConst>();
        bool candBleEnabled = SettingsService::instance().getBleStackEnabled();
        bool candBleKickr = false; // Backward-compatible default when key missing in older backups
        if (hasBle) {
            JsonObjectConst bObj = doc["ble"].as<JsonObjectConst>();
            if (bObj["bleStackEnabled"].is<bool>()) {
                candBleEnabled = bObj["bleStackEnabled"].as<bool>();
            }
            if (bObj["ble_kickr_run_name"].is<bool>()) {
                candBleKickr = bObj["ble_kickr_run_name"].as<bool>();
            }
        }

        // 6. Pre-flight parse and validate SystemSettings (Users)
        bool hasUsers = doc["users"].is<JsonArrayConst>() && doc["users"].as<JsonArrayConst>().size() > 0;
        SystemSettingsPtr candUsers = makeSystemSettings();
        if (hasUsers && candUsers) {
            String usersJsonStr;
            JsonDocument uDoc;
            uDoc["schemaVersion"] = 1;
            uDoc["users"] = doc["users"];
            serializeJson(uDoc, usersJsonStr);

            if (!SettingsService::deserializeSettingsJson(
                reinterpret_cast<const uint8_t*>(usersJsonStr.c_str()), usersJsonStr.length(), *candUsers, errBuf, sizeof(errBuf))) {
                JsonDocument errDoc;
                errDoc["error"] = String("Users validation failed: ") + (errBuf[0] ? errBuf : "invalid structure");
                AsyncResponseStream* stream = request->beginResponseStream("application/json");
                stream->setCode(400);
                serializeJson(errDoc, *stream);
                request->send(stream);
                return;
            }
        }

        // --- All validations passed! Snapshot active configuration before commit ---
        captureLastKnownGoodSnapshot();

        // --- Sequential apply with automatic rollback on error ---
        bool ok = true;
        const char* failedSection = "";

        if (hasSpeed) {
            if (!SettingsService::instance().saveSpeedConfig(candSpeed)) {
                ok = false;
                failedSection = "speed";
            }
        }
        if (ok && hasIncline) {
            if (!SettingsService::instance().saveInclineConfig(candIncline)) {
                ok = false;
                failedSection = "incline";
            }
        }
        if (ok && hasMaint) {
            if (!SettingsService::instance().saveMaintenanceConfig(candMaint)) {
                ok = false;
                failedSection = "maintenance";
            }
        }
        if (ok && hasRamp) {
            if (!SettingsService::instance().saveRampCalibrationConfig(candRamp)) {
                ok = false;
                failedSection = "ramp";
            }
        }
        if (ok && hasHold) {
            if (!SettingsService::instance().saveHoldCalibrationConfig(candHold)) {
                ok = false;
                failedSection = "hold";
            }
        }
        if (ok && hasBle) {
            if (!SettingsService::instance().saveBleStackEnabled(candBleEnabled) ||
                !SettingsService::instance().saveBleKickrRunName(candBleKickr)) {
                ok = false;
                failedSection = "ble";
            }
        }
        if (ok && hasUsers && candUsers) {
            char uErr[128]{};
            if (!SettingsService::instance().updateSystemSettings(*candUsers, uErr, sizeof(uErr))) {
                ok = false;
                failedSection = "users";
            } else {
                SettingsService::instance().commitUsersJson();
            }
        }

        if (!ok) {
            // Automatic rollback
            char rErr[128]{};
            rollbackToLastKnownGood(rErr, sizeof(rErr));
            JsonDocument errDoc;
            errDoc["error"] = String("Commit failed on section '") + failedSection + "'. Configuration rolled back to previous snapshot.";
            AsyncResponseStream* stream = request->beginResponseStream("application/json");
            stream->setCode(500);
            serializeJson(errDoc, *stream);
            request->send(stream);
            return;
        }

        if (hasSpeed) {
            if (speedSensor_ != nullptr) {
                speedSensor_->setCalibrationFactor(candSpeed.sensorCalibrationFactor);
            }
            if (commandStager_ != nullptr) {
                commandStager_->onSpeedConfigUpdated(candSpeed);
            }
            if (systemManager_ != nullptr) {
                systemManager_->onSpeedConfigUpdated(candSpeed);
            }
        }
        if (hasIncline && systemManager_ != nullptr) {
            if (auto* orch = systemManager_->getOrchestrator()) {
                if (auto* imu = orch->getImuInterface()) {
                    imu->applyZeroAngleDeg(candIncline.imuZeroAngleDeg);
                }
            }
        }
        if (hasHold && systemManager_ != nullptr) {
            systemManager_->getControlRuntime().onHoldConfigUpdated(candHold);
        }
        if (hasMaint) {
            if (commandStager_ != nullptr) {
                commandStager_->onMaintenanceConfigUpdated(candMaint);
            }
            if (systemManager_ != nullptr) {
                systemManager_->onMaintenanceConfigUpdated(candMaint);
            }
        }

        request->send(200, "application/json", "{\"status\":\"restored\"}");
    };
    server_.on("/api/v1/backup/restore", HTTP_POST, backupRestoreHandler, nullptr, backupBodyBuffer);

    // POST /api/v1/backup/rollback
    auto backupRollbackHandler = [this](AsyncWebServerRequest* request) {
        char errBuf[128]{};
        if (!rollbackToLastKnownGood(errBuf, sizeof(errBuf))) {
            JsonDocument errDoc;
            errDoc["error"] = errBuf[0] ? errBuf : "Rollback failed";
            AsyncResponseStream* stream = request->beginResponseStream("application/json");
            stream->setCode(400);
            serializeJson(errDoc, *stream);
            request->send(stream);
            return;
        }
        request->send(200, "application/json", "{\"status\":\"rolled_back\"}");
    };
    server_.on("/api/v1/backup/rollback", HTTP_POST, backupRollbackHandler);

#if defined(STRIDECONTROL_TESTBENCH)
    // POST /api/v1/simulator/console
    server_.on(
        "/api/v1/simulator/console",
        HTTP_POST,
        [this](AsyncWebServerRequest* request) {
            if (request->getResponse() != nullptr) {
                if (request->_tempObject) {
                    free(request->_tempObject);
                    request->_tempObject = nullptr;
                }
                return;
            }

            if (!request->_tempObject) {
                request->send(400, "application/json", "{\"error\":\"Missing body\"}");
                return;
            }
            auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
            if (buffer->received != buffer->capacity) {
                free(buffer);
                request->_tempObject = nullptr;
                request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
                return;
            }
            JsonDocument doc;
            DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
            free(buffer);
            request->_tempObject = nullptr;

            if (err) {
                request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
                return;
            }

            const char* btn = doc["button"] | "";
            float val = doc["value"] | 0.0f;
            bool ok = false;
            ControlCommand cmd{};
            cmd.timestampMs = millis();

            if (strcmp(btn, "QuickStart") == 0) {
#if defined(STRIDECONTROL_TESTBENCH)
                if (simRuntime_ != nullptr) {
                    simRuntime_->injectPhysicalButton(ButtonId::QuickStart);
                }
#endif
                cmd.type = ControlCommandType::QuickStart;
                ok = commandStager_ ? commandStager_->stageCommand(cmd) : false;
            } else if (strcmp(btn, "Stop") == 0) {
#if defined(STRIDECONTROL_TESTBENCH)
                if (simRuntime_ != nullptr) {
                    simRuntime_->injectPhysicalButton(ButtonId::Stop);
                }
#endif
                cmd.type = ControlCommandType::Stop;
                ok = commandStager_ ? commandStager_->stageCommand(cmd) : false;
            } else if (strcmp(btn, "EmergencyStop") == 0) {
#if defined(STRIDECONTROL_TESTBENCH)
                if (simRuntime_ != nullptr) {
                    bool targetState = true;
                    if (doc["active"].is<JsonVariantConst>()) {
                        targetState = doc["active"].as<bool>();
                    } else {
                        // Toggle if no explicit active flag provided (e.g. clicking Emergency Stop in simulator UI)
                        targetState = !simRuntime_->isEmergencyStopActive();
                    }
                    ok = simRuntime_->triggerEmergencyStop(targetState, millis());
                    request->send(ok ? 200 : 503, "application/json",
                        ok ? (targetState ? "{\"status\":\"estop_triggered\",\"active\":true}" : "{\"status\":\"estop_released\",\"active\":false}")
                           : "{\"error\":\"failed\"}");
                    return;
                }
#endif
                cmd.type = ControlCommandType::Stop;
                ok = commandStager_ ? commandStager_->stageCommand(cmd) : false;
            } else if (strcmp(btn, "EmergencyStopRelease") == 0 || strcmp(btn, "ResetEmergencyStop") == 0) {
#if defined(STRIDECONTROL_TESTBENCH)
                if (simRuntime_ != nullptr) {
                    ok = simRuntime_->triggerEmergencyStop(false, millis());
                    request->send(ok ? 200 : 503, "application/json", ok ? "{\"status\":\"estop_released\"}" : "{\"error\":\"failed\"}");
                    return;
                }
#endif
                request->send(200, "application/json", "{\"status\":\"ok\"}");
                return;
            } else if (strcmp(btn, "SpeedPlus") == 0) {
#if defined(STRIDECONTROL_TESTBENCH)
                if (simRuntime_ != nullptr) {
                    simRuntime_->injectPhysicalButton(ButtonId::SpeedPlus);
                    request->send(200, "application/json", "{\"status\":\"ok\"}");
                    return;
                }
#endif
                cmd.type = ControlCommandType::StepSpeed;
                cmd.data.stepSpeed.deltaSpeedKmh = 0.1f;
                ok = commandStager_ ? commandStager_->stageCommand(cmd) : false;
            } else if (strcmp(btn, "SpeedMinus") == 0) {
#if defined(STRIDECONTROL_TESTBENCH)
                if (simRuntime_ != nullptr) {
                    simRuntime_->injectPhysicalButton(ButtonId::SpeedMinus);
                    request->send(200, "application/json", "{\"status\":\"ok\"}");
                    return;
                }
#endif
                cmd.type = ControlCommandType::StepSpeed;
                cmd.data.stepSpeed.deltaSpeedKmh = -0.1f;
                ok = commandStager_ ? commandStager_->stageCommand(cmd) : false;
            } else if (strcmp(btn, "InclinePlus") == 0) {
#if defined(STRIDECONTROL_TESTBENCH)
                if (simRuntime_ != nullptr) {
                    simRuntime_->injectPhysicalButton(ButtonId::InclinePlus);
                }
#endif
                cmd.type = ControlCommandType::StepIncline;
                cmd.data.stepIncline.deltaInclinePct = 0.5f;
                ok = commandStager_ ? commandStager_->stageCommand(cmd) : false;
            } else if (strcmp(btn, "InclineMinus") == 0) {
#if defined(STRIDECONTROL_TESTBENCH)
                if (simRuntime_ != nullptr) {
                    simRuntime_->injectPhysicalButton(ButtonId::InclineMinus);
                }
#endif
                cmd.type = ControlCommandType::StepIncline;
                cmd.data.stepIncline.deltaInclinePct = -0.5f;
                ok = commandStager_ ? commandStager_->stageCommand(cmd) : false;
            } else if (strcmp(btn, "SetSpeed") == 0) {
                cmd.type = ControlCommandType::SetSpeed;
                cmd.data.target.speedKmh = val;
                ok = commandStager_ ? commandStager_->stageCommand(cmd) : false;
            } else if (strcmp(btn, "SetIncline") == 0) {
                cmd.type = ControlCommandType::SetIncline;
                cmd.data.target.inclinePct = val;
                ok = commandStager_ ? commandStager_->stageCommand(cmd) : false;
            } else if (strcmp(btn, "SetBeltSpeedDirect") == 0 || strcmp(btn, "SpinBeltDirect") == 0) {
#if defined(STRIDECONTROL_TESTBENCH)
                if (simRuntime_ != nullptr) {
                    simRuntime_->setSimBeltSpeedDirect(val);
                    request->send(200, "application/json", "{\"status\":\"belt_spun\"}");
                    return;
                }
#endif
                request->send(503, "application/json", "{\"error\":\"testbench_only\"}");
                return;
            } else {
                request->send(400, "application/json", "{\"error\":\"Unknown button or command\"}");
                return;
            }

            request->send(ok ? 200 : 503, "application/json", ok ? "{\"status\":\"queued\"}" : "{\"error\":\"queue_full\"}");
        },
        nullptr,
        [](AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
            handleRequestBodyChunk(request, data, len, index, total, 2048, "{\"error\":\"Payload too large\"}");
        }
    );

    // POST /api/v1/simulator/runner
    server_.on(
        "/api/v1/simulator/runner",
        HTTP_POST,
        [this](AsyncWebServerRequest* request) {
            if (request->getResponse() != nullptr) {
                if (request->_tempObject) {
                    free(request->_tempObject);
                    request->_tempObject = nullptr;
                }
                return;
            }

            if (simRuntime_ == nullptr) {
                if (request->_tempObject) {
                    free(request->_tempObject);
                    request->_tempObject = nullptr;
                }
                request->send(503, "application/json", "{\"error\":\"Simulator runtime not attached\"}");
                return;
            }
            if (!request->_tempObject) {
                request->send(400, "application/json", "{\"error\":\"Missing body\"}");
                return;
            }
            auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
            if (buffer->received != buffer->capacity) {
                free(buffer);
                request->_tempObject = nullptr;
                request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
                return;
            }
            JsonDocument doc;
            DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
            free(buffer);
            request->_tempObject = nullptr;

            if (err) {
                request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
                return;
            }

            const char* modeStr = doc["mode"] | "RunningOnBelt";
            uint16_t cadence = doc["cadence"] | 180;
            float mag = doc["impactMagnitudeG"] | 0.35f;
            bool valid = doc["signalValid"] | true;

            VirtualRunnerMode mode = VirtualRunnerMode::RunningOnBelt;
            if (strcmp(modeStr, "OnSideRails") == 0) {
                mode = VirtualRunnerMode::OnSideRails;
            } else if (strcmp(modeStr, "NotPresent") == 0) {
                mode = VirtualRunnerMode::NotPresent;
            }

            simRuntime_->setSimRunner(mode, cadence, mag, valid);
            request->send(200, "application/json", "{\"status\":\"staged\"}");
        },
        nullptr,
        [](AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
            handleRequestBodyChunk(request, data, len, index, total, 2048, "{\"error\":\"Payload too large\"}");
        }
    );

    // POST /api/v1/simulator/heartrate
    server_.on(
        "/api/v1/simulator/heartrate",
        HTTP_POST,
        [this](AsyncWebServerRequest* request) {
            if (request->getResponse() != nullptr) {
                if (request->_tempObject) {
                    free(request->_tempObject);
                    request->_tempObject = nullptr;
                }
                return;
            }

            if (simRuntime_ == nullptr) {
                if (request->_tempObject) {
                    free(request->_tempObject);
                    request->_tempObject = nullptr;
                }
                request->send(503, "application/json", "{\"error\":\"Simulator runtime not attached\"}");
                return;
            }
            if (!request->_tempObject) {
                request->send(400, "application/json", "{\"error\":\"Missing body\"}");
                return;
            }
            auto* buffer = static_cast<HttpBodyBuffer*>(request->_tempObject);
            if (buffer->received != buffer->capacity) {
                free(buffer);
                request->_tempObject = nullptr;
                request->send(400, "application/json", "{\"error\":\"Incomplete request body\"}");
                return;
            }
            JsonDocument doc;
            DeserializationError err = deserializeJson(doc, buffer->data(), buffer->received);
            free(buffer);
            request->_tempObject = nullptr;

            if (err) {
                request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
                return;
            }

            const bool simulate = doc["simulateFromSpeed"] | false;
            simRuntime_->setSimHeartRateFromSpeed(simulate);
            request->send(200, "application/json", "{\"status\":\"staged\"}");
        },
        nullptr,
        [](AsyncWebServerRequest* request, uint8_t* data, size_t len, size_t index, size_t total) {
            handleRequestBodyChunk(request, data, len, index, total, 2048, "{\"error\":\"Payload too large\"}");
        }
    );
#endif // STRIDECONTROL_TESTBENCH
}

void WebServerManager::captureLastKnownGoodSnapshot() {
    lastKnownGoodSnapshot_.speed = SettingsService::instance().getSpeedConfig();
    lastKnownGoodSnapshot_.incline = SettingsService::instance().getInclineConfig();
    lastKnownGoodSnapshot_.maintenance = SettingsService::instance().getMaintenanceConfig();
    lastKnownGoodSnapshot_.ramp = SettingsService::instance().getRampCalibrationConfig();
    lastKnownGoodSnapshot_.hold = SettingsService::instance().getHoldCalibrationConfig();
    lastKnownGoodSnapshot_.bleStackEnabled = SettingsService::instance().getBleStackEnabled();
    const SystemSettings* cur = SettingsService::instance().getActiveSettings();
    if (cur != nullptr) {
        if (!lastKnownGoodSnapshot_.settings) {
            lastKnownGoodSnapshot_.settings = makeSystemSettings();
        }
        if (lastKnownGoodSnapshot_.settings) {
            *lastKnownGoodSnapshot_.settings = *cur;
        }
    }
    lastKnownGoodSnapshot_.capturedAtMs = millis();
    lastKnownGoodSnapshot_.valid = true;
}

bool WebServerManager::rollbackToLastKnownGood(char* errBuf, size_t errBufLen) {
    auto setErr = [&](const char* msg) {
        if (errBuf && errBufLen > 0) {
            strncpy(errBuf, msg, errBufLen - 1);
            errBuf[errBufLen - 1] = '\0';
        }
    };

    if (!lastKnownGoodSnapshot_.valid) {
        setErr("No valid snapshot available");
        return false;
    }

    bool allOk = true;
    if (!SettingsService::instance().saveSpeedConfig(lastKnownGoodSnapshot_.speed)) {
        allOk = false;
        setErr("Failed to rollback SpeedConfig");
    }
    if (!SettingsService::instance().saveInclineConfig(lastKnownGoodSnapshot_.incline)) {
        allOk = false;
        setErr("Failed to rollback InclineConfig");
    }
    if (!SettingsService::instance().saveMaintenanceConfig(lastKnownGoodSnapshot_.maintenance)) {
        allOk = false;
        setErr("Failed to rollback MaintenanceConfig");
    }
    if (!SettingsService::instance().saveRampCalibrationConfig(lastKnownGoodSnapshot_.ramp)) {
        allOk = false;
        setErr("Failed to rollback RampCalibrationConfig");
    }
    if (!SettingsService::instance().saveHoldCalibrationConfig(lastKnownGoodSnapshot_.hold)) {
        allOk = false;
        setErr("Failed to rollback HoldCalibrationConfig");
    }
    if (!SettingsService::instance().saveBleStackEnabled(lastKnownGoodSnapshot_.bleStackEnabled)) {
        allOk = false;
        setErr("Failed to rollback BleConfig");
    }
    if (lastKnownGoodSnapshot_.settings) {
        char sErr[128]{};
        if (!SettingsService::instance().updateSystemSettings(*lastKnownGoodSnapshot_.settings, sErr, sizeof(sErr))) {
            allOk = false;
            setErr(sErr[0] ? sErr : "Failed to rollback SystemSettings");
        } else {
            SettingsService::instance().commitUsersJson();
        }
    }

    if (speedSensor_ != nullptr) {
        speedSensor_->setCalibrationFactor(lastKnownGoodSnapshot_.speed.sensorCalibrationFactor);
    }
    if (commandStager_ != nullptr) {
        commandStager_->onSpeedConfigUpdated(lastKnownGoodSnapshot_.speed);
        commandStager_->onMaintenanceConfigUpdated(lastKnownGoodSnapshot_.maintenance);
    }
    if (systemManager_ != nullptr) {
        systemManager_->onSpeedConfigUpdated(lastKnownGoodSnapshot_.speed);
        systemManager_->onMaintenanceConfigUpdated(lastKnownGoodSnapshot_.maintenance);
        systemManager_->getControlRuntime().onHoldConfigUpdated(lastKnownGoodSnapshot_.hold);
        if (auto* orch = systemManager_->getOrchestrator()) {
            if (auto* imu = orch->getImuInterface()) {
                imu->applyZeroAngleDeg(lastKnownGoodSnapshot_.incline.imuZeroAngleDeg);
            }
        }
    }

    return allOk;
}

} // namespace stridecontrol
