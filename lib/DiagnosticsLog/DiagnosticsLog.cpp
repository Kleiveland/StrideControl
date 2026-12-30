#include "DiagnosticsLog.h"
#include <cstdarg>
#include <cstring>
#include <new>

namespace stridecontrol {

DiagnosticsLog& DiagnosticsLog::instance() {
    static DiagnosticsLog inst;
    return inst;
}

void DiagnosticsLog::addEntry(const char* message) {
    portENTER_CRITICAL(&mux_);
    strncpy(entries_[writeIndex_], message, kMaxEntryLength - 1);
    entries_[writeIndex_][kMaxEntryLength - 1] = '\0';
    entryTimestampMs_[writeIndex_] = millis();
    writeIndex_ = (writeIndex_ + 1) % kMaxEntries;
    if (count_ < kMaxEntries) {
        count_++;
    }
    portEXIT_CRITICAL(&mux_);
}

void DiagnosticsLog::addEntryf(const char* fmt, ...) {
    char buffer[kMaxEntryLength];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);
    addEntry(buffer);
}

void DiagnosticsLog::dumpTo(Print& output, size_t maxEntries) const {
    String snap;
    formatTo(snap, maxEntries);
    if (snap.length() > 0) {
        output.print(snap);
    }
}

void DiagnosticsLog::formatTo(String& out, size_t maxEntries) const {
    out = "";
    struct LogCopy {
        uint32_t ts;
        char msg[kMaxEntryLength];
    };

    portENTER_CRITICAL(&mux_);
    const size_t total = count_;
    portEXIT_CRITICAL(&mux_);

    if (total == 0) {
        return;
    }

    const size_t want = (maxEntries > 0 && maxEntries < total) ? maxEntries : total;
    LogCopy* copyBuffer = new (std::nothrow) LogCopy[want];
    if (copyBuffer == nullptr) {
        return;
    }

    portENTER_CRITICAL(&mux_);
    const size_t currentTotal = count_;
    const size_t currentStart = (currentTotal < kMaxEntries) ? 0 : writeIndex_;
    const size_t copyCount = (currentTotal < want) ? currentTotal : want;
    const size_t skip = (currentTotal > copyCount) ? (currentTotal - copyCount) : 0;
    for (size_t i = 0; i < copyCount; ++i) {
        const size_t idx = (currentStart + skip + i) % kMaxEntries;
        copyBuffer[i].ts = entryTimestampMs_[idx];
        std::memcpy(copyBuffer[i].msg, entries_[idx], kMaxEntryLength);
        copyBuffer[i].msg[kMaxEntryLength - 1] = '\0';
    }
    portEXIT_CRITICAL(&mux_);

    // Format into one pre-reserved String completely outside the critical section
    out.reserve(copyCount * 88 + 64);
    char line[kMaxEntryLength + 24];
    for (size_t i = 0; i < copyCount; ++i) {
        const int n = snprintf(line, sizeof(line), "[%lu ms] %s\n",
                               static_cast<unsigned long>(copyBuffer[i].ts), copyBuffer[i].msg);
        if (n > 0) {
            out += line;
        }
    }

    delete[] copyBuffer;
}

} // namespace stridecontrol

