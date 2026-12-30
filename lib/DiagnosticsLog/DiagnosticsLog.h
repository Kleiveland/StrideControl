#pragma once
#include <Arduino.h>

namespace stridecontrol {

class DiagnosticsLog {
public:
    static DiagnosticsLog& instance();

    void addEntry(const char* message);
    void addEntryf(const char* fmt, ...);

    // Writes up to maxEntries newest buffered entries (0 = all), oldest to newest, to the given stream.
    void dumpTo(Print& output, size_t maxEntries = 0) const;
    // Builds a single pre-allocated String snapshot (safe for async_tcp without chunk realloc churn).
    void formatTo(String& out, size_t maxEntries = 0) const;

private:
    DiagnosticsLog() = default;

    static constexpr size_t kMaxEntries = 150;
    static constexpr size_t kMaxEntryLength = 128;

    char entries_[kMaxEntries][kMaxEntryLength] = {};
    uint32_t entryTimestampMs_[kMaxEntries] = {0};
    size_t writeIndex_ = 0;
    size_t count_ = 0;
    mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};

} // namespace stridecontrol

