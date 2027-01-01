#pragma once

namespace stridecontrol {

// Returns the always-fresh firmware build identifier (<git-short-hash>[-dirty]-<YYYYMMDD-HHMMSS>).
// Defined in its own tiny translation unit (FwBuildInfo.cpp) so every build updates fw_build
// without triggering recompilation of embedded Web-UI PROGMEM arrays.
const char* getFwBuild();

} // namespace stridecontrol
