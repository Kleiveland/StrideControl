#include "FwBuildInfo.h"
#include "generated/fw_build.h"

namespace stridecontrol {

const char* getFwBuild() {
    return STRIDECONTROL_FW_BUILD;
}

} // namespace stridecontrol
