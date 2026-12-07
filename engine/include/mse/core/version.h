#pragma once

#include <string>

namespace mse
{
    // Version of this project, e.g. "0.1.0".
    std::string getVersion();
    // Version of the msim-core the program was built with (the pinned tag, or a local checkout): "0.7.0".
    std::string getMsimCoreVersion();
}
