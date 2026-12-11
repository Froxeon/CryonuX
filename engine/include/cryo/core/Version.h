#pragma once

#include "cryo/core/Types.h"

namespace cryo
{

struct Version
{
    int major;
    int minor;
    int patch;
};

Version engineVersion();

const char* engineVersionString();

/// 当前标量类型名（"float" / "double"），确定性回归与环境自检时打印。
const char* scalarTypeName();

} // namespace cryo