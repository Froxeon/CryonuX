#include "cryo/core/Version.h"

namespace cryo
{

Version engineVersion()
{
    return Version{0, 1, 0};
}

const char* engineVersionString()
{
    return "0.1.0";
}

const char* scalarTypeName()
{
    return sizeof(Scalar) == sizeof(double) ? "double" : "float";
}

} // namespace cryo