#pragma once

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "cryo/core/Types.h"

namespace cryo::test
{

using TestFn = void (*)();

struct TestCase
{
    const char* suite;
    const char* name;
    TestFn fn;
};

/// 测试注册表。由 Registrar 在静态初始化期填充。
std::vector<TestCase>& registry();

struct Registrar
{
    Registrar(const char* suite, const char* name, TestFn fn) { registry().push_back(TestCase{suite, name, fn}); }
};

struct TestAbort
{
};

void reportFailure(const char* file, int line, const std::string& message);

[[noreturn]] void abortTest(const char* file, int line, const std::string& message);

int failureCount();

double defaultTolerance();

/// 相对 + 绝对混合容差比较：|a-b| <= tol * (1 + max(|a|,|b|))。
template <typename T>
bool approx(T a, T b, double tolerance)
{
    const double lhs = static_cast<double>(a);
    const double rhs = static_cast<double>(b);
    const double diff = std::fabs(lhs - rhs);
    const double scale = 1.0 + std::max(std::fabs(lhs), std::fabs(rhs));
    return diff <= tolerance * scale;
}

void checkApprox(const char* file,
                 int line,
                 const char* lhsExpr,
                 const char* rhsExpr,
                 double lhs,
                 double rhs,
                 double tolerance);

/// 运行全部测试；argc/argv 支持用子串过滤用例名。
int runAll(int argc, char** argv);

} // namespace cryo::test

// ---------------------------------------------------------------------------
// 用例定义
// ---------------------------------------------------------------------------

#define CRYO_TEST(suite, name)                                                                        \
    static void cryoTest_##suite##_##name();                                                          \
    static ::cryo::test::Registrar cryoRegistrar_##suite##_##name(#suite, #name,                       \
                                                                 &cryoTest_##suite##_##name);         \
    static void cryoTest_##suite##_##name()

// ---------------------------------------------------------------------------
// 断言
// ---------------------------------------------------------------------------

#define CRYO_CHECK(condition)                                                                         \
    do                                                                                                \
    {                                                                                                 \
        if (!(condition))                                                                             \
        {                                                                                             \
            ::cryo::test::reportFailure(__FILE__, __LINE__, "CHECK 失败: " #condition);                 \
        }                                                                                             \
    } while (false)

#define CRYO_REQUIRE(condition)                                                                       \
    do                                                                                                \
    {                                                                                                 \
        if (!(condition))                                                                             \
        {                                                                                             \
            ::cryo::test::abortTest(__FILE__, __LINE__, "REQUIRE 失败: " #condition);                   \
        }                                                                                             \
    } while (false)

#define CRYO_CHECK_APPROX(lhs, rhs)                                                                   \
    ::cryo::test::checkApprox(__FILE__,                                                               \
                              __LINE__,                                                               \
                              #lhs,                                                                   \
                              #rhs,                                                                   \
                              static_cast<double>(lhs),                                               \
                              static_cast<double>(rhs),                                               \
                              ::cryo::test::defaultTolerance())

#define CRYO_CHECK_APPROX_TOL(lhs, rhs, tolerance)                                                    \
    ::cryo::test::checkApprox(__FILE__,                                                               \
                              __LINE__,                                                               \
                              #lhs,                                                                   \
                              #rhs,                                                                   \
                              static_cast<double>(lhs),                                               \
                              static_cast<double>(rhs),                                               \
                              static_cast<double>(tolerance))

// 文件必须以换行结尾：宏定义的续行符不能落在 EOF 上（GCC 会报 -Werror 错误）。