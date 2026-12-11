#include "TestFramework.h"

#include <algorithm>

namespace cryo::test
{
namespace
{
int gFailureCount = 0;
int gCurrentFailureCount = 0;
} // namespace

std::vector<TestCase>& registry()
{
    static std::vector<TestCase> cases;
    return cases;
}

double defaultTolerance()
{
    return static_cast<double>(std::numeric_limits<Scalar>::epsilon()) * 64.0;
}

void reportFailure(const char* file, int line, const std::string& message)
{
    ++gFailureCount;
    ++gCurrentFailureCount;
    std::printf("      %s:%d: %s\n", file, line, message.c_str());
}

void abortTest(const char* file, int line, const std::string& message)
{
    reportFailure(file, line, message);
    throw TestAbort{};
}

int failureCount()
{
    return gFailureCount;
}

void checkApprox(const char* file,
                 int line,
                 const char* lhsExpr,
                 const char* rhsExpr,
                 double lhs,
                 double rhs,
                 double tolerance)
{
    if (!approx(lhs, rhs, tolerance))
    {
        char buffer[512];
        std::snprintf(buffer, sizeof(buffer), "CHECK_APPROX 失败: %s = %.9g, %s = %.9g (tol = %.3g)",
                      lhsExpr, lhs, rhsExpr, rhs, tolerance);
        reportFailure(file, line, buffer);
    }
}

int runAll(int argc, char** argv)
{
    const char* filter = (argc > 1) ? argv[1] : nullptr;

    auto& cases = registry();
    // 排序保证输出顺序稳定，便于日志比对。
    std::sort(cases.begin(), cases.end(), [](const TestCase& a, const TestCase& b) {
        const int bySuite = std::strcmp(a.suite, b.suite);
        return bySuite != 0 ? bySuite < 0 : std::strcmp(a.name, b.name) < 0;
    });

    int executed = 0;
    int failedCases = 0;

    for (const TestCase& testCase : cases)
    {
        char fullName[256];
        std::snprintf(fullName, sizeof(fullName), "%s.%s", testCase.suite, testCase.name);

        if (filter != nullptr && std::strstr(fullName, filter) == nullptr)
        {
            continue;
        }

        ++executed;
        gCurrentFailureCount = 0;
        std::printf("[ RUN      ] %s\n", fullName);

        try
        {
            testCase.fn();
        }
        catch (const TestAbort&)
        {
            // 已记录失败详情，继续跑下一个用例。
        }
        catch (const std::exception& e)
        {
            reportFailure(__FILE__, __LINE__, std::string("未捕获异常: ") + e.what());
        }
        catch (...)
        {
            reportFailure(__FILE__, __LINE__, "未捕获异常");
        }

        if (gCurrentFailureCount == 0)
        {
            std::printf("[       OK ] %s\n", fullName);
        }
        else
        {
            ++failedCases;
            std::printf("[  FAILED  ] %s\n", fullName);
        }
    }

    std::printf("\n%d 个用例执行，%d 个失败，标量类型 = %s\n", executed, failedCases,
                sizeof(Scalar) == sizeof(double) ? "double" : "float");

    return failedCases == 0 ? 0 : 1;
}

} // namespace cryo::test