#include <cstdio>
#include <cstring>

#include "TestFramework.h"

int main(int argc, char** argv)
{
    const char* filter = (argc > 1) ? argv[1] : nullptr;

    int run = 0;
    int failed = 0;
    for (const auto& c : TestFw::Registry())
    {
        const std::string full = std::string(c.suite) + "." + c.name;
        if (filter != nullptr && full.find(filter) == std::string::npos)
        {
            continue;
        }

        TestFw::CurrentFailures() = 0;
        c.fn();
        ++run;
        if (TestFw::CurrentFailures() != 0)
        {
            ++failed;
            std::printf("[ FAILED ] %s\n", full.c_str());
        }
        else
        {
            std::printf("[   OK   ] %s\n", full.c_str());
        }
    }

    std::printf("\n%d tests run, %d failed\n", run, failed);
    return (failed == 0) ? 0 : 1;
}
