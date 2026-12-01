#include "trt_runtime.hpp"
#include <cstdlib>
#include <iostream>
int main()
{
    try
    {
        for (const auto &spec : {std::pair<const char *, size_t>{"B54_STONE_ENGINE", 5}, {"B54_LOGO_ENGINE", 32}})
        {
            const char *path = std::getenv(spec.first);
            if (!path || !*path)
                continue;
            nvwa_trt::Engine engine(path, spec.second, false, spec.first, true);
            nvwa_trt::selfCheck(engine, 3);
        }
        return 0;
    }
    catch (const std::exception &e)
    {
        std::cerr << "[B54] Auxiliary model preflight failed: " << e.what()
                  << "\nStone requires raw 5-channel YOLO11 Detect; Logo requires raw 32-channel nine-point Pose.\n";
        return 1;
    }
}
