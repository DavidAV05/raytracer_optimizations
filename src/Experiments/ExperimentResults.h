#pragma once

#include <cstddef>
#include <string>

#include "ExperimentStats.h"

struct ExperimentResult {
    std::string algorithm;
    std::string camera;

    std::size_t totalRays = 0;
    std::size_t hitRays = 0;
    std::size_t missRays = 0;
    std::size_t mismatches = 0;

    ExperimentStats metrics;
};