#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "../BVH-Emre/TraversalStats.h"

struct ExperimentMetric {
    std::uint64_t total = 0;

    std::uint64_t minimum =
        std::numeric_limits<std::uint64_t>::max();

    std::uint64_t maximum = 0;

    std::size_t samples = 0;

    void add(const std::uint64_t value) {
        total += value;
        minimum = std::min(minimum, value);
        maximum = std::max(maximum, value);
        ++samples;
    }

    [[nodiscard]] double average() const {
        return samples == 0
            ? 0.0
            : static_cast<double>(total) /
              static_cast<double>(samples);
    }

    [[nodiscard]] std::uint64_t minValue() const {
        return samples == 0 ? 0 : minimum;
    }
};

struct ExperimentStats {
    ExperimentMetric traversalSteps;
    ExperimentMetric boundsTests;
    ExperimentMetric triangleTests;

    void add(const TraversalStats& stats) {
        traversalSteps.add(stats.traversalSteps);
        boundsTests.add(stats.boundsTests);
        triangleTests.add(stats.intersectionTests);
    }
};