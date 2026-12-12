#pragma once

#include <filesystem>
#include <fstream>
#include <string>

#include "ExperimentResults.h"

class CsvWriter final {
public:
    explicit CsvWriter(const std::filesystem::path& outputDirectory);

    void writeRay(
        const std::string& algorithm,
        const std::string& camera,
        std::size_t rayIndex,
        bool hit,
        const TraversalStats& stats
    );

    void writeSummary(const ExperimentResult& result);

private:
    std::ofstream rayCsv_;
    std::ofstream summaryCsv_;
};