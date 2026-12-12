#pragma once

#include <filesystem>
#include <fstream>
#include <string>

#include "ExperimentResults.h"

class CsvWriter final {
public:
    explicit CsvWriter(
        const std::filesystem::path& outputDirectory
    );

    // Primary ray results.
    void writeRay(
        const std::string& algorithm,
        const std::string& camera,
        std::size_t rayIndex,
        bool hit,
        const TraversalStats& stats
    );

    void writeSummary(const ExperimentResult& result);

    // Shadow ray results.
    void writeShadowRay(
        const std::string& algorithm,
        const std::string& camera,
        const ShadowRayRecord& result
    );

    void writeShadowSummary(
        const ShadowExperimentResult& result
    );
    // Diffuse-bounce ray results.
    void writeDiffuseRay(
        const std::string& algorithm,
        const std::string& camera,
        const DiffuseRayRecord& result
    );

    void writeDiffuseSummary(
        const DiffuseExperimentResult& result
    );

    // Ambient-occlusion ray results.
    void writeAORay(
        const std::string& algorithm,
        const std::string& camera,
        const AORayRecord& result
    );

    void writeAOSummary(
        const AOExperimentResult& result
    );

private:
    std::ofstream rayCsv_;
    std::ofstream summaryCsv_;

    std::ofstream shadowRayCsv_;
    std::ofstream shadowSummaryCsv_;

    std::ofstream diffuseRayCsv_;
    std::ofstream diffuseSummaryCsv_;

    std::ofstream aoRayCsv_;
    std::ofstream aoSummaryCsv_;
};