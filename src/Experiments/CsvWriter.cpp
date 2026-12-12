#include "CsvWriter.h"

#include <iomanip>
#include <stdexcept>

CsvWriter::CsvWriter(
    const std::filesystem::path& outputDirectory
) {
    std::filesystem::create_directories(outputDirectory);

    const auto rayPath = outputDirectory / "ray_results.csv";
    const auto summaryPath = outputDirectory / "summary.csv";

    rayCsv_.open(rayPath, std::ios::out | std::ios::trunc);
    summaryCsv_.open(summaryPath, std::ios::out | std::ios::trunc);

    if (!rayCsv_) {
        throw std::runtime_error(
            "Could not create ray CSV: " + rayPath.string()
        );
    }

    if (!summaryCsv_) {
        throw std::runtime_error(
            "Could not create summary CSV: " + summaryPath.string()
        );
    }

    rayCsv_
        << "Algorithm,Camera,RayIndex,Hit,"
        << "TraversalSteps,BoundsTests,TriangleTests\n";

    summaryCsv_
        << "Algorithm,Camera,TotalRays,HitRays,MissRays,"
        << "AvgTraversalSteps,MinTraversalSteps,MaxTraversalSteps,"
        << "AvgBoundsTests,MinBoundsTests,MaxBoundsTests,"
        << "AvgTriangleTests,MinTriangleTests,MaxTriangleTests\n";

    summaryCsv_ << std::fixed << std::setprecision(6);
}

void CsvWriter::writeRay(
    const std::string& algorithm,
    const std::string& camera,
    const std::size_t rayIndex,
    const bool hit,
    const TraversalStats& stats
) {
    rayCsv_
        << algorithm << ','
        << camera << ','
        << rayIndex << ','
        << (hit ? 1 : 0) << ','
        << stats.traversalSteps << ','
        << stats.boundsTests << ','
        << stats.intersectionTests
        << '\n';
}

void CsvWriter::writeSummary(const ExperimentResult& result) {
    const auto& traversal = result.metrics.traversalSteps;
    const auto& bounds = result.metrics.boundsTests;
    const auto& triangles = result.metrics.triangleTests;

    summaryCsv_
        << result.algorithm << ','
        << result.camera << ','
        << result.totalRays << ','
        << result.hitRays << ','
        << result.missRays << ','

        << traversal.average() << ','
        << traversal.minValue() << ','
        << traversal.maximum << ','

        << bounds.average() << ','
        << bounds.minValue() << ','
        << bounds.maximum << ','

        << triangles.average() << ','
        << triangles.minValue() << ','
        << triangles.maximum
        << '\n';
}