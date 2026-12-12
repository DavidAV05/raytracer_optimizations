#include "CsvWriter.h"

#include <iomanip>
#include <stdexcept>

CsvWriter::CsvWriter(
    const std::filesystem::path& outputDirectory
) {
    std::filesystem::create_directories(outputDirectory);

    const auto rayPath =
        outputDirectory / "ray_results.csv";

    const auto summaryPath =
        outputDirectory / "summary.csv";

    const auto shadowRayPath =
        outputDirectory / "shadow_ray_results.csv";

    const auto shadowSummaryPath =
        outputDirectory / "shadow_summary.csv";

    const auto diffuseRayPath =
    outputDirectory / "diffuse_ray_results.csv";

    const auto diffuseSummaryPath =
        outputDirectory / "diffuse_summary.csv";

    const auto aoRayPath =
        outputDirectory / "ao_ray_results.csv";

    const auto aoSummaryPath =
        outputDirectory / "ao_summary.csv";

    diffuseRayCsv_.open(
        diffuseRayPath,
        std::ios::out | std::ios::trunc
    );

    diffuseSummaryCsv_.open(
        diffuseSummaryPath,
        std::ios::out | std::ios::trunc
    );

    aoRayCsv_.open(
        aoRayPath,
        std::ios::out | std::ios::trunc
    );

    aoSummaryCsv_.open(
        aoSummaryPath,
        std::ios::out | std::ios::trunc
    );

    rayCsv_.open(rayPath, std::ios::out | std::ios::trunc);
    summaryCsv_.open(summaryPath, std::ios::out | std::ios::trunc);

    shadowRayCsv_.open(
        shadowRayPath,
        std::ios::out | std::ios::trunc
    );

    shadowSummaryCsv_.open(
        shadowSummaryPath,
        std::ios::out | std::ios::trunc
    );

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

    if (!shadowRayCsv_) {
        throw std::runtime_error(
            "Could not create shadow ray CSV: "
            + shadowRayPath.string()
        );
    }

    if (!shadowSummaryCsv_) {
        throw std::runtime_error(
            "Could not create shadow summary CSV: "
            + shadowSummaryPath.string()
        );
    }
    if (!diffuseRayCsv_) {
        throw std::runtime_error(
            "Could not create diffuse ray CSV: " +
            diffuseRayPath.string()
        );
    }

    if (!diffuseSummaryCsv_) {
        throw std::runtime_error(
            "Could not create diffuse summary CSV: " +
            diffuseSummaryPath.string()
        );
    }

    if (!aoRayCsv_) {
        throw std::runtime_error(
            "Could not create AO ray CSV: " +
            aoRayPath.string()
        );
    }

    if (!aoSummaryCsv_) {
        throw std::runtime_error(
            "Could not create AO summary CSV: " +
            aoSummaryPath.string()
        );
    }

    // Primary ray CSV.
    rayCsv_
        << "Algorithm,Camera,RayIndex,Hit,"
        << "TraversalSteps,TriangleTests\n";

    // Primary summary CSV.
    summaryCsv_
        << "Algorithm,Camera,TotalRays,HitRays,MissRays,"
        << "AvgTraversalSteps,MinTraversalSteps,MaxTraversalSteps,"
        << "AvgTriangleTests,MinTriangleTests,MaxTriangleTests\n";

    // Shadow ray CSV.
    shadowRayCsv_
        << "Algorithm,Camera,PrimaryRayIndex,LightIndex,"
        << "IntersectionQueries,OpaqueBlocked,"
        << "TraversalSteps,TriangleTests\n";

    // Shadow summary CSV.
    shadowSummaryCsv_
        << "Algorithm,Camera,TotalShadowRays,OpaqueBlockedRays,"
        << "TotalIntersectionQueries,"
        << "AvgTraversalSteps,MinTraversalSteps,MaxTraversalSteps,"
        << "AvgTriangleTests,MinTriangleTests,MaxTriangleTests\n";

    summaryCsv_ << std::fixed << std::setprecision(6);
    shadowSummaryCsv_ << std::fixed << std::setprecision(6);

    // Diffuse-bounce ray CSV.
    diffuseRayCsv_
        << "Algorithm,Camera,PrimaryRayIndex,SampleIndex,"
        << "Hit,TraversalSteps,TriangleTests\n";

    diffuseSummaryCsv_
        << "Algorithm,Camera,TotalDiffuseRays,HitRays,"
        << "AvgTraversalSteps,MinTraversalSteps,MaxTraversalSteps,"
        << "AvgTriangleTests,MinTriangleTests,MaxTriangleTests\n";

    // Ambient-occlusion ray CSV.
    aoRayCsv_
        << "Algorithm,Camera,PrimaryRayIndex,SampleIndex,"
        << "Occluded,TraversalSteps,TriangleTests\n";

    aoSummaryCsv_
        << "Algorithm,Camera,TotalAORays,OccludedRays,UnoccludedRays,"
        << "AvgTraversalSteps,MinTraversalSteps,MaxTraversalSteps,"
        << "AvgTriangleTests,MinTriangleTests,MaxTriangleTests\n";

    diffuseSummaryCsv_ << std::fixed << std::setprecision(6);
    aoSummaryCsv_ << std::fixed << std::setprecision(6);
}

// =============================================================
// PRIMARY RAYS
// =============================================================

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
        << stats.intersectionTests
        << '\n';
}

void CsvWriter::writeSummary(
    const ExperimentResult& result
) {
    const auto& traversal =
        result.metrics.traversalSteps;

    const auto& triangles =
        result.metrics.triangleTests;

    summaryCsv_
        << result.algorithm << ','
        << result.camera << ','
        << result.totalRays << ','
        << result.hitRays << ','
        << result.missRays << ','

        << traversal.average() << ','
        << traversal.minValue() << ','
        << traversal.maximum << ','

        << triangles.average() << ','
        << triangles.minValue() << ','
        << triangles.maximum
        << '\n';
}

// =============================================================
// SHADOW RAYS
// =============================================================

void CsvWriter::writeShadowRay(
    const std::string& algorithm,
    const std::string& camera,
    const ShadowRayRecord& result
) {
    shadowRayCsv_
        << algorithm << ','
        << camera << ','
        << result.primaryRayIndex << ','
        << result.lightIndex << ','
        << result.intersectionQueries << ','
        << (result.blockedByOpaqueObject ? 1 : 0) << ','
        << result.traversalSteps << ','
        << result.triangleTests
        << '\n';
}

void CsvWriter::writeShadowSummary(
    const ShadowExperimentResult& result
) {
    const auto& traversal =
        result.traversalSteps;

    const auto& triangles =
        result.triangleTests;

    shadowSummaryCsv_
        << result.algorithm << ','
        << result.camera << ','
        << result.totalShadowRays << ','
        << result.opaqueBlockedRays << ','
        << result.totalIntersectionQueries << ','

        << traversal.average() << ','
        << traversal.minValue() << ','
        << traversal.maximum << ','

        << triangles.average() << ','
        << triangles.minValue() << ','
        << triangles.maximum
        << '\n';
}

// =============================================================
// DIFFUSE BOUNCE RAYS
// =============================================================

void CsvWriter::writeDiffuseRay(
    const std::string& algorithm,
    const std::string& camera,
    const DiffuseRayRecord& result
) {
    diffuseRayCsv_
        << algorithm << ','
        << camera << ','
        << result.primaryRayIndex << ','
        << result.sampleIndex << ','
        << (result.hit ? 1 : 0) << ','
        << result.traversalSteps << ','
        << result.triangleTests
        << '\n';
}

void CsvWriter::writeDiffuseSummary(
    const DiffuseExperimentResult& result
) {
    const auto& traversal = result.traversalSteps;
    const auto& triangles = result.triangleTests;

    diffuseSummaryCsv_
        << result.algorithm << ','
        << result.camera << ','
        << result.totalDiffuseRays << ','
        << result.hitRays << ','
        << traversal.average() << ','
        << traversal.minValue() << ','
        << traversal.maximum << ','
        << triangles.average() << ','
        << triangles.minValue() << ','
        << triangles.maximum
        << '\n';
}

// =============================================================
// AMBIENT OCCLUSION RAYS
// =============================================================

void CsvWriter::writeAORay(
    const std::string& algorithm,
    const std::string& camera,
    const AORayRecord& result
) {
    aoRayCsv_
        << algorithm << ','
        << camera << ','
        << result.primaryRayIndex << ','
        << result.sampleIndex << ','
        << (result.occluded ? 1 : 0) << ','
        << result.traversalSteps << ','
        << result.triangleTests
        << '\n';
}

void CsvWriter::writeAOSummary(
    const AOExperimentResult& result
) {
    const auto& traversal = result.traversalSteps;
    const auto& triangles = result.triangleTests;

    const std::size_t unoccludedRays =
        result.totalAORays - result.occludedRays;

    aoSummaryCsv_
        << result.algorithm << ','
        << result.camera << ','
        << result.totalAORays << ','
        << result.occludedRays << ','
        << unoccludedRays << ','
        << traversal.average() << ','
        << traversal.minValue() << ','
        << traversal.maximum << ','
        << triangles.average() << ','
        << triangles.minValue() << ','
        << triangles.maximum
        << '\n';
}