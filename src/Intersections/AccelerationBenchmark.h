#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "SceneAccelerationAdapter.h"
#include "../BVH-Emre/BVH.h"
#include "../BVH-Emre/BVH4.h"
#include "../BVH-Emre/TraversalStats.h"
#include "../KD-Tree/KDTree.h"
#include "Hittable.h"
#include "../Scene/Scene.h"

struct ExperimentCamera {
    std::string name;
    Point3 position;
};

struct ExperimentMetric {
    std::uint64_t total = 0;
    std::uint64_t minimum =
        std::numeric_limits<std::uint64_t>::max();
    std::uint64_t maximum = 0;

    void add(std::uint64_t value) {
        total += value;
        minimum = std::min(minimum, value);
        maximum = std::max(maximum, value);
    }

    [[nodiscard]] double average(std::size_t count) const {
        return count == 0
            ? 0.0
            : static_cast<double>(total) /
              static_cast<double>(count);
    }
};

struct ExperimentResult {
    std::string algorithm;
    std::string camera;

    std::size_t totalRays = 0;
    std::size_t hitRays = 0;
    std::size_t missRays = 0;
    std::size_t mismatches = 0;

    ExperimentMetric traversalSteps;
    ExperimentMetric boundsTests;
    ExperimentMetric triangleTests;
};

inline std::vector<Ray> generateExperimentRays(
    const Point3& cameraPosition,
    const Point3& target,
    std::size_t width,
    std::size_t height,
    double verticalFov
) {
    constexpr double pi = 3.14159265358979323846;

    const double aspectRatio =
        static_cast<double>(width) / height;

    const double halfHeight =
        std::tan(verticalFov * pi / 360.0);

    const double halfWidth = aspectRatio * halfHeight;

    const Vec3 forward =
        (target - cameraPosition).normalized();

    Vec3 worldUp{0.0, 1.0, 0.0};

    if (std::abs(forward.dot(worldUp)) > 0.99) {
        worldUp = Vec3{0.0, 0.0, 1.0};
    }

    const Vec3 right =
        forward.cross(worldUp).normalized();

    const Vec3 cameraUp =
        right.cross(forward).normalized();

    std::vector<Ray> rays;
    rays.reserve(width * height);

    for (std::size_t y = 0; y < height; ++y) {
        for (std::size_t x = 0; x < width; ++x) {
            const double u =
                (static_cast<double>(x) + 0.5) / width;

            const double v =
                (static_cast<double>(y) + 0.5) / height;

            const double horizontal = (2.0 * u - 1.0) * halfWidth;
            const double vertical = (1.0 - 2.0 * v) * halfHeight;

            const Vec3 direction = (
                forward +
                right * horizontal +
                cameraUp * vertical
            ).normalized();

            rays.emplace_back(cameraPosition, direction);
        }
    }

    return rays;
}

template <typename Acceleration>
inline ExperimentResult runExperimentCamera(
    const Acceleration& acceleration,
    const HittableList& bruteForceReference,
    const ExperimentCamera& camera,
    const std::vector<Ray>& rays,
    const std::string& algorithm,
    std::ofstream& rayCsv
) {
    ExperimentResult result;

    result.algorithm = algorithm;
    result.camera = camera.name;
    result.totalRays = rays.size();

    const Interval interval{
        0.001,
        std::numeric_limits<double>::infinity()
    };

    for (std::size_t i = 0; i < rays.size(); ++i) {
        HitRecord record;
        HitRecord referenceRecord;
        TraversalStats stats;

        const bool hit = acceleration.hit(
            rays[i], interval, record, stats
        );

        const bool referenceHit = bruteForceReference.hit(
            rays[i], interval, referenceRecord
        );

        if (hit) {
            ++result.hitRays;
        } else {
            ++result.missRays;
        }

        // Compare both hit/miss and nearest intersection distance.
        bool mismatch = hit != referenceHit;

        if (hit && referenceHit) {
            const double scale = std::max(
                1.0,
                std::max(std::abs(record.t), std::abs(referenceRecord.t))
            );

            mismatch =
                std::abs(record.t - referenceRecord.t) > 1e-6 * scale;
        }

        if (mismatch) {
            ++result.mismatches;
        }

        result.traversalSteps.add(stats.traversalSteps);
        result.boundsTests.add(stats.boundsTests);
        result.triangleTests.add(stats.intersectionTests);

        rayCsv
            << algorithm << ','
            << camera.name << ','
            << i << ','
            << (hit ? 1 : 0) << ','
            << stats.traversalSteps << ','
            << stats.boundsTests << ','
            << stats.intersectionTests
            << '\n';
    }

    std::cout
        << algorithm << " / " << camera.name
        << " | hits: " << result.hitRays
        << " | misses: " << result.missRays
        << " | mismatches: " << result.mismatches
        << '\n';

    return result;
}

inline void writeExperimentSummary(
    const std::vector<ExperimentResult>& results,
    const std::string& path
) {
    std::ofstream csv(path);

    if (!csv) {
        throw std::runtime_error(
            "Could not create summary CSV: " + path
        );
    }

    csv
        << "Algorithm,Camera,TotalRays,HitRays,MissRays,"
        << "AvgTraversalSteps,MinTraversalSteps,MaxTraversalSteps,"
        << "AvgBoundsTests,MinBoundsTests,MaxBoundsTests,"
        << "AvgTriangleTests,MinTriangleTests,MaxTriangleTests\n";

    csv << std::fixed << std::setprecision(6);

    for (const auto& result : results) {
        csv
            << result.algorithm << ','
            << result.camera << ','
            << result.totalRays << ','
            << result.hitRays << ','
            << result.missRays << ','

            << result.traversalSteps.average(result.totalRays) << ','
            << result.traversalSteps.minimum << ','
            << result.traversalSteps.maximum << ','

            << result.boundsTests.average(result.totalRays) << ','
            << result.boundsTests.minimum << ','
            << result.boundsTests.maximum << ','

            << result.triangleTests.average(result.totalRays) << ','
            << result.triangleTests.minimum << ','
            << result.triangleTests.maximum
            << '\n';
    }
}

inline void runAccelerationBenchmark(
    const Scene& scene,
    const std::string& sceneName
) {
    constexpr std::size_t imageWidth = 160;
    constexpr std::size_t imageHeight = 120;
    constexpr double verticalFov = 45.0;
    constexpr std::size_t maxLeafSize = 4;

    std::vector<std::shared_ptr<Hittable>> boundedObjects;
    std::vector<std::shared_ptr<Hittable>> unboundedObjects;

    for (const auto& object : scene.hittableList().objects()) {
        Aabb bounds;

        if (object->boundingBox(bounds)) {
            boundedObjects.push_back(object);
        } else {
            unboundedObjects.push_back(object);
        }
    }

    std::cout << "\nScene: " << sceneName << '\n';
    std::cout << "Bounded objects: " << boundedObjects.size() << '\n';
    std::cout << "Unbounded objects: " << unboundedObjects.size() << '\n';
    std::cout << "Triangles in scene: " << scene.triangleCount() << '\n';

    // Build the four structures once for this scene.
    SceneAccelerationAdapter<BVH_SAH_4W::BVH> medianAdapter(
        BVH_SAH_4W::BVH(
            boundedObjects,
            maxLeafSize,
            BVH_SAH_4W::BVHSplitMethod::Median
        ),
        unboundedObjects
    );

    SceneAccelerationAdapter<BVH_SAH_4W::BVH> sahAdapter(
        BVH_SAH_4W::BVH(
            boundedObjects,
            maxLeafSize,
            BVH_SAH_4W::BVHSplitMethod::SAH
        ),
        unboundedObjects
    );

    SceneAccelerationAdapter<BVH_SAH_4W::BVH4> bvh4Adapter(
        BVH_SAH_4W::BVH4(boundedObjects, maxLeafSize),
        unboundedObjects
    );

    SceneAccelerationAdapter<KDTree> kdTreeAdapter(
        KDTree(boundedObjects, maxLeafSize, 32),
        unboundedObjects
    );

    const std::vector<ExperimentCamera> cameras{
        {"Front", Point3{0.0, 0.0, 5.0}},
        {"Side", Point3{5.0, 0.0, 0.0}},
        {"Diagonal", Point3{3.0, 2.0, 3.0}}
    };

    // Generate each camera's rays only once.
    std::vector<std::vector<Ray>> cameraRays;
    cameraRays.reserve(cameras.size());

    for (const auto& camera : cameras) {
        cameraRays.push_back(
            generateExperimentRays(
                camera.position,
                Point3{0.0, 0.0, 0.0},
                imageWidth,
                imageHeight,
                verticalFov
            )
        );
    }

    std::filesystem::create_directories("benchmark_results");

    const std::string rayPath =
        "benchmark_results/" + sceneName + "_ray_results.csv";

    const std::string summaryPath =
        "benchmark_results/" + sceneName + "_summary_results.csv";

    std::ofstream rayCsv(rayPath);

    if (!rayCsv) {
        throw std::runtime_error(
            "Could not create ray CSV: " + rayPath
        );
    }

    rayCsv
        << "Algorithm,Camera,RayIndex,Hit,"
        << "TraversalSteps,BoundsTests,TriangleTests\n";

    std::vector<ExperimentResult> results;

    auto runForAllCameras = [&](const auto& adapter,
                                const std::string& algorithm) {
        for (std::size_t i = 0; i < cameras.size(); ++i) {
            results.push_back(
                runExperimentCamera(
                    adapter,
                    scene.hittableList(),
                    cameras[i],
                    cameraRays[i],
                    algorithm,
                    rayCsv
                )
            );
        }
    };

    runForAllCameras(medianAdapter, "BVH_Median");
    runForAllCameras(sahAdapter, "BVH_SAH");
    runForAllCameras(bvh4Adapter, "BVH4");
    runForAllCameras(kdTreeAdapter, "KDTree");

    rayCsv.close();

    writeExperimentSummary(results, summaryPath);

    std::size_t totalMismatches = 0;

    for (const auto& result : results) {
        totalMismatches += result.mismatches;
    }

    std::cout << "\n===== BENCHMARK COMPLETED =====\n";
    std::cout << "Total correctness mismatches: "
              << totalMismatches << '\n';
    std::cout << "Ray results: " << rayPath << '\n';
    std::cout << "Summary results: " << summaryPath << '\n';

    if (totalMismatches != 0) {
        std::cerr
            << "WARNING: At least one acceleration structure "
            << "differs from Brute Force.\n";
    } else {
        std::cout << "Correctness check: PASSED\n";
    }
}