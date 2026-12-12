using uint = unsigned int;

#include "ExperimentRunner.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include <filesystem>

#include "CsvWriter.h"

#include "../BVH-Emre/BVH.h"
#include "../BVH-Emre/BVH4.h"
#include "../KD-Tree/KDTree.h"
#include "../Intersections/BVH_david.h"
#include "../Intersections/BIH.h"

#include "../Intersections/SceneAccelerationAdapter.h"
#include "../Intersections/HittableList.h"
#include "../Intersections/Aabb.h"
#include "../BVH-Emre/TraversalStats.h"

// =============================================================
// EXPERIMENT CAMERA
// =============================================================

namespace {

struct ExperimentCamera {
    std::string name;
    Point3 position;
};

// =============================================================
// ALGORITHM FOLDER NAMES
// =============================================================

std::string getAlgorithmFolderName(const std::string& algorithmName) {
    if (algorithmName == "bvh_median") return "BVH_Median";
    if (algorithmName == "bvh_sah") return "BVH_SAH";
    if (algorithmName == "bvh4") return "BVH_Wide4";
    if (algorithmName == "kdtree") return "KDTree";
    if (algorithmName == "bvh_david") return "BVH_David";
    if (algorithmName == "bih") return "BIH";

    throw std::invalid_argument(
        "Unknown benchmark algorithm: " + algorithmName
    );
}

// =============================================================
// CAMERA RAY GENERATION
// =============================================================

std::vector<Ray> generateExperimentRays(
    const Point3& cameraPosition,
    const Point3& target,
    const std::size_t width,
    const std::size_t height,
    const double verticalFov
) {
    constexpr double pi = 3.14159265358979323846;

    const double aspectRatio =
        static_cast<double>(width) /
        static_cast<double>(height);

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
                (static_cast<double>(x) + 0.5) /
                static_cast<double>(width);

            const double v =
                (static_cast<double>(y) + 0.5) /
                static_cast<double>(height);

            const double horizontal =
                (2.0 * u - 1.0) * halfWidth;

            const double vertical =
                (1.0 - 2.0 * v) * halfHeight;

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

// =============================================================
// RUN EXPERIMENT FOR ONE SELECTED STRUCTURE
// =============================================================

template <typename Acceleration>
std::size_t runExperiment(
    const Acceleration& acceleration,
    const HittableList& bruteForceReference,
    const std::vector<ExperimentCamera>& cameras,
    const std::vector<std::vector<Ray>>& cameraRays,
    const std::string& algorithmName,
    CsvWriter& csvWriter
) {
    std::size_t totalMismatches = 0;

    const Interval interval{
        0.001,
        std::numeric_limits<double>::infinity()
    };

    for (std::size_t cameraIndex = 0;
         cameraIndex < cameras.size();
         ++cameraIndex) {

        const auto& camera = cameras[cameraIndex];
        const auto& rays = cameraRays[cameraIndex];

        ExperimentResult result;

        result.algorithm = algorithmName;
        result.camera = camera.name;
        result.totalRays = rays.size();

        for (std::size_t rayIndex = 0;
             rayIndex < rays.size();
             ++rayIndex) {

            HitRecord record;
            HitRecord referenceRecord;

            TraversalStats stats;

            const bool hit = acceleration.hit(
                rays[rayIndex],
                interval,
                record,
                stats
            );

            const bool referenceHit = bruteForceReference.hit(
                rays[rayIndex],
                interval,
                referenceRecord
            );

            if (hit) {
                ++result.hitRays;
            } else {
                ++result.missRays;
            }

            bool mismatch = hit != referenceHit;

            if (hit && referenceHit) {
                const double scale = std::max(
                    1.0,
                    std::max(
                        std::abs(record.t),
                        std::abs(referenceRecord.t)
                    )
                );

                mismatch =
                    std::abs(record.t - referenceRecord.t)
                    > 1e-6 * scale;
            }

            if (mismatch) {
                ++result.mismatches;
            }

            result.metrics.add(stats);

            csvWriter.writeRay(
                algorithmName,
                camera.name,
                rayIndex,
                hit,
                stats
            );
        }

        totalMismatches += result.mismatches;

        csvWriter.writeSummary(result);

        std::cout
            << algorithmName << " / " << camera.name
            << " | hits: " << result.hitRays
            << " | misses: " << result.missRays
            << " | mismatches: " << result.mismatches
            << '\n';
    }

    return totalMismatches;
}

} // namespace

// =============================================================
// EXPERIMENT RUNNER
// =============================================================

void ExperimentRunner::run(
    const Scene& scene,
    const std::string& sceneName,
    const std::string& algorithmName
) const {
    constexpr std::size_t imageWidth = 160;
    constexpr std::size_t imageHeight = 120;

    constexpr double verticalFov = 45.0;
    constexpr std::size_t maxLeafSize = 4;

    const std::string algorithmFolder =
        getAlgorithmFolderName(algorithmName);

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

    std::cout << "\n===== EXPERIMENT STARTED =====\n";
    std::cout << "Scene: " << sceneName << '\n';
    std::cout << "Algorithm: " << algorithmFolder << '\n';
    std::cout << "Bounded objects: " << boundedObjects.size() << '\n';
    std::cout << "Unbounded objects: " << unboundedObjects.size() << '\n';
    std::cout << "Triangles in scene: " << scene.triangleCount() << '\n';

    const std::vector<ExperimentCamera> cameras{
        {"Front", Point3{0.0, 0.0, 5.0}},
        {"Side", Point3{5.0, 0.0, 0.0}},
        {"Diagonal", Point3{3.0, 2.0, 3.0}}
    };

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

    const std::filesystem::path outputDirectory =
        std::filesystem::path("Results") /
        sceneName /
        algorithmFolder;

    CsvWriter csvWriter(outputDirectory);

    std::size_t totalMismatches = 0;

    // ---------------------------------------------------------
    // BVH MEDIAN
    // ---------------------------------------------------------

    if (algorithmName == "bvh_median") {
        SceneAccelerationAdapter<BVH_SAH_4W::BVH> acceleration(
            BVH_SAH_4W::BVH(
                boundedObjects,
                maxLeafSize,
                BVH_SAH_4W::BVHSplitMethod::Median
            ),
            unboundedObjects
        );

        totalMismatches = runExperiment(
            acceleration,
            scene.hittableList(),
            cameras,
            cameraRays,
            algorithmFolder,
            csvWriter
        );
    }

    // ---------------------------------------------------------
    // BVH SAH
    // ---------------------------------------------------------

    else if (algorithmName == "bvh_sah") {
        SceneAccelerationAdapter<BVH_SAH_4W::BVH> acceleration(
            BVH_SAH_4W::BVH(
                boundedObjects,
                maxLeafSize,
                BVH_SAH_4W::BVHSplitMethod::SAH
            ),
            unboundedObjects
        );

        totalMismatches = runExperiment(
            acceleration,
            scene.hittableList(),
            cameras,
            cameraRays,
            algorithmFolder,
            csvWriter
        );
    }

    // ---------------------------------------------------------
    // BVH WIDE 4
    // ---------------------------------------------------------

    else if (algorithmName == "bvh4") {
        SceneAccelerationAdapter<BVH_SAH_4W::BVH4> acceleration(
            BVH_SAH_4W::BVH4(
                boundedObjects,
                maxLeafSize
            ),
            unboundedObjects
        );

        totalMismatches = runExperiment(
            acceleration,
            scene.hittableList(),
            cameras,
            cameraRays,
            algorithmFolder,
            csvWriter
        );
    }

    // ---------------------------------------------------------
    // KD-TREE
    // ---------------------------------------------------------

    else if (algorithmName == "kdtree") {
        SceneAccelerationAdapter<KDTree> acceleration(
            KDTree(
                boundedObjects,
                maxLeafSize,
                32
            ),
            unboundedObjects
        );

        totalMismatches = runExperiment(
            acceleration,
            scene.hittableList(),
            cameras,
            cameraRays,
            algorithmFolder,
            csvWriter
        );
    }

    // ---------------------------------------------------------
    // DAVID BVH
    // ---------------------------------------------------------

    else if (algorithmName == "bvh_david") {
        BVH acceleration(scene);

        totalMismatches = runExperiment(
            acceleration,
            scene.hittableList(),
            cameras,
            cameraRays,
            algorithmFolder,
            csvWriter
        );
    }

    // ---------------------------------------------------------
    // BIH
    // ---------------------------------------------------------

    else if (algorithmName == "bih") {
        BIH acceleration(scene);

        totalMismatches = runExperiment(
            acceleration,
            scene.hittableList(),
            cameras,
            cameraRays,
            algorithmFolder,
            csvWriter
        );
    }

    // ---------------------------------------------------------
    // INVALID ALGORITHM
    // ---------------------------------------------------------

    else {
        throw std::invalid_argument(
            "Unsupported benchmark algorithm: " + algorithmName
        );
    }

    std::cout << "\n===== EXPERIMENT COMPLETED =====\n";

    std::cout
        << "Total correctness mismatches: "
        << totalMismatches << '\n';

    std::cout
        << "Results saved to: "
        << outputDirectory.string() << '\n';

    if (totalMismatches == 0) {
        std::cout << "Correctness check: PASSED\n";
    } else {
        std::cerr
            << "WARNING: Acceleration structure differs "
            << "from Brute Force.\n";
    }
}