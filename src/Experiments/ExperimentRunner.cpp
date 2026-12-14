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
#include <cstdint>
#include <random>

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
    constexpr std::size_t samplesPerSurface = 8;

    constexpr double rayOriginBias = 0.001;
    constexpr double aoMaxDistance = 1.0;


    struct ExperimentCamera {
        std::string name;
        Point3 position;
    };

    // =============================================================
    // ALGORITHM FOLDER NAMES
    // =============================================================

    std::string getAlgorithmFolderName(const std::string &algorithmName) {
        if (algorithmName == "bvh_median") return "BVH_Median";
        if (algorithmName == "bvh_sah") return "BVH_SAH";
        if (algorithmName == "bvh4") return "BVH_Wide4";
        if (algorithmName == "kdtree") return "KDTree";
        if (algorithmName == "bvh_midpoint") return "BVH_Midpoint";
        if (algorithmName == "bih") return "BIH";

        throw std::invalid_argument(
            "Unknown benchmark algorithm: " + algorithmName
        );
    }

    // =============================================================
    // CAMERA RAY GENERATION
    // =============================================================

    std::vector<Ray> generateExperimentRays(
        const Point3 &cameraPosition,
        const Point3 &target,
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
    // DETERMINISTIC RANDOM SAMPLING
    // =============================================================

    std::mt19937_64 createSampleRng(
        const std::size_t cameraIndex,
        const std::size_t primaryRayIndex,
        const std::uint64_t streamSalt
    ) {
        constexpr std::uint64_t baseSeed =
                0x9E3779B97F4A7C15ULL;

        constexpr std::uint64_t cameraMultiplier =
                0xBF58476D1CE4E5B9ULL;

        constexpr std::uint64_t rayMultiplier =
                0x94D049BB133111EBULL;

        const std::uint64_t seed =
                baseSeed ^
                (static_cast<std::uint64_t>(cameraIndex) *
                 cameraMultiplier) ^
                (static_cast<std::uint64_t>(primaryRayIndex) *
                 rayMultiplier) ^
                streamSalt;

        return std::mt19937_64{seed};
    }


    // =============================================================
    // COSINE-WEIGHTED HEMISPHERE SAMPLING
    // =============================================================

    Vec3 sampleCosineWeightedHemisphere(
        const Vec3 &surfaceNormal,
        std::mt19937_64 &rng
    ) {
        constexpr double pi = 3.14159265358979323846;

        std::uniform_real_distribution<double> uniform(0.0, 1.0);

        const double u1 = uniform(rng);
        const double u2 = uniform(rng);

        const double radius = std::sqrt(u1);
        const double angle = 2.0 * pi * u2;

        const double localX = radius * std::cos(angle);
        const double localY = radius * std::sin(angle);
        const double localZ = std::sqrt(1.0 - u1);

        const Vec3 normal = surfaceNormal.normalized();

        // Construct an orthonormal basis around the normal.
        const Vec3 helper =
                std::abs(normal.z()) < 0.999
                    ? Vec3{0.0, 0.0, 1.0}
                    : Vec3{0.0, 1.0, 0.0};

        const Vec3 tangent =
                helper.cross(normal).normalized();

        const Vec3 bitangent =
                normal.cross(tangent);

        const Vec3 worldDirection =
                localX * tangent +
                localY * bitangent +
                localZ * normal;

        return worldDirection.normalized();
    }

    // =============================================================
    // MEASURE ONE COMPLETE SHADOW RAY
    // =============================================================

    template<typename Acceleration>
    ShadowRayRecord measureShadowRay(
        const Acceleration &acceleration,
        const Ray &shadowRay,
        const double lightDistance,
        const std::size_t primaryRayIndex,
        const std::size_t lightIndex
    ) {
        ShadowRayRecord result;

        result.primaryRayIndex = primaryRayIndex;
        result.lightIndex = lightIndex;

        constexpr double shadowBias = 0.001;

        double tMin = shadowBias;

        while (true) {
            HitRecord hitRecord;
            TraversalStats queryStats;

            // One query of the acceleration structure.
            const bool hit = acceleration.hit(
                shadowRay,
                Interval{tMin, lightDistance},
                hitRecord,
                queryStats
            );

            // Aggregate the work of every query belonging
            // to this logical shadow ray.
            ++result.intersectionQueries;

            result.traversalSteps +=
                    queryStats.traversalSteps;

            result.triangleTests +=
                    queryStats.intersectionTests;

            // No more intersections before the light.
            if (!hit) {
                break;
            }

            // Opaque objects block the shadow ray.
            if (!hitRecord.material->isTransmissive()) {
                result.blockedByOpaqueObject = true;
                break;
            }

            // Transparent objects allow the ray to continue.
            tMin = hitRecord.t + shadowBias;
        }

        return result;
    }

    // =============================================================
    // MEASURE ONE DIFFUSE BOUNCE RAY
    // =============================================================

    template<typename Acceleration>
    DiffuseRayRecord measureDiffuseRay(
        const Acceleration &acceleration,
        const Ray &bounceRay,
        const std::size_t primaryRayIndex,
        const std::size_t sampleIndex
    ) {
        DiffuseRayRecord result;

        result.primaryRayIndex = primaryRayIndex;
        result.sampleIndex = sampleIndex;

        HitRecord hitRecord;
        TraversalStats stats;

        result.hit = acceleration.hit(
            bounceRay,
            Interval{
                rayOriginBias,
                std::numeric_limits<double>::infinity()
            },
            hitRecord,
            stats
        );

        result.traversalSteps = stats.traversalSteps;
        result.triangleTests = stats.intersectionTests;

        return result;
    }

    // =============================================================
    // MEASURE ONE AMBIENT OCCLUSION RAY
    // =============================================================

    template<typename Acceleration>
    AORayRecord measureAORay(
        const Acceleration &acceleration,
        const Ray &aoRay,
        const std::size_t primaryRayIndex,
        const std::size_t sampleIndex,
        const double maxDistance
    ) {
        AORayRecord result;

        result.primaryRayIndex = primaryRayIndex;
        result.sampleIndex = sampleIndex;

        double tMin = rayOriginBias;

        while (tMin < maxDistance) {
            HitRecord hitRecord;
            TraversalStats queryStats;

            const bool hit = acceleration.hit(
                aoRay,
                Interval{tMin, maxDistance},
                hitRecord,
                queryStats
            );

            result.traversalSteps +=
                    queryStats.traversalSteps;

            result.triangleTests +=
                    queryStats.intersectionTests;

            if (!hit) {
                break;
            }

            // Opaque geometry blocks the AO ray.
            if (!hitRecord.material->isTransmissive()) {
                result.occluded = true;
                break;
            }

            // Continue through transmissive geometry.
            tMin = hitRecord.t + rayOriginBias;
        }

        return result;
    }

    // =============================================================
    // RUN EXPERIMENT FOR ONE SELECTED STRUCTURE
    // =============================================================

    template<typename Acceleration>
    std::size_t runExperiment(
        const Acceleration &acceleration,
        const Scene &scene,
        const HittableList &bruteForceReference,
        const std::vector<ExperimentCamera> &cameras,
        const std::vector<std::vector<Ray> > &cameraRays,
        const std::string &algorithmName,
        CsvWriter &csvWriter
    ) {
        std::size_t totalMismatches = 0;

        const Interval interval{
            0.001,
            std::numeric_limits<double>::infinity()
        };

        for (std::size_t cameraIndex = 0;
             cameraIndex < cameras.size();
             ++cameraIndex) {
            const auto &camera = cameras[cameraIndex];
            const auto &rays = cameraRays[cameraIndex];

            ExperimentResult result;

            result.algorithm = algorithmName;
            result.camera = camera.name;
            result.totalRays = rays.size();

            ShadowExperimentResult shadowResult;

            shadowResult.algorithm = algorithmName;
            shadowResult.camera = camera.name;

            DiffuseExperimentResult diffuseResult;

            diffuseResult.algorithm = algorithmName;
            diffuseResult.camera = camera.name;

            AOExperimentResult aoResult;

            aoResult.algorithm = algorithmName;
            aoResult.camera = camera.name;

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

                // Store primary ray measurements.
                result.metrics.add(stats);

                csvWriter.writeRay(
                    algorithmName,
                    camera.name,
                    rayIndex,
                    hit,
                    stats
                );

                // =========================================================
                // GENERATE SHADOW RAYS
                // =========================================================

                // The current renderer returns before direct lighting
                // when the primary hit is on a transmissive surface.
                // Therefore, those surfaces do not generate shadow rays.

                if (referenceHit &&
                    !referenceRecord.material->isTransmissive()) {
                    constexpr double shadowBias = 0.001;

                    // Use the same light iteration and front-facing
                    // diffuse condition as the existing RayTracer.
                    for (std::size_t lightIndex = 0;
                         lightIndex < scene.lights().size();
                         ++lightIndex) {
                        const PointLight &light = scene.lights()[lightIndex];

                        const Vec3 toLight =
                                light.position - referenceRecord.intersectionPoint;

                        const double lightDistance = toLight.length();

                        if (lightDistance <= 1e-12) {
                            continue;
                        }

                        const Vec3 lightDirection =
                                toLight / lightDistance;

                        const double diffuseIntensity = std::max(
                            0.0,
                            referenceRecord.normal.dot(lightDirection)
                        );

                        // The current RayTracer skips this light
                        // when the surface faces away from it.
                        if (diffuseIntensity <= 0.0) {
                            continue;
                        }

                        const Point3 shadowOrigin =
                                referenceRecord.intersectionPoint
                                + shadowBias * referenceRecord.normal;

                        const Ray shadowRay{
                            shadowOrigin,
                            lightDirection
                        };

                        // Measure the entire logical shadow ray.
                        const ShadowRayRecord shadowRecord =
                                measureShadowRay(
                                    acceleration,
                                    shadowRay,
                                    lightDistance,
                                    rayIndex,
                                    lightIndex
                                );

                        ++shadowResult.totalShadowRays;

                        if (shadowRecord.blockedByOpaqueObject) {
                            ++shadowResult.opaqueBlockedRays;
                        }

                        shadowResult.totalIntersectionQueries +=
                                shadowRecord.intersectionQueries;

                        // Aggregate once per logical shadow ray,
                        // not once per internal intersection query.
                        shadowResult.traversalSteps.add(
                            shadowRecord.traversalSteps
                        );

                        shadowResult.triangleTests.add(
                            shadowRecord.triangleTests
                        );

                        csvWriter.writeShadowRay(
                            algorithmName,
                            camera.name,
                            shadowRecord
                        );
                    }
                }
                // =========================================================
                // GENERATE DIFFUSE BOUNCE AND AO RAYS
                // =========================================================

                if (referenceHit &&
                    !referenceRecord.material->isTransmissive()) {
                    const Vec3 normal =
                            referenceRecord.normal.normalized();

                    const Point3 secondaryOrigin =
                            referenceRecord.intersectionPoint +
                            rayOriginBias * normal;

                    // -----------------------------------------------------
                    // DIFFUSE BOUNCE RAYS
                    // -----------------------------------------------------

                    auto diffuseRng = createSampleRng(
                        cameraIndex,
                        rayIndex,
                        0xD1FF053EULL
                    );

                    for (std::size_t sampleIndex = 0;
                         sampleIndex < samplesPerSurface;
                         ++sampleIndex) {
                        const Vec3 direction =
                                sampleCosineWeightedHemisphere(
                                    normal,
                                    diffuseRng
                                );

                        const Ray bounceRay{
                            secondaryOrigin,
                            direction
                        };

                        const DiffuseRayRecord diffuseRecord =
                                measureDiffuseRay(
                                    acceleration,
                                    bounceRay,
                                    rayIndex,
                                    sampleIndex
                                );

                        ++diffuseResult.totalDiffuseRays;

                        if (diffuseRecord.hit) {
                            ++diffuseResult.hitRays;
                        }

                        diffuseResult.traversalSteps.add(
                            diffuseRecord.traversalSteps
                        );

                        diffuseResult.triangleTests.add(
                            diffuseRecord.triangleTests
                        );

                        csvWriter.writeDiffuseRay(
                            algorithmName,
                            camera.name,
                            diffuseRecord
                        );
                    }

                    // -----------------------------------------------------
                    // AMBIENT OCCLUSION RAYS
                    // -----------------------------------------------------

                    auto aoRng = createSampleRng(
                        cameraIndex,
                        rayIndex,
                        0xA0B1C2D3ULL
                    );

                    for (std::size_t sampleIndex = 0;
                         sampleIndex < samplesPerSurface;
                         ++sampleIndex) {
                        const Vec3 direction =
                                sampleCosineWeightedHemisphere(
                                    normal,
                                    aoRng
                                );

                        const Ray aoRay{
                            secondaryOrigin,
                            direction
                        };

                        const AORayRecord aoRecord =
                                measureAORay(
                                    acceleration,
                                    aoRay,
                                    rayIndex,
                                    sampleIndex,
                                    aoMaxDistance
                                );

                        ++aoResult.totalAORays;

                        if (aoRecord.occluded) {
                            ++aoResult.occludedRays;
                        }

                        aoResult.traversalSteps.add(
                            aoRecord.traversalSteps
                        );

                        aoResult.triangleTests.add(
                            aoRecord.triangleTests
                        );

                        csvWriter.writeAORay(
                            algorithmName,
                            camera.name,
                            aoRecord
                        );
                    }
                }
            }

            totalMismatches += result.mismatches;

            csvWriter.writeSummary(result);

            csvWriter.writeShadowSummary(shadowResult);

            csvWriter.writeDiffuseSummary(diffuseResult);

            csvWriter.writeAOSummary(aoResult);

            std::cout
                    << algorithmName << " / " << camera.name
                    << " | shadow rays: " << shadowResult.totalShadowRays
                    << " | opaque blocked: " << shadowResult.opaqueBlockedRays
                    << " | intersection queries: "
                    << shadowResult.totalIntersectionQueries
                    << '\n';

            std::cout
                    << algorithmName << " / " << camera.name
                    << " | hits: " << result.hitRays
                    << " | misses: " << result.missRays
                    << " | mismatches: " << result.mismatches
                    << '\n';

            std::cout
                    << algorithmName << " / " << camera.name
                    << " | diffuse rays: " << diffuseResult.totalDiffuseRays
                    << " | diffuse hits: " << diffuseResult.hitRays
                    << '\n';

            std::cout
                    << algorithmName << " / " << camera.name
                    << " | AO rays: " << aoResult.totalAORays
                    << " | occluded: " << aoResult.occludedRays
                    << '\n';
        }

        return totalMismatches;
    }
} // namespace

// =============================================================
// EXPERIMENT RUNNER
// =============================================================

void ExperimentRunner::run(
    const Scene &scene,
    const std::string &sceneName,
    const std::string &algorithmName
) const {
    constexpr std::size_t imageWidth = 160;
    constexpr std::size_t imageHeight = 120;

    constexpr double verticalFov = 45.0;
    constexpr std::size_t maxLeafSize = 4;

    const std::string algorithmFolder =
            getAlgorithmFolderName(algorithmName);

    std::vector<std::shared_ptr<Hittable> > boundedObjects;
    std::vector<std::shared_ptr<Hittable> > unboundedObjects;

    for (const auto &object: scene.hittableList().objects()) {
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
        {"Front", Point3{12.0, 8.0, 0.0}},
        {"Side", Point3{0.0, 8.0, 12.0}},
        {"Diagonal", Point3{8.0, 8.0, 8.0}}
    };

    std::vector<std::vector<Ray> > cameraRays;
    cameraRays.reserve(cameras.size());

    for (const auto &camera: cameras) {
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
            scene,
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
            scene,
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
            scene,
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
            scene,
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

    else if (algorithmName == "bvh_midpoint") {
        BVH acceleration(scene);

        totalMismatches = runExperiment(
            acceleration,
            scene,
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
            scene,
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
