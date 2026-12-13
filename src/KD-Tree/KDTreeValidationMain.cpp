
#include "KDTree.h"

#include "../BVH-Emre/BVH.h"
#include "../BVH-Emre/BVHMeshBenchmark.h"
#include "../BVH-Emre/BVHCameraBenchmark.h"
#include <random>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

int main(int argc, char* argv[])
{
    if (argc < 2) {
        std::cerr << "Please provide an OBJ file path.\n";
        return 1;
    }

    try {

        // =============================================
        // STEP 1: LOAD THE TEST MESH
        // =============================================

        const auto material = createBVHTestMaterial();

        const auto objects = loadSubdividedMeshForBVH(
            argv[1],
            material,
            4
        );

        std::cout << "\n===== KD-TREE TEST MESH =====\n";

        std::cout << "Triangle count: "
                  << objects.size() << '\n';

        // =============================================
        // STEP 2: BUILD MEDIAN BVH REFERENCE
        // =============================================

        std::cout << "\nBuilding Median BVH reference...\n";

        const auto medianStart =
            std::chrono::steady_clock::now();

        const BVH medianBVH(
            objects,
            4,
            BVHSplitMethod::Median
        );

        const auto medianEnd =
            std::chrono::steady_clock::now();

        const double medianBuildMs =
            std::chrono::duration<double, std::milli>(
                medianEnd - medianStart
            ).count();

        // =============================================
        // STEP 3: BUILD KD-TREE
        // =============================================

        std::cout << "Building KD-tree...\n";

        const auto kdStart =
            std::chrono::steady_clock::now();

        const KDTree kdTree(
            objects,
            4,
            32
        );

        const auto kdEnd =
            std::chrono::steady_clock::now();

        const double kdBuildMs =
            std::chrono::duration<double, std::milli>(
                kdEnd - kdStart
            ).count();

        std::cout << "KD-tree construction completed.\n";

        // =============================================
        // STEP 4: PRINT KD-TREE STRUCTURAL STATISTICS
        // =============================================

        const KDTreeBuildStats buildStats =
            kdTree.buildStats();


// =============================================
// STEP 4.5: EDGE-CASE VALIDATION
// =============================================

std::cout << "\n===== KD-TREE EDGE-CASE VALIDATION =====\n";

Aabb testBounds;

if (!kdTree.boundingBox(testBounds)) {
    throw std::runtime_error(
        "Could not retrieve KD-tree bounds."
    );
}

const Point3 minimum = testBounds.minimum();
const Point3 maximum = testBounds.maximum();

const Point3 center = (minimum + maximum) / 2.0;

const Vec3 extent = maximum - minimum;

const double margin =
    std::max(
        extent.x(),
        std::max(extent.y(), extent.z())
    ) * 0.25 + 0.1;

// Helper for safely adding normalized rays.
const auto appendRay = [](
    std::vector<Ray>& rays,
    const Point3& origin,
    const Vec3& direction
) {
    if (direction.lengthSquared() <= 1e-24) {
        return;
    }

    rays.emplace_back(
        origin,
        direction.normalized()
    );
};

// =============================================
// TEST 1: AXIS-ALIGNED RAYS
// =============================================

std::vector<Ray> axisAlignedRays;

for (int axis = 0; axis < 3; ++axis) {

    Vec3 positiveDirection{0.0, 0.0, 0.0};
    positiveDirection[axis] = 1.0;

    Vec3 negativeDirection{0.0, 0.0, 0.0};
    negativeDirection[axis] = -1.0;

    Point3 fromMinimum = center;
    fromMinimum[axis] = minimum[axis] - margin;

    Point3 fromMaximum = center;
    fromMaximum[axis] = maximum[axis] + margin;

    appendRay(
        axisAlignedRays,
        fromMinimum,
        positiveDirection
    );

    appendRay(
        axisAlignedRays,
        fromMaximum,
        negativeDirection
    );
}

// =============================================
// TEST 2: RAYS STARTING ON AABB BOUNDARIES
// =============================================

std::vector<Ray> boundaryRays;

for (int axis = 0; axis < 3; ++axis) {

    Vec3 positiveDirection{0.0, 0.0, 0.0};
    positiveDirection[axis] = 1.0;

    Vec3 negativeDirection{0.0, 0.0, 0.0};
    negativeDirection[axis] = -1.0;

    Point3 fromMinimum = center;
    fromMinimum[axis] = minimum[axis];

    Point3 fromMaximum = center;
    fromMaximum[axis] = maximum[axis];

    appendRay(
        boundaryRays,
        fromMinimum,
        positiveDirection
    );

    appendRay(
        boundaryRays,
        fromMaximum,
        negativeDirection
    );
}

// =============================================
// TEST 3: ROOT SPLIT-PLANE RAYS
// =============================================

std::vector<Ray> splitPlaneRays;

int rootAxis = -1;
double rootSplit = 0.0;

if (kdTree.rootSplitInfo(rootAxis, rootSplit)) {

    const int tangentAxis = (rootAxis + 1) % 3;

    // A ray exactly on the root split plane.
    Point3 onPlane = center;
    onPlane[rootAxis] = rootSplit;

    Vec3 tangentPositive{0.0, 0.0, 0.0};
    tangentPositive[tangentAxis] = 1.0;

    Vec3 tangentNegative{0.0, 0.0, 0.0};
    tangentNegative[tangentAxis] = -1.0;

    appendRay(
        splitPlaneRays,
        onPlane,
        tangentPositive
    );

    appendRay(
        splitPlaneRays,
        onPlane,
        tangentNegative
    );

    // Parallel rays on either side of the split plane.
    Point3 leftSide = center;
    leftSide[rootAxis] =
        (minimum[rootAxis] + rootSplit) * 0.5;

    Point3 rightSide = center;
    rightSide[rootAxis] =
        (maximum[rootAxis] + rootSplit) * 0.5;

    appendRay(
        splitPlaneRays,
        leftSide,
        tangentPositive
    );

    appendRay(
        splitPlaneRays,
        rightSide,
        tangentPositive
    );

    // Cross the split plane in both directions.
    Point3 fromLeft = center;
    fromLeft[rootAxis] = rootSplit - margin;

    Point3 fromRight = center;
    fromRight[rootAxis] = rootSplit + margin;

    Vec3 positiveAcross{0.0, 0.0, 0.0};
    positiveAcross[rootAxis] = 1.0;

    Vec3 negativeAcross{0.0, 0.0, 0.0};
    negativeAcross[rootAxis] = -1.0;

    appendRay(
        splitPlaneRays,
        fromLeft,
        positiveAcross
    );

    appendRay(
        splitPlaneRays,
        fromRight,
        negativeAcross
    );
}
else {
    std::cout << "Root is a leaf; split-plane test skipped.\n";
}

// =============================================
// TEST 4: DETERMINISTIC RANDOM RAYS
// =============================================

std::vector<Ray> randomRays;

std::mt19937 randomGenerator(20261211);

std::uniform_real_distribution<double> originX(
    minimum.x() - margin,
    maximum.x() + margin
);

std::uniform_real_distribution<double> originY(
    minimum.y() - margin,
    maximum.y() + margin
);

std::uniform_real_distribution<double> originZ(
    minimum.z() - margin,
    maximum.z() + margin
);

std::uniform_real_distribution<double> targetX(
    minimum.x(),
    maximum.x()
);

std::uniform_real_distribution<double> targetY(
    minimum.y(),
    maximum.y()
);

std::uniform_real_distribution<double> targetZ(
    minimum.z(),
    maximum.z()
);

for (std::size_t i = 0; i < 500; ++i) {

    const Point3 origin{
        originX(randomGenerator),
        originY(randomGenerator),
        originZ(randomGenerator)
    };

    const Point3 target{
        targetX(randomGenerator),
        targetY(randomGenerator),
        targetZ(randomGenerator)
    };

    appendRay(
        randomRays,
        origin,
        target - origin
    );
}

// =============================================
// RUN CORRECTNESS COMPARISONS
// =============================================

const auto validateRaySet = [&](
    const std::string& testName,
    const std::vector<Ray>& rays
) {

    const std::size_t mismatches =
        countBVHMismatches(
            medianBVH,
            kdTree,
            rays
        );

    std::cout << testName
              << ": "
              << rays.size()
              << " rays, mismatches = "
              << mismatches << '\n';

    if (mismatches != 0) {
        throw std::runtime_error(
            "KD-tree edge-case validation failed: " + testName
        );
    }
};

validateRaySet("Axis-aligned rays", axisAlignedRays);

validateRaySet("AABB boundary-origin rays", boundaryRays);

validateRaySet("Root split-plane rays", splitPlaneRays);

validateRaySet("Deterministic random rays", randomRays);

std::cout << "\nAll edge-case tests passed.\n";


        std::cout << "\n===== KD-TREE BUILD STATISTICS =====\n";

        std::cout << "Primitive count: "
                  << kdTree.primitiveCount() << '\n';

        std::cout << "Node count: "
                  << buildStats.nodeCount << '\n';

        std::cout << "Leaf count: "
                  << buildStats.leafCount << '\n';

        std::cout << "Maximum depth: "
                  << buildStats.maxDepth << '\n';

        std::cout << "Primitive references: "
                  << buildStats.primitiveReferences << '\n';

        std::cout << "Duplicated references: "
                  << buildStats.duplicatedReferences << '\n';

        std::cout << "Median BVH build time: "
                  << medianBuildMs << " ms\n";

        std::cout << "KD-tree build time: "
                  << kdBuildMs << " ms\n";

        // =============================================
        // STEP 5: DEFINE CAMERA VIEWPOINTS
        // =============================================

        constexpr std::size_t imageWidth = 160;
        constexpr std::size_t imageHeight = 120;
        constexpr double verticalFov = 45.0;

        const std::vector<CameraView> cameras{
            {"Front", Point3{0.0, 0.0, 5.0}},
            {"Side", Point3{5.0, 0.0, 0.0}},
            {"Diagonal", Point3{3.0, 2.0, 3.0}}
        };

        // =============================================
        // STEP 6: OPEN BENCHMARK CSV
        // =============================================

        std::ofstream rayCsv(
            "KD-Tree/kdtree_ray_stats.csv"
        );

        if (!rayCsv) {
            throw std::runtime_error(
                "Could not create KD-tree ray CSV."
            );
        }

        rayCsv
            << "Algorithm,Camera,RayIndex,Hit,"
            << "TraversalSteps,BoundsTests,TriangleTests\n";

        std::vector<ViewBenchmarkResult> results;

        // =============================================
        // STEP 7: TEST AND BENCHMARK EACH CAMERA
        // =============================================

        std::cout << "\n===== KD-TREE CORRECTNESS =====\n";

        for (const CameraView& camera : cameras) {

            const std::vector<Ray> rays = generatePrimaryRays(
                camera.position,
                Point3{0.0, 0.0, 0.0},
                imageWidth,
                imageHeight,
                verticalFov
            );

            std::cout << "\nCamera: "
                      << camera.name << '\n';

            std::cout << "Rays: "
                      << rays.size() << '\n';

            const std::size_t mismatches =
                countBVHMismatches(
                    medianBVH,
                    kdTree,
                    rays
                );

            std::cout << "Median BVH vs KD-tree mismatches: "
                      << mismatches << '\n';

            if (mismatches != 0) {
                throw std::runtime_error(
                    "KD-tree and Median BVH results do not match."
                );
            }

            // Benchmark the KD-tree.
            const ViewBenchmarkResult result =
                benchmarkCamera(
                    kdTree,
                    camera,
                    rays,
                    rayCsv,
                    "KDTree"
                );

            printBenchmarkResult(result);

            results.push_back(result);
        }

        rayCsv.close();

        // =============================================
        // STEP 8: SAVE SUMMARY
        // =============================================

        writeSummaryCsv(
            results,
            "KD-Tree/kdtree_summary.csv"
        );

        std::cout << "\n===== KD-TREE TEST COMPLETED =====\n";

        std::cout << "Correctness: PASSED\n";

        std::cout << "Ray statistics: "
                  << "KD-Tree/kdtree_ray_stats.csv\n";

        std::cout << "Summary: "
                  << "KD-Tree/kdtree_summary.csv\n";
    }
    catch (const std::exception& exception) {

        std::cerr << "\nKD-tree test error: "
                  << exception.what()
                  << '\n';

        return 1;
    }

    return 0;
}
