#include <memory>
#include <iostream>
#include <stdexcept>
#include <string>

#include "Rendering/Camera.h"
#include "Scene/ObjLoader.h"
#include "Rendering/Renderer.h"
#include "../Materials/PhongMaterial.h"
#include "Scene/Scene.h"

using uint = unsigned int;
#include "Intersections/BVH_david.h"
#include <CLI/CLI.hpp>

#include "Intersections/BIH.h"
#include "Scene/BasicScene.h"
#include "Scene/BusyScene.h"
#include "Scene/BusySceneCoupleStrays.h"

#include <vector>

#include "BVH-Emre/BVH.h"
#include "BVH-Emre/BVH4.h"
#include "KD-Tree/KDTree.h"
#include "Intersections/SceneAccelerationAdapter.h"
#include "Experiments/ExperimentRunner.h"

static void create_scene_and_render(
    const std::string& meshPath,
    const std::string& outputPath,
    const std::string& accelerationStructure = "brute_force",
    const std::string& sceneName = "basicScene",
    bool benchmarkMode = false
) {
    Scene scene;

    // Create the selected scene.
    if (sceneName == "basicScene") {
        scene = BasicScene(meshPath);
    }
    else if (sceneName == "busyScene") {
        scene = BusyScene(meshPath);
    }
    else if (sceneName == "busySceneCoupleStrays") {
        scene = BusySceneCoupleStrays(meshPath);
    }
    else {
        throw std::runtime_error(
            "Invalid scene: " + sceneName
        );
    }
    if (benchmarkMode) {
        ExperimentRunner runner;
        runner.run(scene, sceneName, accelerationStructure);
    }

    // Skip rendering when no output path was provided.
    if (outputPath.empty()) {
        std::cout << "No output path provided. Rendering skipped.\n";
        return;
    }

    Camera camera;
    camera.aspectRatio = 16.0 / 9.0;
    camera.imageWidth = 1000;
    camera.verticalFov = 40.0;

    camera.lookFrom = Point3{0.0, 6.0, 5.0};
    camera.lookAt = Point3{0.0, 0.0, 0.0};

    Renderer renderer;
    renderer.samplesPerPixel = 1;
    renderer.depth = 3;
    renderer.shadowsEnabled = true;

    if (accelerationStructure == "brute_force") {
        renderer.render(
            camera, scene, scene.hittableList(), outputPath
        );
    }
    else if (accelerationStructure == "bvh_david") {
        renderer.render(
            camera, scene, BVH(scene), outputPath
        );
    }
    else if (accelerationStructure == "bih") {
        renderer.render(
            camera, scene, BIH(scene), outputPath
        );
    }
    else {
        // Separate bounded and unbounded objects.
        std::vector<std::shared_ptr<Hittable>> boundedObjects;
        std::vector<std::shared_ptr<Hittable>> unboundedObjects;

        for (const auto& object : scene.hittableList().objects()) {
            Aabb bounds;

            if (object->boundingBox(bounds)) {
                boundedObjects.push_back(object);
            }
            else {
                unboundedObjects.push_back(object);
            }
        }

        // Render through the scene-aware adapter.
        auto renderOwnStructure = [&](auto acceleration) {
            using Acceleration = decltype(acceleration);

            SceneAccelerationAdapter<Acceleration> adapter(
                std::move(acceleration),
                unboundedObjects
            );

            renderer.render(
                camera, scene, adapter, outputPath
            );
        };

        if (accelerationStructure == "bvh_median") {
            renderOwnStructure(
                BVH_SAH_4W::BVH(
                    boundedObjects,
                    4,
                    BVH_SAH_4W::BVHSplitMethod::Median
                )
            );
        }
        else if (accelerationStructure == "bvh_sah") {
            renderOwnStructure(
                BVH_SAH_4W::BVH(
                    boundedObjects,
                    4,
                    BVH_SAH_4W::BVHSplitMethod::SAH
                )
            );
        }
        else if (accelerationStructure == "bvh4") {
            renderOwnStructure(
                BVH_SAH_4W::BVH4(
                    boundedObjects,
                    4
                )
            );
        }
        else if (accelerationStructure == "kdtree") {
            renderOwnStructure(
                KDTree(
                    boundedObjects,
                    4,
                    32
                )
            );
        }
        else {
            throw std::runtime_error(
                "Invalid acceleration structure: "
                + accelerationStructure
            );
        }
    }
}

int main(const int argc, char *argv[]) {
    CLI::App app{"Simple Ray Tracer"};

    std::string meshPath = "./objFiles/monkey.obj";
    std::string outputPath; //= "render.ppm";
    std::string accelerationStructure = "brute_force";
    std::string sceneName = "basicScene";

    bool benchmarkMode = false;

    app.add_option("-i,--input", meshPath, "Path to the mesh file");
    app.add_option("-o,--output", outputPath, "Path to the output file");
    app.add_option("-a,--acceleration_structure",
                   accelerationStructure,
                   "The acceleration structure to use"
                   )->check(CLI::IsMember({
                   "bvh_midpoint",
                   "brute_force",
                   "bih",
                   "bvh_median",
                   "bvh_sah",
                   "bvh4",
                   "kdtree"
               }));
    app.add_option("-s",
                   sceneName,
                   "The scene which will be rendered. Default is 'basicScene'.")->check(
        CLI::IsMember({"basicScene", "busyScene","busySceneCoupleStrays"}));
    app.add_flag(
        "--benchmark, --b",
        benchmarkMode,
        "Run a benchmark for the selected acceleration structure"
    );

    CLI11_PARSE(app, argc, argv);

/*    if (outputPath == "render.ppm") {
        outputPath = "render_" + accelerationStructure + ".ppm";
    } */

    create_scene_and_render(meshPath, outputPath, accelerationStructure, sceneName, benchmarkMode);

    return 0;
}
