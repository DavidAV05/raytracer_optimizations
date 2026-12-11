#include <memory>
#include <iostream>
#include <stdexcept>
#include <string>

#include "Rendering/Camera.h"
#include "Scene/ObjLoader.h"
#include "Rendering/Renderer.h"
#include "../Materials/PhongMaterial.h"
#include "Scene/Scene.h"

#include "Intersections/BVH_david.h"
#include <CLI/CLI.hpp>

#include "Intersections/BIH.h"
#include "Scene/BasicScene.h"
#include "Scene/BusyScene.h"


static void create_scene_and_render(const std::string &meshPath,
                                    const std::string &outputPath,
                                    const std::string &accelerationStructure = "brute_force",
                                    const std::string &sceneName = "basicScene") {
    Scene scene;
    if (sceneName == "basicScene") {
        scene = BasicScene(meshPath);
    } else if (sceneName == "busyScene") {
        scene = BusyScene(meshPath);
    }

    Camera camera;
    camera.aspectRatio = 16.0 / 9.0;
    camera.imageWidth = 1000;
    camera.verticalFov = 40.0;

    camera.lookFrom = Point3{0.0, 6, 5.0};
    camera.lookAt = Point3{0.0, 0.0, 0.0};

    Renderer renderer;
    renderer.samplesPerPixel = 1;
    renderer.depth = 3;
    renderer.shadowsEnabled = true;

    if (accelerationStructure == "brute_force") {
        renderer.render(camera, scene, scene.hittableList(), outputPath);
    } else if (accelerationStructure == "bvh_david") {
        renderer.render(camera, scene, BVH(scene), outputPath);
    } else if (accelerationStructure == "bih") {
        renderer.render(camera, scene, BIH(scene), outputPath);
    } else {
        throw std::runtime_error("Invalid acceleration structure: " + accelerationStructure);
    }
}

int main(const int argc, char *argv[]) {
    CLI::App app{"Simple Ray Tracer"};

    std::string meshPath = "./objFiles/monkey.obj";
    std::string outputPath = "render.ppm";
    std::string accelerationStructure = "brute_force";
    std::string sceneName = "basicScene";

    app.add_option("-i,--input", meshPath, "Path to the mesh file");
    app.add_option("-o,--output", outputPath, "Path to the output file");
    app.add_option("-a,--acceleration_structure",
                   accelerationStructure,
                   "The acceleration structure to use"
    )->check(CLI::IsMember({"bvh_david", "brute_force", "bih"}));
    app.add_option("-s",
                   sceneName,
                   "The scene which will be rendered. Default is 'basicScene'.")->check(
        CLI::IsMember({"basicScene", "busyScene"}));

    CLI11_PARSE(app, argc, argv);

    if (outputPath == "render.ppm") {
        outputPath = "render_" + accelerationStructure + ".ppm";
    }

    create_scene_and_render(meshPath, outputPath, accelerationStructure, sceneName);

    return 0;
}
