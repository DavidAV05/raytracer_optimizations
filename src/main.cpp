#include <memory>
#include <iostream>
#include <stdexcept>
#include <string>

#include "Rendering/Camera.h"
#include "Scene/ObjLoader.h"
#include "Rendering/Renderer.h"
#include "../Materials/PhongMaterial.h"
#include "Scene/Scene.h"
#include "../Shapes/Plane.h"
#include "../Textures/CheckerBoardTexture.h"
#include "../Textures/SolidColor.h"
#include "Intersections/BVH_david.h"
#include <CLI/CLI.hpp>

#include "Intersections/BIH.h"


static void create_scene_and_render(const std::string &meshPath,
                                    const std::string outputPath,
                                    const std::string accelerationStructure = "brute_force") {
    const auto checkerTexture = std::make_shared<CheckerTexture>(1.5, Color{0.72, 0.72, 0.72}, Color{0.38, 0.38, 0.38});
    const auto groundMaterial = std::make_shared<PhongMaterial>(checkerTexture, 0.0, 32, 0.0, Color{1, 1, 1});

    const auto meshTexture = std::make_shared<SolidColor>(Color{0.9, 0.45, 0.16});
    const auto meshMaterial = std::make_shared<PhongMaterial>(meshTexture, 0.0, 32, 0.0, Color{1, 1, 1});

    Scene scene;

    addObjToScene(scene, meshPath, meshMaterial, Point3{2.0, 0.0, 0.0}, false);

    scene.addObject(std::make_shared<Plane>(Point3{0.0, -0.851562, 0.0}, Vec3{0.0, 1.0, 0.0}, groundMaterial));
    scene.addLight(PointLight{Point3{-4.0, 5.0, -3.0}, Color{1.0, 1.0, 1.0}, 0.8});

    scene.setAmbientLight(Color{0.16, 0.16, 0.16});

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

    app.add_option("-i,--input", meshPath, "Path to the mesh file");
    app.add_option("-o,--output", outputPath, "Path to the output file");
    app.add_option("-a,--acceleration_structure",
                   accelerationStructure,
                   "The acceleration structure to use"
    )->check(CLI::IsMember({"bvh_david", "brute_force", "bih"}));

    CLI11_PARSE(app, argc, argv);

    if (outputPath == "render.ppm") {
        outputPath = "render_" + accelerationStructure + ".ppm";
    }

    create_scene_and_render(meshPath, outputPath, accelerationStructure);

    return 0;
}
