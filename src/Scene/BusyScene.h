#ifndef SIMPLE_RENDERER_BUSYSCENE_H
#define SIMPLE_RENDERER_BUSYSCENE_H

#include <algorithm>
#include <cstddef>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>

#include "ObjLoader.h"
#include "Scene.h"
#include "../../Materials/PhongMaterial.h"
#include "../../Textures/CheckerBoardTexture.h"
#include "../../Textures/SolidColor.h"
#include "../../Shapes/Plane.h"

class BusyScene : public Scene {
public:
    explicit BusyScene(const std::string &monkeyMeshPath,
                       std::size_t monkeyCount = 25,
                       unsigned int seed = 42) {
        const auto groundTexture = std::make_shared<CheckerTexture>(
            1.5, Color{0.72, 0.72, 0.72}, Color{0.38, 0.38, 0.38});
        const auto groundMaterial = std::make_shared<PhongMaterial>(
            groundTexture, 0.0, 32, 0.0, Color{1, 1, 1});
        const auto monkeyTexture = std::make_shared<SolidColor>(Color{0.9, 0.45, 0.16});
        const auto monkeyMaterial = std::make_shared<PhongMaterial>(
            monkeyTexture, 0.0, 32, 0.0, Color{1, 1, 1});

        // A seeded normal distribution keeps the cluster reproducible while
        // varying each monkey's horizontal offset around the scene center.
        std::mt19937 generator(seed);
        std::normal_distribution offset(0.0, 1.25);

        for (std::size_t i = 0; i < monkeyCount; ++i) {
            const double x = std::clamp(offset(generator), -3.5, 3.5);
            const double y = std::clamp(offset(generator), 0.0, 2.0);
            const double z = std::clamp(offset(generator), -3.5, 3.5);
            addObjToScene(*this, monkeyMeshPath, monkeyMaterial, Point3{x, y, z}, false);
        }

        addObject(std::make_shared<Plane>(
            Point3{0.0, -0.851562, 0.0}, Vec3{0.0, 1.0, 0.0}, groundMaterial));
        addLight(PointLight{Point3{-4.0, 5.0, -3.0}, Color{1.0, 1.0, 1.0}, 0.8});
        setAmbientLight(Color{0.16, 0.16, 0.16});
    }
};

#endif //SIMPLE_RENDERER_BUSYSCENE_H
