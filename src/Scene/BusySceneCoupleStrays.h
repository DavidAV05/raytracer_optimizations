#ifndef SIMPLE_RENDERER_BUSYSCENECOUPLESTRAYS_H
#define SIMPLE_RENDERER_BUSYSCENECOUPLESTRAYS_H

#include <algorithm>
#include <memory>
#include <random>
#include <string>

#include "BusyScene.h"
#include "ObjLoader.h"
#include "../../Materials/PhongMaterial.h"
#include "../../Textures/SolidColor.h"

class BusySceneCoupleStrays : public BusyScene {
public:
    explicit BusySceneCoupleStrays(const std::string &monkeyMeshPath,
                                   const std::size_t mainGroupCount = 25,
                                   const std::size_t smallGroupCount = 3,
                                   const unsigned int seed = 42)
        : BusyScene(monkeyMeshPath, mainGroupCount, seed) {
        const auto monkeyTexture = std::make_shared<SolidColor>(Color{0.9, 0.45, 0.16});
        const auto monkeyMaterial = std::make_shared<PhongMaterial>(
            monkeyTexture, 0.0, 32, 0.0, Color{1, 1, 1});

        // Use the same distribution as the main group, offset to a distant center.
        std::mt19937 generator(seed + 1);
        std::normal_distribution offset(0.0, 1.25);


        for (std::size_t i = 0; i < smallGroupCount; ++i) {
            constexpr double stray_offset = -7.5;

            const double x = stray_offset + std::clamp(offset(generator), -3.5, 3.5);
            const double z = stray_offset + std::clamp(offset(generator), -3.5, 3.5);
            addObjToScene(*this, monkeyMeshPath, monkeyMaterial, Point3{x, 0.0, z}, false);
        }
    }
};

#endif // SIMPLE_RENDERER_BUSYSCENECOUPLESTRAYS_H
