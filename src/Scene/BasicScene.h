#ifndef SIMPLE_RENDERER_BASICSCENE_H
#define SIMPLE_RENDERER_BASICSCENE_H

#include <memory>
#include <string>

#include "ObjLoader.h"
#include "Scene.h"
#include "../../Shapes/Plane.h"
#include "../../Textures/CheckerBoardTexture.h"
#include "../../Textures/SolidColor.h"
#include "../../Materials/PhongMaterial.h"

class BasicScene : public Scene {
public:
    explicit BasicScene(const std::string &meshPath) {
        const auto checkerTexture = std::make_shared<CheckerTexture>(1.5, Color{0.72, 0.72, 0.72},
                                                                     Color{0.38, 0.38, 0.38});
        const auto groundMaterial = std::make_shared<PhongMaterial>(checkerTexture, 0.0, 32, 0.0, Color{1, 1, 1});

        const auto meshTexture = std::make_shared<SolidColor>(Color{0.9, 0.45, 0.16});
        const auto meshMaterial = std::make_shared<PhongMaterial>(meshTexture, 0.0, 32, 0.0, Color{1, 1, 1});

        addObjToScene(*this, meshPath, meshMaterial, Point3{2.0, 0.0, 0.0}, false);

        addObject(std::make_shared<Plane>(Point3{0.0, -0.851562, 0.0}, Vec3{0.0, 1.0, 0.0}, groundMaterial));
        addLight(PointLight{Point3{-4.0, 5.0, -3.0}, Color{1.0, 1.0, 1.0}, 0.8});

        setAmbientLight(Color{0.16, 0.16, 0.16});
    }
};

#endif //SIMPLE_RENDERER_BASICSCENE_H
