#pragma once

#include <string>

#include "../Scene/Scene.h"

class ExperimentRunner final {
public:
    void run(
        const Scene& scene,
        const std::string& sceneName,
        const std::string& algorithmName
    ) const;
};