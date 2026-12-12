#pragma once

#include <memory>
#include <utility>
#include <vector>

#include "Hittable.h"
#include "../Types/Interval.h"
#include "../BVH-Emre/TraversalStats.h"

template <typename AccelerationStructure>
class SceneAccelerationAdapter final {
public:
    SceneAccelerationAdapter(
        AccelerationStructure acceleration,
        std::vector<std::shared_ptr<Hittable>> unboundedObjects
    )
        : acceleration_(std::move(acceleration)),
          unboundedObjects_(std::move(unboundedObjects)) {}

    [[nodiscard]] bool hit(
        const Ray& ray,
        Interval interval,
        HitRecord& record
    ) const {
        return hitImpl(ray, interval, record, nullptr);
    }

    [[nodiscard]] bool hit(
        const Ray& ray,
        Interval interval,
        HitRecord& record,
        TraversalStats& stats
    ) const {
        stats.reset();
        return hitImpl(ray, interval, record, &stats);
    }

private:
    AccelerationStructure acceleration_;

    std::vector<std::shared_ptr<Hittable>> unboundedObjects_;

    [[nodiscard]] bool hitImpl(
        const Ray& ray,
        Interval interval,
        HitRecord& record,
        TraversalStats* stats
    ) const {
        bool hitAnything = false;

        if (stats != nullptr) {
            hitAnything = acceleration_.hit(
                ray, interval, record, *stats
            );
        } else {
            hitAnything = acceleration_.hit(
                ray, interval, record
            );
        }

        double closestSoFar =
            hitAnything ? record.t : interval.max();

        HitRecord tempRecord;

        for (const auto& object : unboundedObjects_) {
            const Interval searchInterval{
                interval.min(),
                closestSoFar
            };

            if (object->hit(ray, searchInterval, tempRecord)) {
                hitAnything = true;
                closestSoFar = tempRecord.t;
                record = tempRecord;
            }
        }

        return hitAnything;
    }
};