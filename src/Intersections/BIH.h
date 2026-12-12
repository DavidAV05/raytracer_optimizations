//
// Created by david on 12/2/26.
//

#ifndef SIMPLE_RENDERER_BIH_H
#define SIMPLE_RENDERER_BIH_H
#include <cstdint>
#include <iostream>
#include <numeric>
#include <algorithm>
#include <cmath>
#include <tuple>
#include <stdexcept>

#include "Aabb.h"
#include "../BVH-Emre/TraversalStats.h"
#include "../Scene/Scene.h"
#include "../Types/SimpleRT.h"

class Scene;

struct BIHNode {
    double leftMax = 0.0;
    double rightMin = 0.0;

    uint32_t leftChildIdx = 0;
    uint32_t rightChildIdx = 0;

    uint32_t firstPrimIdx = 0;
    uint32_t primCount = 0;

    uint8_t axis = 0;
};

class BIH {
public:
    explicit BIH(const Scene &scene) {
        for (const auto &object: scene.hittableList().objects()) {
            Aabb bounds;

            if (object->boundingBox(bounds)) {
                objects_.push_back(object);
            } else {
                unboundedObjects_.push_back(object);
            }
        }

        totalPrimitiveCount_ =
                static_cast<uint32_t>(objects_.size());

        if (totalPrimitiveCount_ == 0) {
            return;
        }

        bihNodes_.resize(2 * totalPrimitiveCount_ - 1);
        centroids_.resize(totalPrimitiveCount_);
        objectsIdx_.resize(totalPrimitiveCount_);

        buildBVH();
    }

    [[nodiscard]] bool hit(
    const Ray& ray,
    const Interval& interval,
    HitRecord& record
) const {
        return hitImpl(ray, interval, record, nullptr);
    }

    [[nodiscard]] bool hit(
        const Ray& ray,
        const Interval& interval,
        HitRecord& record,
        TraversalStats& stats
    ) const {
        stats.reset();
        return hitImpl(ray, interval, record, &stats);
    }
/*    [[nodiscard]] bool hit(
        const Ray &ray,
        const Interval &interval,
        HitRecord &record
    ) const {
        bool hitAnything = false;
        double closestSoFar = interval.max();

        // Test objects that don't have a bounding box.
        for (const auto &object: unboundedObjects_) {
            HitRecord tempRecord;

            if (object->hit(
                ray,
                Interval(interval.min(), closestSoFar),
                tempRecord
            )) {
                hitAnything = true;
                closestSoFar = tempRecord.t;
                record = tempRecord;
            }
        }

        // Test bounded objects using the BIH.
        if (totalPrimitiveCount_ > 0) {
            const bool hitBounded = hit(
                ray,
                Interval(interval.min(), closestSoFar),
                record,
                rootNodeIdx_,
                rootBounds_
            );

            hitAnything = hitAnything || hitBounded;
        }

        return hitAnything;
    } */

private:
    uint32_t rootNodeIdx_ = 0;
    // root node is zero, so one node is always used.
    uint32_t nodesUsed_ = 1;
    std::vector<BIHNode> bihNodes_;

    uint32_t totalPrimitiveCount_;
    std::vector<std::shared_ptr<Hittable> > objects_;
    std::vector<std::shared_ptr<Hittable> > unboundedObjects_;
    std::vector<uint32_t> objectsIdx_;
    std::vector<Vec3> centroids_;
    Aabb rootBounds_;

    [[nodiscard]] bool hitImpl(
    const Ray& ray,
    const Interval& interval,
    HitRecord& record,
    TraversalStats* stats
) const {
        bool hitAnything = false;
        double closestSoFar = interval.max();

        // Test objects that don't have a bounding box.
        // These are not counted as triangle tests.
        for (const auto& object : unboundedObjects_) {
            HitRecord tempRecord;

            if (object->hit(
                ray,
                Interval(interval.min(), closestSoFar),
                tempRecord
            )) {
                hitAnything = true;
                closestSoFar = tempRecord.t;
                record = tempRecord;
            }
        }

        // Test bounded objects using the BIH.
        if (totalPrimitiveCount_ > 0) {
            const bool hitBounded = hit(
                ray,
                Interval(interval.min(), closestSoFar),
                record,
                rootNodeIdx_,
                rootBounds_,
                stats
            );

            hitAnything = hitAnything || hitBounded;
        }

        return hitAnything;
    }

    [[nodiscard]] bool hit(
        const Ray& ray,
        const Interval& interval,
        HitRecord& record,
        const uint nodeIdx,
        const Aabb& nodeBounds,
        TraversalStats* stats
    ) const {
        const BIHNode& node = bihNodes_[nodeIdx];

        // Count every cell bounds test.
        if (stats) {
            ++stats->boundsTests;
        }
        // Test whether the ray intersects this node's cell bounds.
        if (!nodeBounds.hit(ray, interval)) {
            return false;
        }

        // Count nodes whose bounds intersect the ray.
        if (stats) {
            ++stats->traversalSteps;
        }

        // Leaf node: test its primitives.
        if (node.primCount > 0) {
            bool hitAnything = false;
            double closestSoFar = interval.max();

            for (uint32_t i = node.firstPrimIdx;
                 i < node.firstPrimIdx + node.primCount;
                 ++i) {
                HitRecord tempRecord;

                if (stats) {
                    ++stats->intersectionTests;
                }

                if (objects_[objectsIdx_[i]]->hit(
                    ray,
                    Interval(interval.min(), closestSoFar),
                    tempRecord
                )) {
                    hitAnything = true;
                    closestSoFar = tempRecord.t;
                    record = tempRecord;
                }
            }

            return hitAnything;
        }

        // Internal node: construct the child cell bounds.
        Aabb leftBounds = nodeBounds;
        Aabb rightBounds = nodeBounds;

        leftBounds.maximum()[node.axis] = node.leftMax;
        rightBounds.minimum()[node.axis] = node.rightMin;

        // Visit the left child first.
        const bool hitLeft = hit(
            ray,
            interval,
            record,
            node.leftChildIdx,
            leftBounds,
            stats
        );

        // If the left child produced a hit, limit the right child's
        // search interval to the closest hit found so far.
        Interval rightInterval = interval;

        if (hitLeft) {
            rightInterval = Interval(interval.min(), record.t);
        }

        // Visit the right child.
        const bool hitRight = hit(
            ray,
            rightInterval,
            record,
            node.rightChildIdx,
            rightBounds,
            stats
        );

        return hitLeft || hitRight;
    }

    void buildBVH() {
        // Populate object idx vector
        std::iota(objectsIdx_.begin(), objectsIdx_.end(), 0);

        for (uint i = 0; i < totalPrimitiveCount_; i++) {
            Aabb bounds;
            const bool test = objects_[objectsIdx_[i]]->boundingBox(bounds);

            if (!test) {
                throw std::runtime_error("BVH objects need bounding box");
            }

            centroids_[i] = (bounds.maximum() + bounds.minimum()) * 0.5f;
        }

        // Assign all triangles to the root node
        BIHNode &root = bihNodes_[rootNodeIdx_];
        root.leftChildIdx = root.rightChildIdx = 0;
        root.firstPrimIdx = 0;
        root.primCount = totalPrimitiveCount_;

        rootBounds_ = CalculateBoundsOfAllPrimitives(rootNodeIdx_);

        // Subdivide root node
        Subdivide(rootNodeIdx_, rootBounds_);

        std::cout << "Objects: " << objects_.size() << '\n';
        std::cout << "Primitives: " << totalPrimitiveCount_ << '\n';
        std::cout << "Nodes used: " << nodesUsed_ << '\n';
    }


    void Subdivide(const uint nodeIdx, const Aabb &nodeBounds) {
        const BIHNode &node = bihNodes_[nodeIdx];

        if (node.primCount <= 2)
            return;

        const Vec3 extent =
                nodeBounds.maximum() - nodeBounds.minimum();

        int axis = 0;

        if (extent.y() > extent.x())
            axis = 1;

        if (extent.z() > extent[axis])
            axis = 2;

        const double splitPos =
                nodeBounds.minimum()[axis] + extent[axis] * 0.5;

        if (!AssignChildrenFromSplit(nodeIdx, splitPos, axis))
            return;

        auto [leftMax, rightMin] =
                UpdateNodeLeftMaxRightMin(nodeIdx, axis);

        // Expand clipping planes outwards to avoid precision-related misses.
        const double epsilon = BoundsEpsilon(
            nodeBounds.minimum()[axis],
            nodeBounds.maximum()[axis]
        );

        leftMax += epsilon;
        rightMin -= epsilon;

        bihNodes_[nodeIdx].axis = static_cast<uint8_t>(axis);
        bihNodes_[nodeIdx].leftMax = leftMax;
        bihNodes_[nodeIdx].rightMin = rightMin;

        Aabb leftBounds = nodeBounds;
        Aabb rightBounds = nodeBounds;

        leftBounds.maximum()[axis] = leftMax;
        rightBounds.minimum()[axis] = rightMin;

        const uint leftChildIdx = bihNodes_[nodeIdx].leftChildIdx;
        const uint rightChildIdx = bihNodes_[nodeIdx].rightChildIdx;

        Subdivide(leftChildIdx, leftBounds);
        Subdivide(rightChildIdx, rightBounds);
    }


    bool AssignChildrenFromSplit(
        const uint nodeIdx,
        const double splitPos,
        const int splitAxis
    ) {
        if (splitAxis < 0 || splitAxis >= 3) {
            throw std::runtime_error("Axis goes from 0 through 2");
        }

        BIHNode &node = bihNodes_[nodeIdx];

        // Nothing to split.
        if (node.primCount == 0) {
            return false;
        }

        // Partition primitives according to their centroids.
        // Bias the split slightly toward the right so centroids that land
        // on the plane are assigned consistently with the padded bounds.
        const double splitEpsilon = BoundsEpsilon(
            splitPos - BoundsEpsilon(splitPos, splitPos),
            splitPos + BoundsEpsilon(splitPos, splitPos)
        );
        const double paddedSplitPos = splitPos + splitEpsilon;
        int i = static_cast<int>(node.firstPrimIdx);
        int j = i + static_cast<int>(node.primCount) - 1;

        while (i <= j) {
            if (centroids_[objectsIdx_[i]][splitAxis] < paddedSplitPos) {
                ++i;
            } else {
                std::swap(objectsIdx_[i], objectsIdx_[j]);
                --j;
            }
        }

        // Calculate the number of primitives in the left child.
        const uint leftCount = i - node.firstPrimIdx;

        // Failed split: keep this node as a leaf.
        if (leftCount == 0 || leftCount == node.primCount) {
            return false;
        }

        if (nodesUsed_ + 2 > bihNodes_.size()) {
            throw std::runtime_error("BIH node capacity exceeded");
        }

        // Allocate child nodes.
        const uint leftChildIdx = nodesUsed_++;
        const uint rightChildIdx = nodesUsed_++;

        bihNodes_[leftChildIdx].firstPrimIdx = node.firstPrimIdx;
        bihNodes_[leftChildIdx].primCount = leftCount;

        bihNodes_[rightChildIdx].firstPrimIdx = i;
        bihNodes_[rightChildIdx].primCount = node.primCount - leftCount;

        // Update parent node.
        node.leftChildIdx = leftChildIdx;
        node.rightChildIdx = rightChildIdx;
        node.primCount = 0;

        return true;
    }


    [[nodiscard]] std::tuple<double, double>
    UpdateNodeLeftMaxRightMin(
        const uint nodeIdx,
        const uint axis
    ) const {
        const auto &leftChild =
                bihNodes_[bihNodes_[nodeIdx].leftChildIdx];

        const auto &rightChild =
                bihNodes_[bihNodes_[nodeIdx].rightChildIdx];

        double leftMax = -simpleRT::infinity;
        double rightMin = simpleRT::infinity;

        for (uint i = 0; i < leftChild.primCount; ++i) {
            Aabb bounds;

            if (!objects_[objectsIdx_[leftChild.firstPrimIdx + i]]
                ->boundingBox(bounds)) {
                throw std::runtime_error(
                    "BIH objects need bounding box"
                );
            }

            leftMax = std::max(
                leftMax,
                static_cast<double>(bounds.maximum()[axis])
            );
        }

        for (uint i = 0; i < rightChild.primCount; ++i) {
            Aabb bounds;

            if (!objects_[objectsIdx_[rightChild.firstPrimIdx + i]]
                ->boundingBox(bounds)) {
                throw std::runtime_error(
                    "BIH objects need bounding box"
                );
            }

            rightMin = std::min(
                rightMin,
                static_cast<double>(bounds.minimum()[axis])
            );
        }

        return {leftMax, rightMin};
    }

    [[nodiscard]] Aabb CalculateBoundsOfAllPrimitives(const uint nodeIdx) const {
        const BIHNode &node = bihNodes_[nodeIdx];

        if (node.primCount <= 0) throw std::runtime_error("BVH nodes need at least one primitive");

        // Initialise maxBounds
        Aabb maxBounds;
        bool result = objects_[objectsIdx_[node.firstPrimIdx]]->boundingBox(maxBounds);
        if (!result) {
            throw std::runtime_error("BIH objects need bounding box");
        }

        for (int i = static_cast<int>(node.firstPrimIdx); i < static_cast<int>(node.firstPrimIdx + node.primCount); i
             ++) {
            Aabb bounds;

            result = objects_[objectsIdx_[i]]->boundingBox(bounds);

            if (!result) {
                throw std::runtime_error("BIH objects need bounding box");
            }
            maxBounds.include(bounds);
        }

        for (int axis = 0; axis < 3; ++axis) {
            const double epsilon = BoundsEpsilon(
                maxBounds.minimum()[axis], maxBounds.maximum()[axis]);
            maxBounds.minimum()[axis] -= epsilon;
            maxBounds.maximum()[axis] += epsilon;
        }

        return maxBounds;
    }

    [[nodiscard]] static double BoundsEpsilon(
        const double minValue,
        const double maxValue
    ) {
        constexpr double relativeEpsilon = 1e-6;

        const double scale = std::max({
            1.0,
            std::abs(minValue),
            std::abs(maxValue),
            std::abs(maxValue - minValue)
        });

        return relativeEpsilon * scale;
    }
};

#endif //SIMPLE_RENDERER_BIH_H
