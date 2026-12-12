#pragma once

#include <vector>
#include <cstdint>
#include <filesystem>

#include "../Scene/Scene.h"
#include "../Types/Vec3.h"
#include "../BVH-Emre/TraversalStats.h"
#include "Hittable.h"
#include <numeric>


struct BVHNode {
    Vec3 aabbMin;
    Vec3 aabbMax;

    uint32_t leftChild = 0;
    uint32_t rightChild = 0;

    uint32_t firstPrimIdx = 0;
    uint32_t primCount = 0;
};

class BVH {
public:
    explicit BVH(const Scene &scene) {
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

        bvhNodes_.resize(2 * totalPrimitiveCount_ - 1);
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

        HitRecord tempRecord;

        // First: test bounded objects using the BVH.
        if (!bvhNodes_.empty()) {
            if (hit(
                ray,
                Interval(interval.min(), closestSoFar),
                tempRecord,
                rootNodeIdx_
            )) {
                hitAnything = true;
                closestSoFar = tempRecord.t;
                record = tempRecord;
            }
        }

        // Second: test unbounded objects directly.
        for (const auto &object: unboundedObjects_) {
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

        return hitAnything;
    }  */ //Gonna check it again




private:
    uint32_t rootNodeIdx_ = 0;
    // root node is zero, so 1 node is always used.
    uint32_t nodesUsed_ = 1;
    std::vector<BVHNode> bvhNodes_;

    uint32_t totalPrimitiveCount_;
    std::vector<std::shared_ptr<Hittable> > objects_;
    std::vector<std::shared_ptr<Hittable> > unboundedObjects_;
    std::vector<uint32_t> objectsIdx_;
    std::vector<Vec3> centroids_;

    [[nodiscard]] bool hitImpl(
        const Ray& ray,
        const Interval& interval,
        HitRecord& record,
        TraversalStats* stats
    ) const {
        bool hitAnything = false;
        double closestSoFar = interval.max();

        HitRecord tempRecord;

        // First: test bounded objects using the BVH.
        if (!bvhNodes_.empty()) {
            if (hit(
                ray,
                Interval(interval.min(), closestSoFar),
                tempRecord,
                rootNodeIdx_,
                stats
            )) {
                hitAnything = true;
                closestSoFar = tempRecord.t;
                record = tempRecord;
            }
        }

        // Second: test unbounded objects directly.
        // These are not counted as triangle tests.
        for (const auto& object : unboundedObjects_) {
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

        return hitAnything;
    }

    void buildBVH() {
        // Populate object idx vector
        std::iota(objectsIdx_.begin(), objectsIdx_.end(), 0);

        for (uint i = 0; i < totalPrimitiveCount_; i++) {
            Aabb bounds;
            const bool test = objects_[i]->boundingBox(bounds);

            if (!test) {
                throw std::runtime_error("BVH objects need bounding box");
            }

            centroids_[i] = (bounds.maximum() + bounds.minimum()) * 0.5f;
        }

        // Assign all triangles to the root node
        BVHNode &root = bvhNodes_[rootNodeIdx_];
        root.leftChild = root.rightChild = 0;
        root.firstPrimIdx = 0;
        root.primCount = totalPrimitiveCount_;

        // Update bounds of root node
        UpdateNodeBounds(rootNodeIdx_);

        // Subdivide root node
        Subdivide(rootNodeIdx_);

        std::cout << "Objects: " << objects_.size() << '\n';
        std::cout << "Primitives: " << totalPrimitiveCount_ << '\n';
        std::cout << "Nodes used: " << nodesUsed_ << '\n';
    }

    [[nodiscard]] bool hit(
        const Ray& ray,
        const Interval& interval,
        HitRecord& record,
        const uint nodeIdx,
        TraversalStats* stats
    ) const {
        const BVHNode& node = bvhNodes_[nodeIdx];

        const auto aabb = Aabb(node.aabbMin, node.aabbMax);

        // Count every bounding box test.
        if (stats) {
            ++stats->boundsTests;
        }

        if (!aabb.hit(ray, interval)) {
            return false;
        }

        // Count nodes whose bounding boxes intersect the ray.
        if (stats) {
            ++stats->traversalSteps;
        }

        // Leaf node
        if (node.primCount > 0) {
            bool hitAnything = false;
            double closestSoFar = interval.max();

            for (uint32_t i = node.firstPrimIdx;
                 i < node.firstPrimIdx + node.primCount;
                 ++i) {

                HitRecord tempRecord;

                // Count each primitive intersection attempt.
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

        // Traverse left child.
        const bool hitLeft = hit(
            ray,
            interval,
            record,
            node.leftChild,
            stats
        );

        // Check whether the right child can contain a closer hit.
        Interval rightInterval = interval;

        if (hitLeft) {
            rightInterval = Interval(interval.min(), record.t);
        }

        // Traverse right child.
        const bool hitRight = hit(
            ray,
            rightInterval,
            record,
            node.rightChild,
            stats
        );

        return hitLeft || hitRight;
    }

    void UpdateNodeBounds(const uint nodeIdx) {
        BVHNode &node = bvhNodes_[nodeIdx];
        node.aabbMin = Vec3(1e30f, 1e30f, 1e30f);
        node.aabbMax = Vec3(-1e30f, -1e30f, -1e30f);


        for (uint i = node.firstPrimIdx; i < node.firstPrimIdx + node.primCount; i++) {
            // Get bounds from object, also test if successful
            Aabb bounds;
            uint objIdx = objectsIdx_[i];
            const auto &cur_obj = objects_[objIdx];

            const bool test = cur_obj->boundingBox(bounds);
            if (!test) {
                throw std::runtime_error("BVH objects need bounding box");
            }

            // Update bounding box of BVH node
            node.aabbMin = Vec3::componentMin(bounds.minimum(), node.aabbMin);
            node.aabbMax = Vec3::componentMax(bounds.maximum(), node.aabbMax);
        }
    }

    void Subdivide(const uint nodeIdx) {
        BVHNode *node = &bvhNodes_[nodeIdx];
        if (node->primCount <= 2) return;

        // Determine dominant axes of bounding box
        Vec3 extent = node->aabbMax - node->aabbMin;

        int axis = 0;
        if (extent.y() > extent.x()) axis = 1;
        if (extent.z() > extent[axis]) axis = 2;
        const double splitPos = node->aabbMin[axis] + extent[axis] * 0.5;

        // Check which object is on splitpoint?
        int i = static_cast<int>(node->firstPrimIdx);
        int j = i + static_cast<int>(node->primCount) - 1;

        while (i <= j) {
            // Get value of 3D vector of most changed axes.
            if (centroids_[i][axis] < splitPos)
                i++;
            else {
                std::swap(objectsIdx_.at(i), objectsIdx_.at(j));
                std::swap(centroids_.at(i), centroids_.at(j));
                j--;
            }
        }

        // Create baby boxes
        const uint leftCount = i - node->firstPrimIdx;
        if (leftCount == 0 || leftCount == node->primCount) return;
        const uint leftChildIdx = nodesUsed_++;
        const uint rightChildIdx = nodesUsed_++;


        bvhNodes_[leftChildIdx].firstPrimIdx = node->firstPrimIdx;
        bvhNodes_[leftChildIdx].primCount = leftCount;
        bvhNodes_[rightChildIdx].firstPrimIdx = i;
        bvhNodes_[rightChildIdx].primCount = node->primCount - leftCount;

        node->leftChild = leftChildIdx;
        node->rightChild = rightChildIdx;
        node->primCount = 0;

        // Update bounding boxes
        UpdateNodeBounds(leftChildIdx);
        UpdateNodeBounds(rightChildIdx);

        // Recursion
        Subdivide(leftChildIdx);
        Subdivide(rightChildIdx);
    }
};
