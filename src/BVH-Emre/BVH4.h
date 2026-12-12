
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "TraversalStats.h"
#include "../Intersections/Hittable.h"
#include "../Types/Vec3.h"
namespace BVH_SAH_4W {
    class BVH4 final : public Hittable {

    private:

        // Information stored for each primitive.
        struct PrimitiveInfo {
            std::shared_ptr<Hittable> object;
            Aabb bounds;
            Point3 centroid;
        };

        // Temporary binary BVH node.
        struct BinaryNode {
            Aabb bounds;

            std::unique_ptr<BinaryNode> left;
            std::unique_ptr<BinaryNode> right;

            std::size_t begin = 0;
            std::size_t end = 0;

            [[nodiscard]] bool isLeaf() const noexcept {
                return !left && !right;
            }
        };

        // Final 4-wide BVH node.
        struct Node {
            Aabb bounds;

            std::array<std::unique_ptr<Node>, 4> children{};

            std::size_t childCount = 0;

            std::size_t begin = 0;
            std::size_t end = 0;

            [[nodiscard]] bool isLeaf() const noexcept {
                return childCount == 0;
            }
        };

        std::vector<PrimitiveInfo> primitives_;

        std::unique_ptr<Node> root_;

        std::size_t maxLeafSize_;

        // Returns a selected coordinate from a Vec3.
        [[nodiscard]] static double component(
            const Vec3& value,
            int axis
        ) noexcept {

            if (axis == 0) return value.x();
            if (axis == 1) return value.y();

            return value.z();
        }

    public:

        explicit BVH4(
            std::vector<std::shared_ptr<Hittable>> objects,
            std::size_t maxLeafSize = 4
        )
            : maxLeafSize_(maxLeafSize)
        {
            if (maxLeafSize_ == 0) {
                throw std::invalid_argument(
                    "maxLeafSize must be greater than zero."
                );
            }

            primitives_.reserve(objects.size());

            // Collect primitive information.
            for (auto& object : objects) {

                if (!object) {
                    throw std::invalid_argument(
                        "BVH4 cannot contain a null object."
                    );
                }

                Aabb bounds;

                if (!object->boundingBox(bounds)) {
                    throw std::invalid_argument(
                        "BVH4 objects must provide a bounding box."
                    );
                }

                const Point3 centroid =
                    (bounds.minimum() + bounds.maximum()) / 2.0;

                primitives_.push_back({
                    std::move(object),
                    bounds,
                    centroid
                });
            }

            // Build a temporary binary hierarchy.
            if (!primitives_.empty()) {

                auto binaryRoot = buildBinary(
                    0,
                    primitives_.size()
                );

                // Collapse it into a 4-wide hierarchy.
                root_ = collapseToWide(*binaryRoot);
            }
        }

        // Standard Hittable interface.
        [[nodiscard]] bool hit(
            const Ray& ray,
            Interval interval,
            HitRecord& record
        ) const override {

            if (!root_) {
                return false;
            }

            return hitNode(
                *root_,
                ray,
                interval,
                record,
                nullptr
            );
        }

        // Hit function with traversal statistics.
        [[nodiscard]] bool hit(
            const Ray& ray,
            Interval interval,
            HitRecord& record,
            TraversalStats& stats
        ) const {

            stats.reset();

            if (!root_) {
                return false;
            }

            return hitNode(
                *root_,
                ray,
                interval,
                record,
                &stats
            );
        }

        // Returns the complete hierarchy's bounding box.
        [[nodiscard]] bool boundingBox(
            Aabb& output
        ) const override {

            if (!root_) {
                return false;
            }

            output = root_->bounds;
            return true;
        }

    private:

        // =====================================================
        // STEP 1: BUILD A TEMPORARY BINARY BVH
        // =====================================================

        [[nodiscard]] std::unique_ptr<BinaryNode> buildBinary(
            std::size_t begin,
            std::size_t end
        ) {

            auto node = std::make_unique<BinaryNode>();

            node->begin = begin;
            node->end = end;

            Aabb nodeBounds;

            for (std::size_t i = begin; i < end; ++i) {
                nodeBounds.include(primitives_[i].bounds);
            }

            node->bounds = nodeBounds;

            const std::size_t count = end - begin;

            // Stop when the leaf size is reached.
            if (count <= maxLeafSize_) {
                return node;
            }

            // Find centroid bounds.
            Point3 centroidMin = primitives_[begin].centroid;
            Point3 centroidMax = primitives_[begin].centroid;

            for (std::size_t i = begin + 1; i < end; ++i) {

                const Point3& centroid = primitives_[i].centroid;

                centroidMin = Point3{
                    std::min(centroidMin.x(), centroid.x()),
                    std::min(centroidMin.y(), centroid.y()),
                    std::min(centroidMin.z(), centroid.z())
                };

                centroidMax = Point3{
                    std::max(centroidMax.x(), centroid.x()),
                    std::max(centroidMax.y(), centroid.y()),
                    std::max(centroidMax.z(), centroid.z())
                };
            }

            const Vec3 extent = centroidMax - centroidMin;

            // Choose the axis with the largest extent.
            int axis = 0;

            if (extent.y() > extent.x()) {
                axis = 1;
            }

            if (extent.z() > component(extent, axis)) {
                axis = 2;
            }

            const std::size_t mid = begin + count / 2;

            // Median partition.
            std::nth_element(
                primitives_.begin() + begin,
                primitives_.begin() + mid,
                primitives_.begin() + end,

                [axis](const PrimitiveInfo& a, const PrimitiveInfo& b) {
                    return component(a.centroid, axis)
                         < component(b.centroid, axis);
                }
            );

            node->left = buildBinary(begin, mid);
            node->right = buildBinary(mid, end);

            return node;
        }

        // =====================================================
        // STEP 2: COLLAPSE BINARY NODES INTO 4-WIDE NODES
        // =====================================================

        [[nodiscard]] std::unique_ptr<Node> collapseToWide(
            const BinaryNode& binaryNode
        ) {

            auto wideNode = std::make_unique<Node>();

            wideNode->bounds = binaryNode.bounds;
            wideNode->begin = binaryNode.begin;
            wideNode->end = binaryNode.end;

            // Preserve binary leaves as wide leaves.
            if (binaryNode.isLeaf()) {
                return wideNode;
            }

            // Frontier contains the nodes that will become children.
            std::vector<const BinaryNode*> frontier;

            frontier.reserve(4);

            frontier.push_back(binaryNode.left.get());
            frontier.push_back(binaryNode.right.get());

            // Expand internal nodes until we have four children,
            // or until no more expansion is possible.
            while (frontier.size() < 4) {

                std::size_t selectedIndex = frontier.size();
                std::size_t largestPrimitiveCount = 0;

                // Find the expandable node containing the most primitives.
                for (std::size_t i = 0; i < frontier.size(); ++i) {

                    const BinaryNode* candidate = frontier[i];

                    if (candidate->isLeaf()) {
                        continue;
                    }

                    const std::size_t primitiveCount =
                        candidate->end - candidate->begin;

                    if (primitiveCount > largestPrimitiveCount) {

                        largestPrimitiveCount = primitiveCount;
                        selectedIndex = i;
                    }
                }

                // No expandable node remains.
                if (selectedIndex == frontier.size()) {
                    break;
                }

                const BinaryNode* expanded = frontier[selectedIndex];

                // Replace one binary node with its two children.
                auto position = frontier.begin() + selectedIndex;

                position = frontier.erase(position);

                position = frontier.insert(
                    position,
                    expanded->right.get()
                );

                frontier.insert(
                    position,
                    expanded->left.get()
                );
            }

            // The resulting node has between 2 and 4 children.
            wideNode->childCount = frontier.size();

            for (std::size_t i = 0; i < frontier.size(); ++i) {

                wideNode->children[i] =
                    collapseToWide(*frontier[i]);
            }

            return wideNode;
        }

        // =====================================================
        // STEP 3: TRAVERSE THE 4-WIDE BVH
        // =====================================================

        [[nodiscard]] bool hitNode(
            const Node& node,
            const Ray& ray,
            Interval interval,
            HitRecord& record,
            TraversalStats* stats
        ) const {

            // Count every bounding box test.
            if (stats) {
                ++stats->boundsTests;
            }

            if (!node.bounds.hit(ray, interval)) {
                return false;
            }

            // Count nodes whose bounding boxes intersect the ray.
            if (stats) {
                ++stats->traversalSteps;
            }

            // Test triangles stored in a leaf.
            if (node.isLeaf()) {

                bool hitAnything = false;
                double closestSoFar = interval.max();

                HitRecord tempRecord;

                for (std::size_t i = node.begin; i < node.end; ++i) {

                    const Interval searchInterval{
                        interval.min(),
                        closestSoFar
                    };

                    if (stats) {
                        ++stats->intersectionTests;
                    }

                    if (primitives_[i].object->hit(
                        ray,
                        searchInterval,
                        tempRecord
                    )) {

                        hitAnything = true;
                        closestSoFar = tempRecord.t;
                        record = tempRecord;
                    }
                }

                return hitAnything;
            }

            // Visit up to four children.
            bool hitAnything = false;
            double closestSoFar = interval.max();

            HitRecord childRecord;

            for (std::size_t i = 0; i < node.childCount; ++i) {

                const Interval childInterval{
                    interval.min(),
                    closestSoFar
                };

                if (hitNode(
                    *node.children[i],
                    ray,
                    childInterval,
                    childRecord,
                    stats
                )) {

                    hitAnything = true;
                    closestSoFar = childRecord.t;
                    record = childRecord;
                }
            }

            return hitAnything;
        }
    };
}