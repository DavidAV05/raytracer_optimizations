
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <utility>
#include <vector>
#include <limits>
#include <unordered_set>


#include "../BVH-Emre/TraversalStats.h"
#include "../Intersections/Hittable.h"
#include "../Types/Vec3.h"

    // Structural statistics of the KD-tree.
    struct KDTreeBuildStats {
        std::size_t nodeCount = 0;
        std::size_t leafCount = 0;
        std::size_t maxDepth = 0;
        std::size_t primitiveReferences = 0;
        std::size_t duplicatedReferences = 0;
    };

    class KDTree final : public Hittable {

    private:

        // Information stored for each original primitive.
        struct PrimitiveInfo {
            std::shared_ptr<Hittable> object;
            Aabb bounds;
            Point3 centroid;
        };

        // A node represents a spatial cell.
        struct Node {

            Aabb bounds;

            int splitAxis = -1;
            double splitPosition = 0.0;

            std::unique_ptr<Node> left;
            std::unique_ptr<Node> right;

            // Original primitive indices stored in this leaf.
            std::vector<std::size_t> primitiveIndices;

            [[nodiscard]] bool isLeaf() const noexcept {
                return !left && !right;
            }
        };

        // Stores state shared by all recursive calls for one ray.
        struct TraversalContext {

            double minimumT;
            double closestSoFar;

            bool hitAnything = false;

            HitRecord closestRecord;

            TraversalStats* stats = nullptr;

            // Original primitive indices already tested by this ray.
            std::unordered_set<std::size_t> testedPrimitiveIndices;

            TraversalContext(
                Interval interval,
                TraversalStats* traversalStats
            )
                : minimumT(interval.min()),
                  closestSoFar(interval.max()),
                  stats(traversalStats)
            {
                testedPrimitiveIndices.reserve(64);
            }
        };

        std::vector<PrimitiveInfo> primitives_;

        std::unique_ptr<Node> root_;

        std::size_t maxLeafSize_;
        std::size_t maxDepth_;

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

        explicit KDTree(
            std::vector<std::shared_ptr<Hittable>> objects,
            std::size_t maxLeafSize = 4,
            std::size_t maxDepth = 32
        )
            : maxLeafSize_(maxLeafSize),
              maxDepth_(maxDepth)
        {
            if (maxLeafSize_ == 0) {
                throw std::invalid_argument(
                    "KD-tree maxLeafSize must be greater than zero."
                );
            }

            if (maxDepth_ == 0) {
                throw std::invalid_argument(
                    "KD-tree maxDepth must be greater than zero."
                );
            }

            primitives_.reserve(objects.size());

            Aabb rootBounds;

            // Collect primitive information.
            for (auto& object : objects) {

                if (!object) {
                    throw std::invalid_argument(
                        "KD-tree cannot contain a null object."
                    );
                }

                Aabb bounds;

                if (!object->boundingBox(bounds)) {
                    throw std::invalid_argument(
                        "KD-tree objects must provide a bounding box."
                    );
                }

                const Point3 centroid =
                    (bounds.minimum() + bounds.maximum()) / 2.0;

                primitives_.push_back({
                    std::move(object),
                    bounds,
                    centroid
                });

                rootBounds.include(bounds);
            }

            // Build the root node.
            if (!primitives_.empty()) {

                std::vector<std::size_t> indices(
                    primitives_.size()
                );

                std::iota(
                    indices.begin(),
                    indices.end(),
                    0
                );

                root_ = buildNode(
                    std::move(indices),
                    rootBounds,
                    0
                );
            }
        }

        // Standard Hittable interface.
        [[nodiscard]] bool hit(
            const Ray& ray,
            Interval interval,
            HitRecord& record
        ) const override {

            return trace(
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

            return trace(
                ray,
                interval,
                record,
                &stats
            );
        }

        // Returns the complete KD-tree bounding box.
        [[nodiscard]] bool boundingBox(
            Aabb& output
        ) const override {

            if (!root_) {
                return false;
            }

            output = root_->bounds;
            return true;
        }

        [[nodiscard]] std::size_t primitiveCount() const noexcept {
            return primitives_.size();
        }

        // Exposes root split information for validation purposes.
        [[nodiscard]] bool rootSplitInfo(
            int& axis,
            double& position
        ) const noexcept {

            if (!root_ || root_->isLeaf()) {
                return false;
            }

            axis = root_->splitAxis;
            position = root_->splitPosition;

            return true;
        }

        // Returns structural statistics for analysis.
        [[nodiscard]] KDTreeBuildStats buildStats() const {

            KDTreeBuildStats stats;

            if (root_) {
                collectBuildStats(*root_, 0, stats);
            }

            if (stats.primitiveReferences > primitives_.size()) {
                stats.duplicatedReferences =
                    stats.primitiveReferences - primitives_.size();
            }

            return stats;
        }

    private:

        // Starts one ray traversal and creates its mailbox.
        [[nodiscard]] bool trace(
            const Ray& ray,
            Interval interval,
            HitRecord& record,
            TraversalStats* stats
        ) const {

            if (stats) {
                stats->reset();
            }

            if (!root_) {
                return false;
            }

            // One mailbox context per ray.
            TraversalContext context(
                interval,
                stats
            );

            hitNode(
                *root_,
                ray,
                interval,
                context
            );

            if (context.hitAnything) {
                record = context.closestRecord;
            }

            return context.hitAnything;
        }

        // =====================================================
        // STEP 1: RECURSIVE SPATIAL CONSTRUCTION
        // =====================================================

        [[nodiscard]] std::unique_ptr<Node> buildNode(
            std::vector<std::size_t> indices,
            const Aabb& cellBounds,
            std::size_t depth
        ) {

            auto node = std::make_unique<Node>();

            node->bounds = cellBounds;

            // Stop when the leaf size or maximum depth is reached.
            if (indices.size() <= maxLeafSize_ ||
                depth >= maxDepth_) {

                node->primitiveIndices = std::move(indices);
                return node;
                }

            // Calculate centroid extents.
            Point3 centroidMin = primitives_[indices.front()].centroid;
            Point3 centroidMax = centroidMin;

            for (const std::size_t index : indices) {

                const Point3& centroid = primitives_[index].centroid;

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

            const Vec3 centroidExtent =
                centroidMax - centroidMin;

            // Try axes in descending order of centroid extent.
            std::array<int, 3> axes{0, 1, 2};

            std::sort(
                axes.begin(),
                axes.end(),
                [&centroidExtent](int a, int b) {
                    return component(centroidExtent, a) >
                           component(centroidExtent, b);
                }
            );

            // Try to find a valid spatial split.
            for (const int axis : axes) {

                if (component(centroidExtent, axis) <= 1e-12) {
                    continue;
                }

                // Collect and sort centroid coordinates.
                std::vector<double> coordinates;
                coordinates.reserve(indices.size());

                for (const std::size_t index : indices) {
                    coordinates.push_back(
                        component(primitives_[index].centroid, axis)
                    );
                }

                std::sort(
                    coordinates.begin(),
                    coordinates.end()
                );

                // Median split position.
                const std::size_t middle = coordinates.size() / 2;

                const double splitPosition =
                    coordinates.size() % 2 == 0
                        ? (coordinates[middle - 1] + coordinates[middle]) * 0.5
                        : coordinates[middle];

                const double cellMinimum =
                    component(cellBounds.minimum(), axis);

                const double cellMaximum =
                    component(cellBounds.maximum(), axis);

                // The plane must lie inside the current spatial cell.
                if (!std::isfinite(splitPosition) ||
                    splitPosition <= cellMinimum ||
                    splitPosition >= cellMaximum) {

                    continue;
                    }

                std::vector<std::size_t> leftIndices;
                std::vector<std::size_t> rightIndices;

                leftIndices.reserve(indices.size());
                rightIndices.reserve(indices.size());

                // Assign triangles according to bounding-box overlap.
                for (const std::size_t index : indices) {

                    const Aabb& bounds = primitives_[index].bounds;

                    const double primitiveMinimum =
                        component(bounds.minimum(), axis);

                    const double primitiveMaximum =
                        component(bounds.maximum(), axis);

                    // A primitive can be assigned to both children.
                    if (primitiveMinimum <= splitPosition) {
                        leftIndices.push_back(index);
                    }

                    if (primitiveMaximum >= splitPosition) {
                        rightIndices.push_back(index);
                    }
                }

                // Reject invalid or non-progressing splits.
                if (leftIndices.empty() ||
                    rightIndices.empty() ||
                    leftIndices.size() >= indices.size() ||
                    rightIndices.size() >= indices.size()) {

                    continue;
                    }

                // Create the left and right spatial cells.
                Point3 leftMaximum = cellBounds.maximum();
                leftMaximum[axis] = splitPosition;

                Point3 rightMinimum = cellBounds.minimum();
                rightMinimum[axis] = splitPosition;

                const Aabb leftBounds{
                    cellBounds.minimum(),
                    leftMaximum
                };

                const Aabb rightBounds{
                    rightMinimum,
                    cellBounds.maximum()
                };

                node->splitAxis = axis;
                node->splitPosition = splitPosition;

                node->left = buildNode(
                    std::move(leftIndices),
                    leftBounds,
                    depth + 1
                );

                node->right = buildNode(
                    std::move(rightIndices),
                    rightBounds,
                    depth + 1
                );

                return node;
            }

            // No valid split was found. Keep the node as a leaf.
            node->primitiveIndices = std::move(indices);

            return node;
        }

        // =====================================================
        // STEP 2: RAY TRAVERSAL
        // =====================================================



        void hitNode(
            const Node& node,
            const Ray& ray,
            Interval cellInterval,
            TraversalContext& context
        ) const {

            // =====================================================
            // STEP 1: TEST THE CURRENT SPATIAL CELL
            // =====================================================

            // Count every bounding box test.
            if (context.stats) {
                ++context.stats->boundsTests;
            }

            if (!node.bounds.hit(ray, cellInterval)) {
                return;
            }

            // Count nodes whose bounding boxes intersect the ray.
            if (context.stats) {
                ++context.stats->traversalSteps;
            }

            // =====================================================
            // STEP 2: LEAF NODE + MAILBOXING
            // =====================================================

            if (node.isLeaf()) {

                for (const std::size_t index : node.primitiveIndices) {

                    // Insert returns false if this triangle was
                    // already tested by the current ray.
                    const bool firstVisit =
                        context.testedPrimitiveIndices.insert(index).second;

                    // Skip duplicate references.
                    if (!firstVisit) {
                        continue;
                    }

                    // Stop if the closest possible interval is empty.
                    if (context.closestSoFar <= context.minimumT) {
                        break;
                    }

                    // IMPORTANT:
                    // Use the global ray interval, not the current
                    // leaf's cell interval.
                    //
                    // The same triangle may be referenced in multiple
                    // leaves. Its actual intersection can lie beyond
                    // the first leaf where it is encountered.

                    const Interval primitiveInterval{
                        context.minimumT,
                        context.closestSoFar
                    };

                    HitRecord tempRecord;

                    // Count only actual triangle intersection attempts.
                    if (context.stats) {
                        ++context.stats->intersectionTests;
                    }

                    if (primitives_[index].object->hit(
                        ray,
                        primitiveInterval,
                        tempRecord
                    )) {

                        context.hitAnything = true;
                        context.closestSoFar = tempRecord.t;
                        context.closestRecord = tempRecord;
                    }
                }

                return;
            }

            // =====================================================
            // STEP 3: INTERNAL NODE
            // =====================================================

            // Defensive handling for a node with a single child.
            if (!node.left) {
                if (node.right) {
                    hitNode(
                        *node.right,
                        ray,
                        cellInterval,
                        context
                    );
                }
                return;
            }

            if (!node.right) {
                hitNode(
                    *node.left,
                    ray,
                    cellInterval,
                    context
                );
                return;
            }

            const int axis = node.splitAxis;

            const double origin =
                component(ray.origin(), axis);

            const double direction =
                component(ray.direction(), axis);

            const double split =
                node.splitPosition;

            // =====================================================
            // STEP 4: RAY PARALLEL TO THE SPLIT PLANE
            // =====================================================

            if (direction == 0.0) {

                if (origin < split) {

                    hitNode(
                        *node.left,
                        ray,
                        cellInterval,
                        context
                    );

                    return;
                }

                if (origin > split) {

                    hitNode(
                        *node.right,
                        ray,
                        cellInterval,
                        context
                    );

                    return;
                }

                // Ray lies exactly on the split plane.
                // Both children may contain relevant triangles.

                hitNode(
                    *node.left,
                    ray,
                    cellInterval,
                    context
                );

                const double rightMaximum = std::min(
                    cellInterval.max(),
                    context.closestSoFar
                );

                if (rightMaximum > cellInterval.min()) {

                    const Interval rightInterval{
                        cellInterval.min(),
                        rightMaximum
                    };

                    hitNode(
                        *node.right,
                        ray,
                        rightInterval,
                        context
                    );
                }

                return;
            }

            // =====================================================
            // STEP 5: CALCULATE SPLIT PLANE INTERSECTION
            // =====================================================

            const double tPlane =
                (split - origin) / direction;

            // Direction determines the near and far sides.
            const Node* nearChild =
                direction > 0.0
                    ? node.left.get()
                    : node.right.get();

            const Node* farChild =
                direction > 0.0
                    ? node.right.get()
                    : node.left.get();

            // The ray has already crossed the split plane.
            if (tPlane <= cellInterval.min()) {

                hitNode(
                    *farChild,
                    ray,
                    cellInterval,
                    context
                );

                return;
            }

            // The ray does not reach the split plane
            // within the current cell interval.
            if (tPlane >= cellInterval.max()) {

                hitNode(
                    *nearChild,
                    ray,
                    cellInterval,
                    context
                );

                return;
            }

            // =====================================================
            // STEP 6: VISIT THE NEAR CHILD
            // =====================================================

            const double nearMaximum = std::min(
                cellInterval.max(),
                std::nextafter(
                    tPlane,
                    std::numeric_limits<double>::infinity()
                )
            );

            const Interval nearInterval{
                cellInterval.min(),
                nearMaximum
            };

            hitNode(
                *nearChild,
                ray,
                nearInterval,
                context
            );

            // =====================================================
            // STEP 7: MAILBOX-AWARE EARLY TERMINATION
            // =====================================================

            // The global closest hit is already before or exactly
            // at the split plane. The far child cannot improve it.
            if (context.hitAnything &&
                context.closestSoFar <= tPlane) {

                return;
                }

            // =====================================================
            // STEP 8: VISIT THE FAR CHILD IF NECESSARY
            // =====================================================

            const double farMinimum = std::max(
                cellInterval.min(),
                std::nextafter(
                    tPlane,
                    -std::numeric_limits<double>::infinity()
                )
            );

            const double farMaximum = std::min(
                cellInterval.max(),
                context.closestSoFar
            );

            if (farMaximum <= farMinimum) {
                return;
            }

            const Interval farInterval{
                farMinimum,
                farMaximum
            };

            hitNode(
                *farChild,
                ray,
                farInterval,
                context
            );
        }



        // =====================================================
        // STEP 3: COLLECT STRUCTURAL STATISTICS
        // =====================================================

        static void collectBuildStats(
            const Node& node,
            std::size_t depth,
            KDTreeBuildStats& stats
        ) {

            ++stats.nodeCount;

            stats.maxDepth = std::max(
                stats.maxDepth,
                depth
            );

            if (node.isLeaf()) {

                ++stats.leafCount;

                stats.primitiveReferences +=
                    node.primitiveIndices.size();

                return;
            }

            if (node.left) {
                collectBuildStats(
                    *node.left,
                    depth + 1,
                    stats
                );
            }

            if (node.right) {
                collectBuildStats(
                    *node.right,
                    depth + 1,
                    stats
                );
            }
        }
    };