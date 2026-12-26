#ifndef slic3r_GCode_InstanceOutlineCache_hpp_
#define slic3r_GCode_InstanceOutlineCache_hpp_

#include <cstddef>
#include <functional>
#include <memory>
#include <vector>

#include "Slic3r/Domain/ModelInstance.hpp"
#include "Slic3r/Domain/ModelVolume.hpp"
#include "Slic3r/Domain/Polygon.hpp"
#include "Slic3r/Domain/TriangleMesh.hpp"
#include "Slic3r/Domain/Types.hpp"

namespace Slic3r::GCode {

/**
 * @brief Keeps the outlines of model instances projected to the bed, so that they are not
 * projected again as long as nothing they depend on changes.
 *
 * An outline is reused only if the instance has exactly the same transformation and its object has
 * exactly the same volumes: the same meshes, types and transformations in the same order.
 */
class InstanceOutlineCache
{
public:
    using ComputeOutline = std::function<Domain::Polygon()>;

    /// @brief Returns the outline of the instance, compute_outline is called only if it is not known yet.
    Domain::Polygon
    get(const Domain::ModelInstance& instance, const ComputeOutline& compute_outline);

    /// @brief Forgets the outlines, which were not asked for since the last call of this function.
    void release_unused();

    /// @brief Number of outlines held.
    std::size_t size() const { return m_entries.size(); }

private:
    struct VolumeState
    {
        // Does not keep the mesh alive. As long as the pointer exists, no other mesh compares equal to it,
        // even if it is allocated at the address of a mesh, which was already released.
        std::weak_ptr<const Domain::TriangleMesh> mesh;
        // Detect a mesh modified in place.
        std::size_t             facets_count{};
        Domain::Vec3f           mesh_min{Domain::Vec3f::Zero()};
        Domain::Vec3f           mesh_max{Domain::Vec3f::Zero()};
        Domain::ModelVolumeType type{};
        Domain::Transform3d     transformation{Domain::Transform3d::Identity()};
    };

    struct Entry
    {
        Domain::Transform3d      instance_transformation{Domain::Transform3d::Identity()};
        std::vector<VolumeState> volumes;
        Domain::Polygon          outline;
        bool                     used{false};
    };

    static bool matches(const Entry& entry, const Domain::ModelInstance& instance);

    std::vector<Entry> m_entries;
};

} // namespace Slic3r::GCode

#endif // slic3r_GCode_InstanceOutlineCache_hpp_
