#ifndef libslic3r_VisibilityCache_hpp_
#define libslic3r_VisibilityCache_hpp_

#include <cstddef>
#include <functional>
#include <memory>
#include <vector>

#include "Slic3r/Domain/ModelVolume.hpp"
#include "Slic3r/Domain/TriangleMesh.hpp"
#include "Slic3r/Domain/Types.hpp"
#include "libslic3r/GCode/ModelVisibility.hpp"

namespace Slic3r::ModelInfo {

/**
 * @brief Keeps the visibility of objects, so that it is not computed again as long as nothing it
 * depends on changes.
 *
 * A visibility is reused only if the parameters and the object transformation are exactly the same
 * and the object has exactly the same model parts and negative volumes: the same meshes, types and
 * transformations in the same order. Other volumes do not affect the visibility and are ignored.
 */
class VisibilityCache
{
public:
    /**
     * @brief Returns the visibility of the volumes, computes it only if it is not known yet.
     *
     * Nothing is stored, if throw_if_canceled throws.
     */
    std::shared_ptr<const Visibility> get(
        const Domain::Transform3d& obj_transform,
        const Domain::ModelVolumePtrs& volumes,
        const Visibility::Params& params,
        const std::function<void()>& throw_if_canceled
    );

    /// @brief Forgets the visibilities, which were not asked for since the last call of this function.
    void release_unused();

    /// @brief Number of visibilities held.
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
        Visibility::Params                params;
        Domain::Transform3d               obj_transform{Domain::Transform3d::Identity()};
        std::vector<VolumeState>          volumes;
        std::shared_ptr<const Visibility> visibility;
        bool                              used{false};
    };

    static std::vector<VolumeState> get_volume_states(const Domain::ModelVolumePtrs& volumes);
    static bool is_same_volume(const VolumeState& a, const VolumeState& b);

    std::vector<Entry> m_entries;
};

} // namespace Slic3r::ModelInfo

#endif // libslic3r_VisibilityCache_hpp_
