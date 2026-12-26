#include "InstanceOutlineCache.hpp"

#include <algorithm>
#include <utility>

#include "Slic3r/Domain/ModelObject.hpp"

namespace Slic3r::GCode {

namespace {

bool is_same_mesh(
    const std::weak_ptr<const Domain::TriangleMesh>& a,
    const std::shared_ptr<const Domain::TriangleMesh>& b
)
{
    return !a.owner_before(b) && !b.owner_before(a);
}

bool is_same_transformation(const Domain::Transform3d& a, const Domain::Transform3d& b)
{
    // Exact comparison on purpose, any change of the placement has to be noticed.
    return a.matrix() == b.matrix();
}

} // namespace

bool InstanceOutlineCache::matches(const Entry& entry, const Domain::ModelInstance& instance)
{
    const Domain::ModelVolumePtrs& volumes{instance.get_object()->volumes};

    return is_same_transformation(entry.instance_transformation, instance.get_matrix())
        && std::equal(
            entry.volumes.begin(),
            entry.volumes.end(),
            volumes.begin(),
            volumes.end(),
            [](const VolumeState& state, const Domain::ModelVolume* volume)
            {
                const Domain::TriangleMesh& mesh{volume->mesh()};
                return state.type == volume->type()
                    && is_same_mesh(state.mesh, volume->mesh_ptr())
                    && state.facets_count == mesh.its.indices.size()
                    && state.mesh_min == mesh.stats().min
                    && state.mesh_max == mesh.stats().max
                    && is_same_transformation(state.transformation, volume->get_matrix());
            }
        );
}

Domain::Polygon InstanceOutlineCache::get(
    const Domain::ModelInstance& instance,
    const ComputeOutline& compute_outline
)
{
    const auto it{std::find_if(
        m_entries.begin(),
        m_entries.end(),
        [&instance](const Entry& entry) { return matches(entry, instance); }
    )};
    if (it != m_entries.end()) {
        it->used = true;
        return it->outline;
    }

    Entry entry;
    entry.instance_transformation = instance.get_matrix();
    for (const Domain::ModelVolume* volume : instance.get_object()->volumes) {
        const Domain::TriangleMesh& mesh{volume->mesh()};
        entry.volumes.push_back(VolumeState{
            .mesh           = volume->mesh_ptr(),
            .facets_count   = mesh.its.indices.size(),
            .mesh_min       = mesh.stats().min,
            .mesh_max       = mesh.stats().max,
            .type           = volume->type(),
            .transformation = volume->get_matrix()
        });
    }
    entry.outline = compute_outline();
    entry.used    = true;

    m_entries.push_back(std::move(entry));
    return m_entries.back().outline;
}

void InstanceOutlineCache::release_unused()
{
    std::erase_if(m_entries, [](const Entry& entry) { return !entry.used; });
    for (Entry& entry : m_entries) {
        entry.used = false;
    }
}

} // namespace Slic3r::GCode
