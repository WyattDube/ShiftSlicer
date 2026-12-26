#include "VisibilityCache.hpp"

#include <algorithm>
#include <utility>

namespace Slic3r::ModelInfo {

namespace {

// Exact comparisons on purpose, any change has to be noticed.
bool is_same_transformation(const Domain::Transform3d& a, const Domain::Transform3d& b)
{
    return a.matrix() == b.matrix();
}

bool is_same_params(const Visibility::Params& a, const Visibility::Params& b)
{
    return a.raycasting_visibility_samples_count == b.raycasting_visibility_samples_count
        && a.fast_decimation_triangle_count_target == b.fast_decimation_triangle_count_target
        && a.sqr_rays_per_sample_point == b.sqr_rays_per_sample_point;
}

} // namespace

std::vector<VisibilityCache::VolumeState> VisibilityCache::get_volume_states(
    const Domain::ModelVolumePtrs& volumes
)
{
    std::vector<VolumeState> result;
    for (const Domain::ModelVolume* volume : volumes) {
        if (volume->type() != Domain::ModelVolumeType::MODEL_PART
            && volume->type() != Domain::ModelVolumeType::NEGATIVE_VOLUME) {
            continue;
        }
        const Domain::TriangleMesh& mesh{volume->mesh()};
        result.push_back(
            VolumeState{
                .mesh           = volume->mesh_ptr(),
                .facets_count   = mesh.its.indices.size(),
                .mesh_min       = mesh.stats().min,
                .mesh_max       = mesh.stats().max,
                .type           = volume->type(),
                .transformation = volume->get_matrix(),
            }
        );
    }
    return result;
}

bool VisibilityCache::is_same_volume(const VolumeState& a, const VolumeState& b)
{
    return a.type == b.type
        && !a.mesh.owner_before(b.mesh)
        && !b.mesh.owner_before(a.mesh)
        && a.facets_count == b.facets_count
        && a.mesh_min == b.mesh_min
        && a.mesh_max == b.mesh_max
        && is_same_transformation(a.transformation, b.transformation);
}

std::shared_ptr<const Visibility> VisibilityCache::get(
    const Domain::Transform3d& obj_transform,
    const Domain::ModelVolumePtrs& volumes,
    const Visibility::Params& params,
    const std::function<void()>& throw_if_canceled
)
{
    std::vector<VolumeState> volume_states{get_volume_states(volumes)};

    const auto it{std::find_if(
        m_entries.begin(),
        m_entries.end(),
        [&](const Entry& entry)
        {
            return is_same_params(entry.params, params)
                && is_same_transformation(entry.obj_transform, obj_transform)
                && std::equal(
                       entry.volumes.begin(),
                       entry.volumes.end(),
                       volume_states.begin(),
                       volume_states.end(),
                       is_same_volume
                );
        }
    )};
    if (it != m_entries.end()) {
        it->used = true;
        return it->visibility;
    }

    // Constructed in place, because the search tree of the visibility points to its samples.
    auto visibility{
        std::make_shared<const Visibility>(obj_transform, volumes, params, throw_if_canceled)
    };
    m_entries.push_back(
        Entry{
            .params        = params,
            .obj_transform = obj_transform,
            .volumes       = std::move(volume_states),
            .visibility    = visibility,
            .used          = true,
        }
    );
    return visibility;
}

void VisibilityCache::release_unused()
{
    std::erase_if(m_entries, [](const Entry& entry) { return !entry.used; });
    for (Entry& entry : m_entries) {
        entry.used = false;
    }
}

} // namespace Slic3r::ModelInfo
