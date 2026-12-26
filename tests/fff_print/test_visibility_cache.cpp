#include <catch2/catch_test_macros.hpp>

#include <memory>
#include <stdexcept>

#include "Slic3r/Biz/Algorithms/ModelObject.hpp"
#include "Slic3r/Biz/Algorithms/TriangleMesh.hpp"
#include "Slic3r/Domain/Model.hpp"
#include "libslic3r/GCode/VisibilityCache.hpp"

using namespace Slic3r;
using Biz::Algorithms::ModelObject::add_volume;
using Biz::Algorithms::TriangleMesh::make_cube;
using Slic3r::ModelInfo::Visibility;
using Slic3r::ModelInfo::VisibilityCache;

namespace {

struct VisibilityCacheFixture
{
    Domain::Model model;
    Domain::ModelObject* object{model.add_object()};
    Domain::ModelVolume* volume{add_volume(object, make_cube(10., 10., 10.))};

    Domain::Transform3d transformation{Domain::Transform3d::Identity()};
    Visibility::Params params{
        .raycasting_visibility_samples_count   = 100,
        .fast_decimation_triangle_count_target = 1000,
        .sqr_rays_per_sample_point             = 2,
    };
    VisibilityCache cache;

    std::shared_ptr<const Visibility> get(const Domain::ModelObject& queried)
    {
        return cache.get(transformation, queried.volumes, params, []() {});
    }
};

} // namespace

TEST_CASE_METHOD(VisibilityCacheFixture, "Visibility of an unchanged object is reused", "[Seams]")
{
    const std::shared_ptr<const Visibility> original{get(*object)};
    CHECK(get(*object) == original);

    // The slicing backend works with copies of the model sharing the meshes.
    const Domain::Model copy{model};
    CHECK(get(*copy.objects.front()) == original);

    // Modifiers are not considered.
    add_volume(object, make_cube(5., 5., 5.), Domain::ModelVolumeType::PARAMETER_MODIFIER);
    CHECK(get(*object) == original);

    const Visibility fresh{transformation, object->volumes, params, []() {}};
    CHECK(original->mesh_samples_visibility == fresh.mesh_samples_visibility);
    CHECK(original->mesh_samples_radius == fresh.mesh_samples_radius);
    const Domain::Vec3f point{10.f, 5.f, 5.f};
    CHECK(original->calculate_point_visibility(point) == fresh.calculate_point_visibility(point));
}

TEST_CASE_METHOD(VisibilityCacheFixture, "Visibility is computed again after any change", "[Seams]")
{
    const std::shared_ptr<const Visibility> original{get(*object)};

    SECTION("Object moved") { transformation.translation().x() += 0.001; }
    SECTION("Object scaled") { transformation.linear() *= 1.1; }
    SECTION("Volume moved") { volume->set_offset({0.001, 0., 0.}); }
    SECTION("Volume rotated") { volume->set_rotation({0., 0., 0.1}); }
    SECTION("Part added") { add_volume(object, make_cube(5., 5., 5.)); }
    SECTION("Negative volume added")
    {
        add_volume(object, make_cube(5., 5., 5.), Domain::ModelVolumeType::NEGATIVE_VOLUME);
    }
    SECTION("Mesh replaced") { volume->set_mesh(make_cube(10., 10., 10.)); }
    SECTION("Mesh scaled in place") { volume->scale_geometry_after_creation(2.f); }
    SECTION("Parameters changed") { params.raycasting_visibility_samples_count = 200; }

    const std::shared_ptr<const Visibility> changed{get(*object)};
    CHECK(changed != original);
    CHECK(get(*object) == changed);
}

TEST_CASE_METHOD(VisibilityCacheFixture, "Canceled visibility is not stored", "[Seams]")
{
    CHECK_THROWS_AS(
        cache.get(
            transformation,
            object->volumes,
            params,
            []() { throw std::runtime_error{"canceled"}; }
        ),
        std::runtime_error
    );
    CHECK(cache.size() == 0);

    CHECK(get(*object) != nullptr);
    CHECK(cache.size() == 1);
}

TEST_CASE_METHOD(VisibilityCacheFixture, "Visibilities not used by the last export are released", "[Seams]")
{
    const std::shared_ptr<const Visibility> original{get(*object)};
    cache.release_unused();
    CHECK(cache.size() == 1);

    transformation.translation().x() = 10.;
    const std::shared_ptr<const Visibility> moved{get(*object)};
    CHECK(cache.size() == 2);
    cache.release_unused();
    CHECK(cache.size() == 1);
    CHECK(get(*object) == moved);
}
