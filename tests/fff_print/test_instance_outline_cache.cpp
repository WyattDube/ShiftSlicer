#include <catch2/catch_test_macros.hpp>

#include "Slic3r/Biz/Algorithms/ModelObject.hpp"
#include "Slic3r/Biz/Algorithms/TriangleMesh.hpp"
#include "Slic3r/Domain/Model.hpp"
#include "Slic3r/Domain/Point.hpp"
#include "libslic3r/GCode/InstanceOutlineCache.hpp"

using namespace Slic3r;
using Biz::Algorithms::ModelObject::add_volume;
using Biz::Algorithms::TriangleMesh::make_cube;
using GCode::InstanceOutlineCache;

namespace {

struct OutlineCacheFixture
{
    Domain::Model model;
    Domain::ModelObject* object{model.add_object()};
    Domain::ModelVolume* volume{add_volume(object, make_cube(10., 10., 10.))};
    Domain::ModelInstance* instance{object->add_instance()};

    InstanceOutlineCache cache;
    int computed_count{0};

    // Returns true if the outline had to be computed.
    bool is_computed(const Domain::ModelInstance& queried)
    {
        const int previous_count{computed_count};
        const Domain::Polygon outline{cache.get(
            queried,
            [this]()
            {
                ++computed_count;
                return Domain::Polygon{
                    Domain::Point(0, 0),
                    Domain::Point(1000, 0),
                    Domain::Point(0, 1000)
                };
            }
        )};
        REQUIRE(outline.points.size() == 3);
        return computed_count != previous_count;
    }
};

} // namespace

TEST_CASE_METHOD(OutlineCacheFixture, "Outline of an unchanged instance is reused", "[LabelObjects]")
{
    CHECK(is_computed(*instance));
    CHECK_FALSE(is_computed(*instance));

    // The slicing backend works with copies of the model sharing the meshes.
    const Domain::Model copy{model};
    CHECK_FALSE(is_computed(*copy.objects.front()->instances.front()));
}

TEST_CASE_METHOD(OutlineCacheFixture, "Outline is computed again after any change", "[LabelObjects]")
{
    REQUIRE(is_computed(*instance));

    SECTION("Instance moved") { instance->set_offset({0.001, 0., 0.}); }
    SECTION("Instance rotated") { instance->set_rotation({0., 0., 0.1}); }
    SECTION("Instance scaled") { instance->set_scaling_factor({1.1, 1., 1.}); }
    SECTION("Volume moved") { volume->set_offset({0.001, 0., 0.}); }
    SECTION("Volume rotated") { volume->set_rotation({0., 0., 0.1}); }
    SECTION("Volume scaled") { volume->set_scaling_factor({1.1, 1., 1.}); }
    SECTION("Volume type changed") { volume->set_type(Domain::ModelVolumeType::NEGATIVE_VOLUME); }
    SECTION("Volume added") { add_volume(object, make_cube(5., 5., 5.)); }
    SECTION("Mesh replaced") { volume->set_mesh(make_cube(10., 10., 10.)); }
    SECTION("Mesh scaled in place") { volume->scale_geometry_after_creation(2.f); }

    CHECK(is_computed(*instance));
    CHECK_FALSE(is_computed(*instance));
}

TEST_CASE_METHOD(OutlineCacheFixture, "Instances of one object have their own outlines", "[LabelObjects]")
{
    Domain::ModelInstance* second_instance{object->add_instance()};
    second_instance->set_offset({50., 0., 0.});

    CHECK(is_computed(*instance));
    CHECK(is_computed(*second_instance));
    CHECK_FALSE(is_computed(*instance));
    CHECK_FALSE(is_computed(*second_instance));
    CHECK(cache.size() == 2);
}

TEST_CASE_METHOD(OutlineCacheFixture, "Outlines not used by the last export are released", "[LabelObjects]")
{
    REQUIRE(is_computed(*instance));
    cache.release_unused();
    CHECK(cache.size() == 1);

    instance->set_offset({10., 0., 0.});
    REQUIRE(is_computed(*instance));
    cache.release_unused();
    CHECK(cache.size() == 1);
    CHECK_FALSE(is_computed(*instance));
}
