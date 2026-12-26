#include "Slic3r/Biz/Algorithms/AABBMesh.hpp"
#include "Slic3r/Biz/Algorithms/TriangleMesh.hpp"

#include <admesh/stl.h>
#include <catch2/catch_test_macros.hpp>
#include <tbb/parallel_for.h>

#include <atomic>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

using namespace Slic3r;

namespace TriMesh = Biz::Algorithms::TriangleMesh;

namespace {

std::vector<std::size_t> faces_of_vertex(const TriMesh::VertexFaceIndex& index, std::size_t vertex)
{
    return {index.begin(vertex), index.end(vertex)};
}

void check_adjacency(const AABBMesh& mesh, const indexed_triangle_set& its)
{
    const TriMesh::VertexFaceIndex expected{its};
    for (std::size_t i{0}; i < its.vertices.size(); ++i) {
        CAPTURE(i);
        CHECK(faces_of_vertex(mesh.vertex_face_index(), i) == faces_of_vertex(expected, i));
    }
    CHECK((mesh.face_neighbor_index() == TriMesh::its_face_neighbors(its)));
}

} // namespace

TEST_CASE("Adjacency indices are built only when asked for", "[AABBMesh]")
{
    const Domain::TriangleMesh cube{TriMesh::make_cube(10., 10., 10.)};
    const AABBMesh mesh{cube};

    // Neither of these needs the indices.
    const std::size_t initial_size{mesh.memsize()};
    CHECK(mesh.query_ray_hit({5., 5., 20.}, {0., 0., -1.}).is_hit());
    CHECK(mesh.squared_distance({5., 5., 12.}) > 0.);
    CHECK(mesh.memsize() == initial_size);

    mesh.vertex_face_index();
    const std::size_t size_with_vertex_faces{mesh.memsize()};
    CHECK(size_with_vertex_faces > initial_size);

    mesh.face_neighbor_index();
    const std::size_t full_size{mesh.memsize()};
    CHECK(full_size > size_with_vertex_faces);

    check_adjacency(mesh, cube.its);
    CHECK(mesh.memsize() == full_size);
}

TEST_CASE("Adjacency indices work in copied and moved meshes", "[AABBMesh]")
{
    const Domain::TriangleMesh cube{TriMesh::make_cube(10., 10., 10.)};
    const Domain::TriangleMesh sphere{TriMesh::make_sphere(5., 0.3)};
    std::optional<AABBMesh> original{cube};

    SECTION("Copied before the indices are built") {}
    SECTION("Copied after the indices are built") { check_adjacency(*original, cube.its); }

    const AABBMesh copy{*original};
    AABBMesh assigned{sphere};
    check_adjacency(assigned, sphere.its);
    assigned = *original;
    const AABBMesh moved{std::move(*original)};
    original.reset();

    check_adjacency(copy, cube.its);
    check_adjacency(assigned, cube.its);
    check_adjacency(moved, cube.its);
}

TEST_CASE("Adjacency indices can be asked for from several threads", "[AABBMesh]")
{
    const Domain::TriangleMesh sphere{TriMesh::make_sphere(5., 0.3)};
    const AABBMesh mesh{sphere};
    const std::size_t faces_count{sphere.its.indices.size()};

    std::atomic<std::size_t> incomplete_count{0};
    tbb::parallel_for(
        std::size_t{0},
        std::size_t{1000},
        [&](std::size_t i)
        {
            const std::size_t vertex{i % sphere.its.vertices.size()};
            if (mesh.vertex_face_index().count(vertex) == 0
                || mesh.face_neighbor_index().size() != faces_count) {
                ++incomplete_count;
            }
        }
    );

    CHECK(incomplete_count == 0);
    check_adjacency(mesh, sphere.its);
}
