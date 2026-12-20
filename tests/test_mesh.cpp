#include <array>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "geometry/Mesh.hpp"

using slicer::geometry::Mesh;
using slicer::geometry::VertexIndex;

/**
 * @brief Checks whether an operation throws the expected exception.
 *
 * Unexpected exception types are treated as test failures.
 */
template<typename Exception, typename Callable>
bool throwsAs(Callable operation)
{
    try
    {
        operation();
    }
    catch (const Exception&)
    {
        return true;
    }
    catch (...)
    {
        return false;
    }

    return false;
}

/**
 * @brief Validates mesh storage and structural integrity.
 *
 * Geometric degeneracy is intentionally preserved
 * for validation by future geometric algorithms.
 */
int main()
{
    int total = 0;
    int failures = 0;

    const auto record = [&](const char* name, bool passed)
    {
        ++total;
        failures += !passed;

        auto& output = passed ? std::cout : std::cerr;

        output << (passed ? "[PASS] " : "[FAIL] ")
               << name << '\n';
    };

    Mesh mesh;

    // =========================================================
    // MESH CONSTRUCTION
    // =========================================================

    record(
        "Empty mesh",
        mesh.vertexCount() == 0 &&
        mesh.faceCount() == 0 &&
        mesh.vertices().empty() &&
        mesh.faces().empty()
    );

    record(
        "Reject face in empty mesh",
        throwsAs<std::out_of_range>([&]()
        {
            mesh.addFace(0, 1, 2);
        })
    );

    const auto a = mesh.addVertex({0, 0, 0});
    const auto b = mesh.addVertex({1, 0, 0});
    const auto c = mesh.addVertex({1, 1, 0});
    const auto d = mesh.addVertex({0, 1, 0});

    record(
        "Sequential vertex indices",
        a == 0 && b == 1 && c == 2 && d == 3 &&
        mesh.vertexCount() == 4
    );

    {
        Mesh reserved;
        reserved.reserveFaces(256);
        record(
            "Face reservation leaves an empty mesh empty",
            reserved.faceCount() == 0 && reserved.vertexCount() == 0 &&
            reserved.faces().capacity() >= 256
        );

        reserved.addVertex({0, 0, 0});
        reserved.addVertex({1, 0, 0});
        reserved.addVertex({0, 1, 0});
        reserved.addFace(2, 0, 1);
        const auto capacity = reserved.faces().capacity();
        const auto* vertices = reserved.vertices().data();
        reserved.reserveFaces(1);
        record(
            "A smaller reservation retains capacity",
            reserved.faces().capacity() == capacity
        );

        reserved.reserveFaces(capacity + 1);
        record(
            "Growing face storage preserves vertices and winding",
            reserved.vertices().data() == vertices &&
            reserved.faceCount() == 1 &&
            reserved.faces().front().indices ==
                std::array<VertexIndex, 3>{2, 0, 1}
        );

        record(
            "Unrepresentable reservations preserve the mesh",
            throwsAs<std::length_error>([&]()
            {
                reserved.reserveFaces((std::numeric_limits<std::size_t>::max)());
            }) &&
            reserved.faceCount() == 1 && reserved.vertexCount() == 3
        );
    }

    Mesh coordinateMesh;

    const auto pointIndex =
        coordinateMesh.addVertex({-2.5, 3.25, -4.0});

    record(
        "Preserve vertex coordinates",
        pointIndex == 0 &&
        coordinateMesh.vertices().size() == 1 &&
        coordinateMesh.vertices()[0].x == -2.5 &&
        coordinateMesh.vertices()[0].y == 3.25 &&
        coordinateMesh.vertices()[0].z == -4.0
    );

    record(
        "Vertices without faces",
        mesh.vertexCount() == 4 &&
        mesh.faceCount() == 0
    );

    // =========================================================
    // INDEXED TRIANGULAR FACES
    // =========================================================

    const auto firstFace = mesh.addFace(a, b, c);

    record(
        "First face insertion",
        firstFace == 0 && mesh.faceCount() == 1
    );

    record(
        "Preserve face index order",
        mesh.faces().size() == 1 &&
        mesh.faces()[0].indices ==
            std::array<VertexIndex, 3>{0, 1, 2}
    );

    const auto secondFace = mesh.addFace(a, c, d);

    record(
        "Second face insertion",
        secondFace == 1 && mesh.faceCount() == 2
    );

    record(
        "Shared vertices between faces",
        mesh.vertexCount() == 4 &&
        mesh.faces().size() == 2 &&
        mesh.faces()[0].indices[0] ==
            mesh.faces()[1].indices[0] &&
        mesh.faces()[0].indices[2] ==
            mesh.faces()[1].indices[1]
    );

    const auto reversedFace = mesh.addFace(a, c, b);

    record(
        "Preserve reversed face winding",
        reversedFace == 2 &&
        mesh.faces().size() == 3 &&
        mesh.faces()[2].indices ==
            std::array<VertexIndex, 3>{0, 2, 1}
    );

    // =========================================================
    // ORIGINAL GEOMETRY PRESERVATION
    // =========================================================

    const auto duplicateVertex =
        mesh.addVertex({0, 0, 0});

    record(
        "Preserve duplicate vertex positions",
        duplicateVertex == 4 &&
        duplicateVertex != a &&
        mesh.vertexCount() == 5
    );

    const auto repeatedFace = mesh.addFace(a, a, b);

    record(
        "Preserve repeated face indices",
        repeatedFace == 3 &&
        mesh.faces().size() == 4 &&
        mesh.faces()[3].indices ==
            std::array<VertexIndex, 3>{0, 0, 1}
    );

    const auto collinearVertex =
        mesh.addVertex({2, 0, 0});

    const auto collinearFace =
        mesh.addFace(a, b, collinearVertex);

    record(
        "Preserve collinear triangle",
        collinearVertex == 5 &&
        collinearFace == 4 &&
        mesh.faces().size() == 5 &&
        mesh.faces()[4].indices ==
            std::array<VertexIndex, 3>{0, 1, 5}
    );

    // =========================================================
    // INVALID INPUT REJECTION
    // =========================================================

    const auto verticesBefore = mesh.vertexCount();
    const auto facesBefore = mesh.faceCount();

    const auto invalidIndex = mesh.vertexCount();

    record(
        "Reject invalid first face index",
        throwsAs<std::out_of_range>([&]()
        {
            mesh.addFace(invalidIndex, b, c);
        })
    );

    record(
        "Reject invalid second face index",
        throwsAs<std::out_of_range>([&]()
        {
            mesh.addFace(a, invalidIndex, c);
        })
    );

    record(
        "Reject invalid third face index",
        throwsAs<std::out_of_range>([&]()
        {
            mesh.addFace(a, b, invalidIndex);
        })
    );

    record(
        "Reject maximum vertex index",
        throwsAs<std::out_of_range>([&]()
        {
            mesh.addFace(
                a,
                b,
                std::numeric_limits<VertexIndex>::max()
            );
        })
    );

    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const double infinity =
        std::numeric_limits<double>::infinity();

    record(
        "Reject NaN vertex coordinate",
        throwsAs<std::invalid_argument>([&]()
        {
            mesh.addVertex({nan, 0, 0});
        })
    );

    record(
        "Reject positive infinite vertex coordinate",
        throwsAs<std::invalid_argument>([&]()
        {
            mesh.addVertex({0, infinity, 0});
        })
    );

    record(
        "Reject negative infinite vertex coordinate",
        throwsAs<std::invalid_argument>([&]()
        {
            mesh.addVertex({0, 0, -infinity});
        })
    );

    // =========================================================
    // STRUCTURAL INTEGRITY
    // =========================================================

    record(
        "Preserve mesh after rejected insertions",
        mesh.vertexCount() == verticesBefore &&
        mesh.faceCount() == facesBefore &&
        mesh.vertices().size() == 6 &&
        mesh.vertices()[0].x == 0.0 &&
        mesh.vertices()[0].y == 0.0 &&
        mesh.vertices()[0].z == 0.0 &&
        mesh.faces().size() == 5 &&
        mesh.faces()[0].indices ==
            std::array<VertexIndex, 3>{0, 1, 2}
    );

    // =========================================================
    // TEST SUMMARY
    // =========================================================

    std::cout << "\nTotal tests: " << total << '\n';
    std::cout << "Passed: " << total - failures << '\n';
    std::cout << "Failed: " << failures << '\n';

    return failures == 0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}