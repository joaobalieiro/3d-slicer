#include <array>
#include <cstdlib>
#include <initializer_list>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "geometry/MeshTopology.hpp"
#include "geometry/MeshPrimitives.hpp"

using slicer::geometry::Mesh;
using slicer::geometry::VertexIndex;
using slicer::geometry::EdgeInfo;
using slicer::geometry::TopologyReport;
using slicer::geometry::analyzeTopology;
using slicer::geometry::adjacentFaces;

using slicer::math::Vector3;

/**
 * @brief Creates a mesh from explicitly defined test data.
 */
Mesh makeMesh(
    std::initializer_list<Vector3> vertices,
    std::initializer_list<
        std::array<VertexIndex, 3>
    > faces
)
{
    Mesh mesh;

    for (const auto& vertex : vertices)
    {
        mesh.addVertex(vertex);
    }

    for (const auto& face : faces)
    {
        mesh.addFace(
            face[0],
            face[1],
            face[2]
        );
    }

    return mesh;
}

/**
 * @brief Finds an edge by its canonical vertex indices.
 *
 * Uses a linear search for small test meshes.
 */
const EdgeInfo* findEdge(
    const TopologyReport& report,
    VertexIndex first,
    VertexIndex second
)
{
    for (const auto& edge : report.edges)
    {
        if (edge.first == first &&
            edge.second == second)
        {
            return &edge;
        }
    }

    return nullptr;
}

/**
 * @brief Checks the component assigned to a face.
 */
bool componentIs(
    const TopologyReport& report,
    std::size_t faceIndex,
    std::size_t componentIndex
)
{
    const auto& component =
        report.faceComponents.at(faceIndex);

    return component.has_value() &&
           *component == componentIndex;
}

/**
 * @brief Validates indexed mesh topology and face connectivity.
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

    // =========================================================
    // EMPTY MESH
    // =========================================================

    const Mesh emptyMesh;

    const auto emptyReport =
        analyzeTopology(emptyMesh);

    record(
        "Empty mesh has no edges",
        emptyReport.edges.empty() &&
        emptyReport.boundaryEdgeCount == 0 &&
        emptyReport.twoFaceEdgeCount == 0 &&
        emptyReport.nonManifoldEdgeCount == 0
    );

    record(
        "Empty mesh has no analyzed or excluded faces",
        emptyReport.analyzedFaceCount == 0 &&
        emptyReport.skippedRepeatedIndexFaceCount == 0
    );

    record(
        "Empty mesh has no connected components",
        emptyReport.componentCount == 0 &&
        emptyReport.faceComponents.empty() &&
        emptyReport.faceEdges.empty()
    );

    // =========================================================
    // SINGLE TRIANGLE
    // =========================================================

    const Mesh triangle = makeMesh(
        {
            {0, 0, 0},
            {1, 0, 0},
            {0, 1, 0}
        },
        {
            {0, 1, 2}
        }
    );

    const auto triangleReport =
        analyzeTopology(triangle);

    record(
        "Single triangle has three boundary edges",
        triangleReport.edges.size() == 3 &&
        triangleReport.boundaryEdgeCount == 3 &&
        triangleReport.twoFaceEdgeCount == 0 &&
        triangleReport.nonManifoldEdgeCount == 0
    );

    const auto* triangleEdge01 =
        findEdge(triangleReport, 0, 1);

    const auto* triangleEdge02 =
        findEdge(triangleReport, 0, 2);

    record(
        "Canonical edge indices preserve orientation",
        triangleEdge01 != nullptr &&
        triangleEdge02 != nullptr &&
        triangleEdge01->incidences.size() == 1 &&
        triangleEdge02->incidences.size() == 1 &&
        triangleEdge01->incidences[0].faceIndex == 0 &&
        triangleEdge02->incidences[0].faceIndex == 0 &&
        triangleEdge01->incidences[0].forward &&
        !triangleEdge02->incidences[0].forward
    );

    record(
        "Single triangle has no adjacent faces",
        adjacentFaces(triangleReport, 0).empty()
    );

    record(
        "Single triangle forms one component",
        triangleReport.componentCount == 1 &&
        triangleReport.analyzedFaceCount == 1 &&
        componentIs(triangleReport, 0, 0)
    );

    // =========================================================
    // INDEXED SQUARE
    // =========================================================

    const Mesh square = makeMesh(
        {
            {0, 0, 0},
            {1, 0, 0},
            {1, 1, 0},
            {0, 1, 0}
        },
        {
            {0, 1, 2},
            {0, 2, 3}
        }
    );

    const auto squareReport =
        analyzeTopology(square);

    record(
        "Indexed square has five unique edges",
        squareReport.edges.size() == 5
    );

    record(
        "Square edge classification",
        squareReport.boundaryEdgeCount == 4 &&
        squareReport.twoFaceEdgeCount == 1 &&
        squareReport.nonManifoldEdgeCount == 0 &&
        squareReport.inconsistentWindingEdgeCount == 0
    );

    const auto* sharedEdge =
        findEdge(squareReport, 0, 2);

    record(
        "Shared edge has two opposite incidences",
        sharedEdge != nullptr &&
        sharedEdge->incidences.size() == 2 &&
        sharedEdge->incidences[0].faceIndex == 0 &&
        sharedEdge->incidences[1].faceIndex == 1 &&
        !sharedEdge->incidences[0].forward &&
        sharedEdge->incidences[1].forward
    );

    record(
        "Square face adjacency is symmetric",
        adjacentFaces(squareReport, 0) ==
            std::vector<std::size_t>{1} &&
        adjacentFaces(squareReport, 1) ==
            std::vector<std::size_t>{0}
    );

    record(
        "Square faces belong to one component",
        squareReport.componentCount == 1 &&
        componentIs(squareReport, 0, 0) &&
        componentIs(squareReport, 1, 0)
    );

    record(
        "Shared edge uses one common edge index",
        squareReport.faceEdges[0].has_value() &&
        squareReport.faceEdges[1].has_value() &&
        (*squareReport.faceEdges[0])[2] ==
            (*squareReport.faceEdges[1])[0]
    );

    // =========================================================
    // INCONSISTENT WINDING
    // =========================================================

    const Mesh inconsistentSquare = makeMesh(
        {
            {0, 0, 0},
            {1, 0, 0},
            {1, 1, 0},
            {0, 1, 0}
        },
        {
            {0, 1, 2},
            {0, 3, 2}
        }
    );

    const auto inconsistentReport =
        analyzeTopology(inconsistentSquare);

    record(
        "Detect inconsistent face winding",
        inconsistentReport.inconsistentWindingEdgeCount == 1
    );

    record(
        "Reversed winding preserves connectivity",
        inconsistentReport.edges.size() == 5 &&
        inconsistentReport.boundaryEdgeCount == 4 &&
        inconsistentReport.twoFaceEdgeCount == 1 &&
        inconsistentReport.componentCount == 1
    );

    // =========================================================
    // CLOSED TETRAHEDRON
    // =========================================================

    const Mesh tetrahedron = makeMesh(
        {
            {0, 0, 0},
            {1, 0, 0},
            {0, 1, 0},
            {0, 0, 1}
        },
        {
            {0, 2, 1},
            {0, 1, 3},
            {1, 2, 3},
            {2, 0, 3}
        }
    );

    const auto tetraReport =
        analyzeTopology(tetrahedron);

    record(
        "Tetrahedron has six two-face edges",
        tetraReport.edges.size() == 6 &&
        tetraReport.twoFaceEdgeCount == 6
    );

    record(
        "Tetrahedron has no boundary or non-manifold edges",
        tetraReport.boundaryEdgeCount == 0 &&
        tetraReport.nonManifoldEdgeCount == 0
    );

    record(
        "Tetrahedron has consistent winding",
        tetraReport.inconsistentWindingEdgeCount == 0
    );

    record(
        "Tetrahedron forms one connected component",
        tetraReport.componentCount == 1 &&
        tetraReport.analyzedFaceCount == 4 &&
        adjacentFaces(tetraReport, 0) ==
            std::vector<std::size_t>{1, 2, 3}
    );

    // =========================================================
    // NON-MANIFOLD EDGE
    // =========================================================

    const Mesh nonManifoldMesh = makeMesh(
        {
            {0, 0, 0},
            {1, 0, 0},
            {0, 1, 0},
            {0, -1, 0},
            {0, 0, 1}
        },
        {
            {0, 1, 2},
            {1, 0, 3},
            {0, 1, 4}
        }
    );

    const auto nonManifoldReport =
        analyzeTopology(nonManifoldMesh);

    record(
        "Detect non-manifold edge",
        nonManifoldReport.edges.size() == 7 &&
        nonManifoldReport.boundaryEdgeCount == 6 &&
        nonManifoldReport.twoFaceEdgeCount == 0 &&
        nonManifoldReport.nonManifoldEdgeCount == 1
    );

    const auto* nonManifoldEdge =
        findEdge(nonManifoldReport, 0, 1);

    record(
        "Non-manifold edge preserves all three incidences",
        nonManifoldEdge != nullptr &&
        nonManifoldEdge->incidences.size() == 3 &&
        nonManifoldEdge->incidences[0].faceIndex == 0 &&
        nonManifoldEdge->incidences[1].faceIndex == 1 &&
        nonManifoldEdge->incidences[2].faceIndex == 2
    );

    record(
        "Non-manifold incidences remain connected",
        nonManifoldReport.componentCount == 1 &&
        adjacentFaces(nonManifoldReport, 0) ==
            std::vector<std::size_t>{1, 2}
    );

    // =========================================================
    // DISCONNECTED COMPONENTS
    // =========================================================

    const Mesh disconnectedMesh = makeMesh(
        {
            {0, 0, 0},
            {1, 0, 0},
            {0, 1, 0},
            {10, 0, 0},
            {11, 0, 0},
            {10, 1, 0}
        },
        {
            {0, 1, 2},
            {3, 4, 5}
        }
    );

    const auto disconnectedReport =
        analyzeTopology(disconnectedMesh);

    record(
        "Detect two disconnected components",
        disconnectedReport.componentCount == 2 &&
        componentIs(disconnectedReport, 0, 0) &&
        componentIs(disconnectedReport, 1, 1)
    );

    record(
        "Disconnected faces have no adjacency",
        adjacentFaces(disconnectedReport, 0).empty() &&
        adjacentFaces(disconnectedReport, 1).empty()
    );

    const Mesh vertexContactMesh = makeMesh(
        {
            {0, 0, 0},
            {1, 0, 0},
            {0, 1, 0},
            {-1, 0, 0},
            {0, -1, 0}
        },
        {
            {0, 1, 2},
            {0, 3, 4}
        }
    );

    const auto vertexContactReport =
        analyzeTopology(vertexContactMesh);

    record(
        "Vertex-only contact does not connect faces",
        vertexContactReport.componentCount == 2 &&
        adjacentFaces(vertexContactReport, 0).empty()
    );

    const Mesh coincidentMesh = makeMesh(
        {
            {0, 0, 0},
            {1, 0, 0},
            {0, 1, 0},
            {0, 0, 0},
            {1, 0, 0},
            {0, 1, 0}
        },
        {
            {0, 1, 2},
            {3, 4, 5}
        }
    );

    const auto coincidentReport =
        analyzeTopology(coincidentMesh);

    record(
        "Coincident positions do not imply index connectivity",
        coincidentReport.componentCount == 2 &&
        coincidentReport.edges.size() == 6 &&
        coincidentReport.boundaryEdgeCount == 6
    );

    // =========================================================
    // EXCLUDED FACES AND GEOMETRIC DEGENERACY
    // =========================================================

    Mesh repeatedIndicesMesh = square;

    repeatedIndicesMesh.addFace(0, 0, 1);
    repeatedIndicesMesh.addFace(2, 2, 2);

    const auto repeatedReport =
        analyzeTopology(repeatedIndicesMesh);

    record(
        "Exclude faces with repeated indices",
        repeatedReport.analyzedFaceCount == 2 &&
        repeatedReport.skippedRepeatedIndexFaceCount == 2 &&
        repeatedReport.edges.size() == 5
    );

    record(
        "Excluded faces have no assigned components",
        repeatedReport.faceComponents.size() == 4 &&
        !repeatedReport.faceComponents[2].has_value() &&
        !repeatedReport.faceComponents[3].has_value() &&
        !repeatedReport.faceEdges[2].has_value() &&
        !repeatedReport.faceEdges[3].has_value()
    );

    record(
        "Excluded faces have no adjacency",
        adjacentFaces(repeatedReport, 2).empty() &&
        adjacentFaces(repeatedReport, 3).empty() &&
        repeatedReport.componentCount == 1
    );

    const Mesh onlyExcludedMesh = makeMesh(
        {
            {0, 0, 0}
        },
        {
            {0, 0, 0}
        }
    );

    const auto onlyExcludedReport =
        analyzeTopology(onlyExcludedMesh);

    record(
        "Mesh containing only excluded faces",
        onlyExcludedReport.analyzedFaceCount == 0 &&
        onlyExcludedReport.skippedRepeatedIndexFaceCount == 1 &&
        onlyExcludedReport.edges.empty() &&
        onlyExcludedReport.componentCount == 0
    );

    const Mesh collinearMesh = makeMesh(
        {
            {0, 0, 0},
            {1, 0, 0},
            {2, 0, 0}
        },
        {
            {0, 1, 2}
        }
    );

    const auto collinearReport =
        analyzeTopology(collinearMesh);

    record(
        "Collinear face preserves indexed topology",
        collinearReport.analyzedFaceCount == 1 &&
        collinearReport.skippedRepeatedIndexFaceCount == 0 &&
        collinearReport.edges.size() == 3 &&
        collinearReport.componentCount == 1
    );

    // =========================================================
    // DUPLICATE FACES
    // =========================================================

    Mesh duplicateMesh = triangle;

    duplicateMesh.addFace(0, 1, 2);

    const auto duplicateReport =
        analyzeTopology(duplicateMesh);

    record(
        "Duplicate faces return unique neighboring indices",
        duplicateReport.analyzedFaceCount == 2 &&
        duplicateReport.twoFaceEdgeCount == 3 &&
        duplicateReport.inconsistentWindingEdgeCount == 3 &&
        adjacentFaces(duplicateReport, 0) ==
            std::vector<std::size_t>{1}
    );

    Mesh reversedDuplicateMesh = triangle;

    reversedDuplicateMesh.addFace(0, 2, 1);

    const auto reversedDuplicateReport =
        analyzeTopology(reversedDuplicateMesh);

    // Opposite duplicate faces satisfy local edge checks,
    // but this does not establish a valid solid surface.
    record(
        "Opposite duplicate faces preserve local incidences",
        reversedDuplicateReport.twoFaceEdgeCount == 3 &&
        reversedDuplicateReport.boundaryEdgeCount == 0 &&
        reversedDuplicateReport.inconsistentWindingEdgeCount == 0 &&
        reversedDuplicateReport.componentCount == 1
    );

    // =========================================================
    // INVALID ACCESS AND MESH PRESERVATION
    // =========================================================

    bool rejectedInvalidFace = false;

    try
    {
        adjacentFaces(squareReport, square.faceCount());
    }
    catch (const std::out_of_range&)
    {
        rejectedInvalidFace = true;
    }
    catch (...)
    {
        rejectedInvalidFace = false;
    }

    record(
        "Reject invalid face adjacency query",
        rejectedInvalidFace
    );

    record(
        "Preserve original mesh after topology analysis",
        square.vertexCount() == 4 &&
        square.faceCount() == 2 &&
        square.faces()[0].indices ==
            std::array<VertexIndex, 3>{0, 1, 2} &&
        square.faces()[1].indices ==
            std::array<VertexIndex, 3>{0, 2, 3} &&
        square.vertices()[2].x == 1.0 &&
        square.vertices()[2].y == 1.0 &&
        square.vertices()[2].z == 0.0
    );

    // =========================================================
    // NESTED AND DISJOINT BOUNDARIES
    // =========================================================

    // Topology alone cannot distinguish a cavity from two solids.
    const auto shells = [](bool nested)
    {
        auto outer = slicer::geometry::makeCube(10);
        const auto inner = slicer::geometry::makeCube(4);
        const auto offset = outer.vertexCount();
        for (auto p : inner.vertices())
        {
            if (!nested) p.x += 12;
            outer.addVertex(p);
        }
        for (const auto& face : inner.faces())
        {
            const auto& f = face.indices;
            outer.addFace(offset + f[0], offset + f[nested ? 2 : 1],
                          offset + f[nested ? 1 : 2]);
        }
        const auto report = analyzeTopology(outer);
        return report.componentCount == 2 && report.boundaryEdgeCount == 0 &&
               report.nonManifoldEdgeCount == 0 &&
               report.inconsistentWindingEdgeCount == 0;
    };
    record("A nested inward boundary is a second closed component", shells(true));
    record("Separate outward shells have the same edge counts", shells(false));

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