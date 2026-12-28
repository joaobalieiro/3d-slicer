# Independent static library containing mathematical operations
# and domain logic, without Qt or OpenGL dependencies.
add_library(slicer_core STATIC
    math/Vector.hpp
    math/Vector.cpp
    math/Matrix.hpp
    math/Matrix.cpp
    math/Quaternion.hpp
    math/Quaternion.cpp
    scene/Transform.hpp
    scene/Transform.cpp
    scene/PoseEdit.hpp
    scene/Placement.hpp
    scene/PrintVolume.hpp
    scene/SceneState.hpp
    scene/PoseHistory.hpp
    scene/ObjectState.hpp
    scene/ObjectState.cpp
    scene/SupportAnchor.hpp
    scene/SupportBase.hpp
    scene/SupportBody.hpp
    scene/SupportCollection.hpp
    scene/SupportCollection.cpp
    slicing/SliceScene.hpp
    slicing/SliceScene.cpp
    slicing/MeshSection.hpp
    slicing/MeshSection.cpp
    slicing/Contours.hpp
    slicing/Contours.cpp
    slicing/Regions.hpp
    slicing/Regions.cpp
    slicing/SegmentRelation.hpp
    slicing/SegmentRelation.cpp
    slicing/PlanarArrangement.hpp
    slicing/PlanarArrangement.cpp
    slicing/BooleanRegions.hpp
    slicing/BooleanRegions.cpp
    slicing/SliceLayer.hpp
    slicing/SliceLayer.cpp
    geometry/Mesh.hpp
    geometry/Mesh.cpp
    geometry/Frustum.hpp
    geometry/Frustum.cpp
    geometry/MeshGeometry.hpp
    geometry/MeshGeometry.cpp
    geometry/MeshTopology.hpp
    geometry/MeshTopology.cpp
    geometry/MeshPrimitives.hpp
    geometry/MeshPrimitives.cpp
    geometry/Picking.hpp
    geometry/Picking.cpp
    camera/OrbitCamera.hpp
    camera/OrbitCamera.cpp
)

# Expose core headers to dependent targets, allowing the application
# and unit tests to share the same mathematical implementation.
target_include_directories(slicer_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)