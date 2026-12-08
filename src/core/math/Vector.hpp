#pragma once

namespace slicer::math
{
    struct Vector3
    {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
    };

    double dot(const Vector3& u, const Vector3& v);
}