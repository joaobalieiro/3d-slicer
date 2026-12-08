#include "Vector.hpp"

namespace slicer::math
{
    double dot(const Vector3& u, const Vector3& v)
    {
        return u.x * v.x
             + u.y * v.y
             + u.z * v.z;
    }
}