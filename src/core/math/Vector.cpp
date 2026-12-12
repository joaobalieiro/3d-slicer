#include "Vector.hpp"

namespace slicer::math
{
    // Euclidean dot product: u · v = ux*vx + uy*vy + uz*vz.
    double dot(const Vector3& u, const Vector3& v)
    {
        return u.x * v.x
             + u.y * v.y
             + u.z * v.z;
    }
}