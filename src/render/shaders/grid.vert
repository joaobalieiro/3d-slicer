#version 330 core

uniform vec3 uForward;
uniform vec3 uHorizontal;
uniform vec3 uVertical;

uniform vec3 uEye;
uniform vec4 uPlate;
uniform vec2 uLevels;

uniform int uPass;

out vec3 vRay;
out vec3 vTint;

// Plate corners run counterclockwise when viewed from above.
vec2 corner(int i)
{
    return vec2(
        i == 1 || i == 2 ? uPlate.z : uPlate.x,
        i >= 2 ? uPlate.w : uPlate.y
    );
}

void main()
{
    int id = gl_VertexID;

    vTint = vec3(0.0);
    vRay = vec3(0.0);

    // =====================================================
    // PROCEDURAL XY GRID
    // =====================================================

    if (uPass == 0)
    {
        vec2 p = vec2(
            id == 1 ? 3.0 : -1.0,
            id == 2 ? 3.0 : -1.0
        );

        gl_Position = vec4(p, 0.0, 1.0);

        vRay =
            uForward +
            p.x * uHorizontal +
            p.y * uVertical;

        return;
    }

    float bed = -uEye.z;

    vec3 p;

    // =====================================================
    // BUILD VOLUME EDGES
    // =====================================================

    if (uPass == 1)
    {
        // Two rectangular rings and four vertical edges.
        int edge = id / 2;
        int endPoint = id % 2;

        int i =
            (edge + (edge < 8 ? endPoint : 0)) % 4;

        bool top =
            edge < 8
                ? edge >= 4
                : endPoint == 1;

        p = vec3(
            corner(i),
            top ? uLevels.y : bed
        );

        vTint = vec3(0.46, 0.52, 0.60);
    }

    // =====================================================
    // PLATFORM SIDE WALLS
    // =====================================================

    else if (id < 24)
    {
        // Two outward-facing triangles per side.
        const int order[6] = int[6](
            0, 1, 2,
            2, 1, 3
        );

        int face = id / 6;
        int k = order[id % 6];

        p = vec3(
            corner((face + k % 2) % 4),
            k < 2 ? uLevels.x : bed
        );

        // Distinguish perpendicular walls through shading.
        float light =
            face % 2 == 0 ? 0.46 : 0.34;

        vTint = vec3(
            light,
            light + 0.035,
            light + 0.08
        );

        // Darken the lower edge of the platform.
        if (k < 2)
        {
            vTint *= 0.78;
        }
    }

    // =====================================================
    // PLATFORM UNDERSIDE
    // =====================================================

    else
    {
        // Clockwise from above so only the underside is visible.
        const int bottom[6] = int[6](
            0, 3, 1,
            1, 3, 2
        );

        p = vec3(
            corner(bottom[id - 24]),
            uLevels.x
        );

        vTint = vec3(0.27, 0.30, 0.35);
    }

    // Invert the ray basis. These background primitives use
    // the same perspective without extending the printable
    // mesh clipping range.
    p /= max(
        1.0,
        max(
            max(abs(p.x), abs(p.y)),
            abs(p.z)
        )
    );

    gl_Position = vec4(
        dot(p, uHorizontal) / dot(uHorizontal, uHorizontal),
        dot(p, uVertical) / dot(uVertical, uVertical),
        0.0,
        dot(p, uForward)
    );
}