#version 330 core

in vec3 vRay;
in vec3 vTint;

uniform int uPass;

out vec4 fragColor;

uniform vec3 uEye;
uniform vec2 uPhase;
uniform vec4 uPlate;
uniform float uBlend;

float lines(
    vec2 p,
    vec2 pixel,
    float stepSize,
    float width
)
{
    vec2 d =
        abs(fract(p / stepSize + 0.5) - 0.5) * stepSize;

    vec2 coverage = clamp(
        0.5 * (width + 1.0) - d / pixel,
        0.0,
        1.0
    );

    coverage *= 1.0 - smoothstep(
        vec2(0.15),
        vec2(0.5),
        pixel / stepSize
    );

    return max(coverage.x, coverage.y);
}

void main()
{
    // The side walls, underside and build volume edges receive
    // their colors directly from the vertex shader.
    if (uPass != 0)
    {
        fragColor = vec4(vTint, 1.0);
        return;
    }

    // Coordinates relative to the eye, in minor grid intervals.
    float dz = vRay.z == 0.0 ? 1.0 : vRay.z;

    float depth = -uEye.z / dz;

    vec2 q = depth * vRay.xy;

    // Derivatives must be evaluated before divergent control flow.
    vec2 pixel = max(
        fwidth(q),
        vec2(1e-12)
    );

    vec2 axisEq =
        uEye.xy * vRay.z -
        uEye.z * vRay.xy;

    vec2 axisWidth = fwidth(axisEq);

    if (
        vRay.z == 0.0 ||
        depth <= 0.0 ||
        isinf(depth) ||
        any(isnan(q)) ||
        any(isinf(q)) ||
        any(isinf(pixel)) ||
        any(isnan(pixel))
    )
    {
        discard;
    }

    // The configured plate occupies only its physical XY footprint.
    bool plate =
        all(greaterThanEqual(q, uPlate.xy)) &&
        all(lessThanEqual(q, uPlate.zw));

    vec3 color = plate
        ? vec3(0.79, 0.81, 0.84)
        : vec3(0.125, 0.145, 0.180);

    vec2 p = q + uPhase;

    // Adjacent grid levels share their principal lines.
    float fine = lines(p, pixel, 1.0, 1.0);
    float mid = lines(p, pixel, 5.0, 1.4);
    float coarse = lines(p, pixel, 25.0, 1.4);

    float a = max(
        0.65 * fine,
        mid
    );

    float b = max(
        0.65 * lines(p, pixel, 5.0, 1.0),
        coarse
    );

    // Reduce the contrast outside the configured platform
    // to emphasize the actual printing area.
    vec3 gridColor = plate
        ? vec3(0.33, 0.36, 0.40)
        : vec3(0.24, 0.27, 0.31);

    color = mix(
        color,
        gridColor,
        mix(a, b, uBlend)
    );

    // X is the locus y = 0. Y is the locus x = 0.
    vec2 axes = clamp(
        1.5 - abs(axisEq) / max(axisWidth, vec2(1e-30)),
        0.0,
        1.0
    );

    color = mix(
        color,
        vec3(239, 68, 68) / 255.0,
        axes.y
    );

    color = mix(
        color,
        vec3(34, 197, 94) / 255.0,
        axes.x
    );

    fragColor = vec4(color, 1.0);
}