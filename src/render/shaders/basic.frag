#version 330 core

flat in vec3 vViewNormal;
in float vSide;

// Selection changes the material color without
// rebuilding the original vertex attributes.
uniform bool uSelected;
uniform bool uSupport;
uniform samplerBuffer uFaceNormals;
uniform bool uRgbNormals;
uniform mat3 uNormalMatrix;
uniform bool uInvalid;

out vec4 fragColor;

void main()
{
    if (vSide > 0.0)
        discard;

    const vec3 defaultColor = vec3(0.25, 0.55, 0.95);
    const vec3 selectedColor = vec3(1.0, 0.62, 0.12);

    vec3 baseColor =
        uSelected ? selectedColor : defaultColor;

    // Manual supports use an independent orange material.
    if (uSupport)
    {
        baseColor = uSelected
            ? vec3(1.0, 0.55, 0.12)
            : vec3(1.0, 0.32, 0.035);
    }

    // Camera-space light above and to the right of the viewer.
    const vec3 lightDirection = vec3(0.4, 0.6, 1.0);

    const float ambientStrength = 0.25;
    const float diffuseStrength = 0.75;

    // An indexed position can belong to several flat-shaded faces.
    // The primitive counter is local to this draw's normal buffer.
    vec3 viewNormal = vViewNormal;
    if (!uSupport)
    {
        vec3 localNormal;
        if (uRgbNormals)
            localNormal = texelFetch(uFaceNormals, gl_PrimitiveID).xyz;
        else
        {
            int start = 3 * gl_PrimitiveID;
            localNormal = vec3(texelFetch(uFaceNormals, start).r,
                               texelFetch(uFaceNormals, start + 1).r,
                               texelFetch(uFaceNormals, start + 2).r);
        }
        viewNormal = uNormalMatrix * localNormal;
    }

    // Rescale before normalization to avoid squaring large components.
    vec3 magnitude = abs(viewNormal);

    float largest = max(
        magnitude.x,
        max(magnitude.y, magnitude.z)
    );

    float diffuse = 0.0;

    if (largest > 0.0)
    {
        vec3 normal = normalize(viewNormal / largest);

        if (!gl_FrontFacing)
        {
            normal = -normal;
        }

        diffuse = max(
            dot(normal, normalize(lightDirection)),
            0.0
        );
    }

    float intensity =
        ambientStrength + diffuseStrength * diffuse;

    // Invalid interactive previews remain visible
    // even on poorly illuminated surfaces.
    vec3 color = uInvalid
        ? vec3(1.0, 0.05, 0.035) * (0.55 + 0.45 * intensity)
        : baseColor * intensity;

    fragColor = vec4(color, 1.0);
}