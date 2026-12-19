#version 330 core

flat in vec3 vViewNormal;

out vec4 fragColor;

void main()
{
    const vec3 baseColor = vec3(0.25, 0.55, 0.95);

    // Camera-space light above and to the right of the viewer.
    const vec3 lightDirection = vec3(0.4, 0.6, 1.0);

    const float ambientStrength = 0.25;
    const float diffuseStrength = 0.75;

    // Rescale before normalization to avoid squaring
    // unnecessarily large normal components.
    vec3 magnitude = abs(vViewNormal);

    float largest = max(
        magnitude.x,
        max(magnitude.y, magnitude.z)
    );

    float diffuse = 0.0;

    if (largest > 0.0)
    {
        vec3 normal = normalize(vViewNormal / largest);

        diffuse = max(
            dot(normal, normalize(lightDirection)),
            0.0
        );
    }

    float intensity =
        ambientStrength + diffuseStrength * diffuse;

    vec3 color = baseColor * intensity;

    fragColor = vec4(color, 1.0);
}