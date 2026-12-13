#version 330 core

flat in vec3 vWorldNormal;

out vec4 fragColor;

void main()
{
    const vec3 baseColor = vec3(0.25, 0.55, 0.95);

    // Direction from the surface toward the light source.
    const vec3 lightDirection =
        vec3(0.4, -0.6, 1.0);

    const float ambientStrength = 0.25;
    const float diffuseStrength = 0.75;

    vec3 normal = normalize(vWorldNormal);
    vec3 light = normalize(lightDirection);

    float diffuse = max(dot(normal, light), 0.0);

    float intensity =
        ambientStrength + diffuseStrength * diffuse;

    vec3 color = baseColor * intensity;

    fragColor = vec4(color, 1.0);
}