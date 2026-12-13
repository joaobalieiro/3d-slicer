#version 330 core

flat in vec3 vColor;

out vec4 fragColor;

void main()
{
    // Spatial references use unlit, opaque colors.
    // Their appearance is independent of scene lighting.
    fragColor = vec4(vColor, 1.0);
}