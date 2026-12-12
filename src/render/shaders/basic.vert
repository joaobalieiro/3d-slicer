#version 330 core

layout(location = 0) in vec3 aPosition;

void main()
{
    // Input positions are already expressed in clip-space coordinates.
    gl_Position = vec4(aPosition, 1.0;)
}