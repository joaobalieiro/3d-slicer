#version 330 core

layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aColor;

uniform mat4 uVP;

flat out vec3 vColor;

void main()
{
    // Reference positions are already expressed
    // in world coordinates and require no model transform.
    gl_Position = uVP * vec4(aPosition, 1.0);

    // Both endpoints of each reference line
    // contain the same RGB color.
    vColor = aColor;
}