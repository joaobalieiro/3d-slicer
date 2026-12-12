#version 330 core

layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;

uniform mat4 uModel;
uniform mat4 uMVP;

flat out vec3 vWorldNormal;

void main()
{
    // Valid for rigid model transformations and
    // positive uniform scaling.
    vWorldNormal = mat3(uModel) * aNormal;

    gl_Position = uMVP * vec4(aPosition, 1.0);
}