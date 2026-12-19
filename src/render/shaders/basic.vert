#version 330 core

layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;

uniform mat3 uNormalMatrix;
uniform mat4 uMVP;

flat out vec3 vViewNormal;

void main()
{
    // Apply the inverse-transpose normal transformation
    // independently of the position transformation.
    vViewNormal = uNormalMatrix * aNormal;

    // Object pose, camera view and perspective projection.
    gl_Position = uMVP * vec4(aPosition, 1.0);
}