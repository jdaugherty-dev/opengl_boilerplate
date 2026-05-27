#version 460 core
layout(location = 0) in vec3 aPos;
uniform mat4  view;
uniform mat4  projection;
uniform float pointSize;
uniform vec3  origin;
out float vDist;
out float vHeight;   // world Z for height shading
void main() {
    gl_Position = projection * view * vec4(aPos, 1.0);
    gl_PointSize = pointSize;
    vDist   = length(aPos - origin);
    vHeight = aPos.z;
}
