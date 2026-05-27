#version 460 core
layout(location = 0) in vec3 aPos;
uniform mat4  view;
uniform mat4  projection;
uniform float splatSize;
uniform vec3  origin;
uniform int   splatDecimate;

out float vDist;
out vec2  vScanDir;   // normalised screen-space scan tangent

void main() {
    if (splatDecimate > 1 && (gl_VertexID % splatDecimate) != 0) {
        gl_Position  = vec4(0.0, 0.0, 2.0, 1.0);
        gl_PointSize = 0.0;
        vDist        = 0.0;
        vScanDir     = vec2(1.0, 0.0);
        return;
    }

    gl_Position  = projection * view * vec4(aPos, 1.0);
    gl_PointSize = splatSize;
    vDist        = length(aPos - origin);

    // The slow motor rotates around Z.  The scan tangent for this point is
    // perpendicular to the outward XY direction (i.e. the azimuthal direction).
    vec2 outward_xy = aPos.xy;
    float len = length(outward_xy);
    vec2 tangent_world = (len > 0.001)
        ? vec2(-outward_xy.y, outward_xy.x) / len
        : vec2(1.0, 0.0);

    // Project a short step along the tangent into screen space.
    vec4 p0 = gl_Position;
    vec4 p1 = projection * view * vec4(aPos + vec3(tangent_world, 0.0) * 0.05, 1.0);
    vec2 d  = (p1.xy / p1.w) - (p0.xy / p0.w);
    vScanDir = (length(d) > 0.0001) ? normalize(d) : vec2(1.0, 0.0);
}
