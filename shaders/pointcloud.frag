#version 460 core
in float vDist;
in float vHeight;
out vec4 FragColor;

uniform float maxDist;
uniform float heightMin;   // world Z considered "floor"  (dark)
uniform float heightMax;   // world Z considered "ceiling" (bright)

void main() {
    // Circular point
    vec2 coord = gl_PointCoord * 2.0 - 1.0;
    if (dot(coord, coord) > 1.0) discard;

    // Distance-based hue: blue (near) → green → red (far)
    float t = clamp(vDist / maxDist, 0.0, 1.0);
    vec3 color = mix(mix(vec3(0.0, 0.0, 1.0), vec3(0.0, 1.0, 0.0), t * 2.0),
                     mix(vec3(0.0, 1.0, 0.0), vec3(1.0, 0.0, 0.0), t * 2.0 - 1.0),
                     step(0.5, t));

    // Height-based brightness — Lambert-like depth cue without normals.
    // Points near the floor are dark; points near the ceiling are full brightness.
    float h = clamp((vHeight - heightMin) / max(heightMax - heightMin, 0.001), 0.0, 1.0);
    float brightness = 0.3 + 0.7 * h;

    FragColor = vec4(color * brightness, 1.0);
}
