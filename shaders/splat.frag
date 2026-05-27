#version 460 core
in float vDist;
in vec2  vScanDir;
out vec4 FragColor;

uniform float maxDist;
uniform float splatSigma;
uniform float splatBrightness;
uniform float splatAspect;   // >1 = wider along scan direction (reduces streak gaps)

void main() {
    vec2 coord = gl_PointCoord * 2.0 - 1.0;

    // Decompose coord into scan (along) and cross-scan (perp) components
    vec2 perp  = vec2(-vScanDir.y, vScanDir.x);
    float along = dot(coord, vScanDir);
    float cross_ = dot(coord, perp);

    // Anisotropic ellipse clip and Gaussian — wider in scan direction
    float r2 = (along * along) / (splatAspect * splatAspect) + cross_ * cross_;
    if (r2 > 1.0) discard;

    float alpha = splatBrightness * exp(-r2 * splatSigma);

    // Dim distant points slightly so nearby structure stands out
    alpha *= 1.0 - clamp(vDist / maxDist, 0.0, 1.0) * 0.5;

    FragColor = vec4(1.0, 1.0, 1.0, alpha);
}
