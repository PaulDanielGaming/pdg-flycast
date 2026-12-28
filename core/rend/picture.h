// The five picture choices: what is done to the finished picture as it is drawn to the window
#pragma once
#include "cfg/option.h"

namespace picture
{
enum { Sharp, Smooth, SmoothLines, Crt, CrtLines, Count };

static inline int current() {
	const int p = config::PictureFilter;
	return p >= 0 && p < Count ? p : (int)Smooth;
}
static inline bool linear() {
	return current() != Sharp;
}
static inline bool needsShader() {
	return current() >= SmoothLines;
}

// For GLSL and HLSL alike: vec2 and vec3 are defined as float2 and float3 for HLSL. PICTURE is one of the choices above.
// Positions are in dots of the console's 640 x 480 picture, from 0 at the top left. A dot of the window covers "width" of them:
// lines and mask are averaged over that part, worked out exactly, so they do not beat against the window's dots.
static const char * const ShaderSource = R"(
float pictureWave(float x)
{
	return 1.0 - abs(x - 2.0 * floor(x * 0.5) - 1.0);
}

float pictureSide(float x, float width)
{
	return (pictureWave(x + width * 0.5) - pictureWave(x - width * 0.5)) / width;
}

vec3 pictureFilter(vec3 color, vec2 uv, vec2 uvWidth)
{
	vec2 dots = uv * vec2(640.0, 480.0);
	vec2 width = uvWidth * vec2(640.0, 480.0);
#if PICTURE == 2 || PICTURE == 4
	color *= 0.97 + 0.23 * pictureSide(dots.y, width.y);
#endif
#if PICTURE == 3 || PICTURE == 4
	float mask = 0.05 * pictureSide(dots.x, width.x);
	vec2 d = uv * 2.0 - vec2(1.0, 1.0);
	d *= d;
	float level = 1.0 - (0.065 * (d.x * d.x + d.y * d.y) + 0.10 * d.x * d.y);
#if PICTURE == 3
	level *= 1.02;
#endif
	color *= level * vec3(1.0 + mask, 1.0 - mask, 1.0 + mask);
#endif
	return min(color, vec3(1.0, 1.0, 1.0));
}
)";
}
