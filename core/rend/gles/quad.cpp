/*
	Copyright 2021 flyinghead

	This file is part of Flycast.

    Flycast is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 2 of the License, or
    (at your option) any later version.

    Flycast is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with Flycast.  If not, see <https://www.gnu.org/licenses/>.
*/
#include "quad.h"

static const char* VertexShader = R"(
in highp vec3 in_pos;
in highp vec2 in_uv;
out highp vec2 vtx_uv;

void main()
{
	vtx_uv = in_uv;
#if ROTATE == 1
	gl_Position = vec4(-in_pos.y, in_pos.x, in_pos.z, 1.0);
#else
	gl_Position = vec4(in_pos, 1.0);
#endif
}
)";

static const char* FragmentShader = R"(
in mediump vec2 vtx_uv;

uniform sampler2D tex;
uniform mediump vec4 tint;

void main()
{
	gl_FragColor = tint * texture(tex, vtx_uv);
}
)";

static const char* PictureShaderSource = R"(
in highp vec2 vtx_uv;

uniform sampler2D tex;
uniform mediump vec4 tint;

void main()
{
	vec4 color = tint * texture(tex, vtx_uv);
	color.rgb = pictureFilter(color.rgb, vtx_uv, fwidth(vtx_uv));
	gl_FragColor = color;
}
)";

const GlQuadDrawer::PictureShader& GlQuadDrawer::getPictureShader(bool rotate, int picture)
{
	PictureShader& ps = pictureShaders[rotate][picture];
	if (ps.program == 0)
	{
		OpenGlSource fragmentShader;
		fragmentShader.addConstant("PICTURE", picture)
				.addSource(PixelCompatShader)
				.addSource("precision highp float;\n")
				.addSource(picture::ShaderSource)
				.addSource(PictureShaderSource);
		OpenGlSource vertexShader;
		vertexShader.addConstant("ROTATE", (int)rotate)
				.addSource(VertexCompatShader)
				.addSource(VertexShader);
		ps.program = gl_CompileAndLink(vertexShader.generate().c_str(), fragmentShader.generate().c_str());
		glUniform1i(glGetUniformLocation(ps.program, "tex"), 0);	// texture 0
		ps.tint = glGetUniformLocation(ps.program, "tint");
	}
	return ps;
}

GlQuadDrawer::GlQuadDrawer()
{
	OpenGlSource fragmentShader;
	fragmentShader.addSource(PixelCompatShader)
			.addSource(FragmentShader);
	OpenGlSource vertexShader;
	vertexShader.addConstant("ROTATE", 0)
			.addSource(VertexCompatShader)
			.addSource(VertexShader);

	const std::string fragmentGlsl = fragmentShader.generate();
	shader = gl_CompileAndLink(vertexShader.generate().c_str(), fragmentGlsl.c_str());
	GLint tex = glGetUniformLocation(shader, "tex");
	glUniform1i(tex, 0);	// texture 0
	tintUniform = glGetUniformLocation(shader, "tint");

	vertexShader.setConstant("ROTATE", 1);
	rot90shader = gl_CompileAndLink(vertexShader.generate().c_str(), fragmentGlsl.c_str());
	tex = glGetUniformLocation(rot90shader, "tex");
	glUniform1i(tex, 0);	// texture 0
	rot90TintUniform = glGetUniformLocation(rot90shader, "tint");

	quadIndexBuffer = std::make_unique<GlBuffer>(GL_ELEMENT_ARRAY_BUFFER, GL_STATIC_DRAW);
	static const GLushort indices[] = { 0, 1, 2, 1, 3 };
	quadIndexBuffer->update(indices, sizeof(indices));

	quadBuffer = std::make_unique<GlBuffer>(GL_ARRAY_BUFFER, GL_STATIC_DRAW);
	{
		float vertices[4][5] = {
			{ -1.f,  1.f, 1.f, 0.f, 1.f },
			{ -1.f, -1.f, 1.f, 0.f, 0.f },
			{  1.f,  1.f, 1.f, 1.f, 1.f },
			{  1.f, -1.f, 1.f, 1.f, 0.f },
		};
		quadBuffer->update(vertices, sizeof(vertices));
	}
	quadBufferSwapY = std::make_unique<GlBuffer>(GL_ARRAY_BUFFER, GL_STATIC_DRAW);
	{
		float vertices[4][5] = {
			{ -1.f,  1.f, 1.f, 0.f, 0.f },
			{ -1.f, -1.f, 1.f, 0.f, 1.f },
			{  1.f,  1.f, 1.f, 1.f, 0.f },
			{  1.f, -1.f, 1.f, 1.f, 1.f },
		};
		quadBufferSwapY->update(vertices, sizeof(vertices));
	}
	quadBufferCustom = std::make_unique<GlBuffer>(GL_ARRAY_BUFFER);
	glCheck();
}

GlQuadDrawer::~GlQuadDrawer()
{
	quadIndexBuffer.reset();
	quadBuffer.reset();
	quadBufferSwapY.reset();
	quadBufferCustom.reset();

	quadVertexArray.term();
	quadVertexArraySwapY.term();
	quadVertexArrayCustom.term();

	glcache.DeleteProgram(shader);
	shader = 0;
	glcache.DeleteProgram(rot90shader);
	rot90shader = 0;
	for (auto& shaders : pictureShaders)
		for (PictureShader& ps : shaders)
			if (ps.program != 0)
				glcache.DeleteProgram(ps.program);
}

void GlQuadDrawer::draw(GLuint texId, bool rotate, bool swapY, const float *coords, const float *color, int picture)
{
	glcache.Disable(GL_SCISSOR_TEST);
	glcache.Disable(GL_DEPTH_TEST);
	glcache.Disable(GL_STENCIL_TEST);
	glcache.Disable(GL_CULL_FACE);

	GLuint program = rotate ? rot90shader : shader;
	GLint colorUniform = rotate ? rot90TintUniform : tintUniform;
	if (picture != 0)
	{
		const PictureShader& ps = getPictureShader(rotate, picture);
		program = ps.program;
		colorUniform = ps.tint;
	}
	glcache.UseProgram(program);

	glActiveTexture(GL_TEXTURE0);
	glcache.BindTexture(GL_TEXTURE_2D, texId);

	if (color == nullptr) {
		static constexpr float white[4] { 1.f, 1.f, 1.f, 1.f };
		color = white;
	}
	glUniform4fv(colorUniform, 1, color);

	if (coords == nullptr)
	{
		if (swapY)
			quadVertexArraySwapY.bind(quadBufferSwapY.get(), quadIndexBuffer.get());
		else
			quadVertexArray.bind(quadBuffer.get(), quadIndexBuffer.get());
	}
	else
	{
		quadBufferCustom->update(coords, sizeof(float) * 4 * 5);
		quadVertexArrayCustom.bind(quadBufferCustom.get(), quadIndexBuffer.get());
	}

	glDrawElements(GL_TRIANGLE_STRIP, 5, GL_UNSIGNED_SHORT, (GLvoid *)0);
	GlVertexArray::unbind();
	glCheck();
}
