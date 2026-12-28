// The picture choices on DirectX 11, by the emulator's own shaders, against their values worked out here.
// picture_dx11.exe core/rend/dx11/dx11_shaders.cpp core/rend/picture.h
#include <windows.h>
#include <d3d11.h>
#include <d3dcompiler.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

static std::string source(const char *file, const char *name)
{
	std::ifstream f(file, std::ios::binary);
	std::stringstream s;
	s << f.rdbuf();
	const std::string t = s.str();
	size_t a = t.find(std::string(name) + " = R\"(");
	if (a == std::string::npos) { printf("no %s in %s\n", name, file); exit(1); }
	a = t.find("R\"(", a) + 3;
	return t.substr(a, t.find(")\"", a) - a);
}
#define OK(x) do { const HRESULT hr_ = (x); if (FAILED(hr_)) { printf("line %d: %lx\n", __LINE__, (unsigned long)hr_); return 1; } } while (0)

static ID3DBlob *compile(const std::string& src, const char *profile, const D3D_SHADER_MACRO *macros)
{
	ID3DBlob *code = nullptr, *errors = nullptr;
	if (FAILED(D3DCompile(src.c_str(), src.size(), nullptr, macros, nullptr, "main", profile, 0, 0, &code, &errors))) {
		printf("%s: %s\n", profile, errors ? (const char *)errors->GetBufferPointer() : "?");
		exit(1);
	}
	return code;
}

// Mean of a over even dots and b over odd ones, over the part from x to x + w, by adding up
static double mean(double x, double w, double a, double b)
{
	double sum = 0;
	for (int i = 0; i < 256; i++)
		sum += ((long)std::floor(x + (i + .5) / 256 * w) & 1) == 0 ? a : b;
	return sum / 256;
}

int main(int argc, char **argv)
{
	const std::string vs = source(argv[1], "QuadVertexShader"), ps = source(argv[1], "QuadPixelShader"), filter = source(argv[2], "ShaderSource");
	ID3D11Device *dev = nullptr; ID3D11DeviceContext *ctx = nullptr;
	if (FAILED(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0, nullptr, 0, D3D11_SDK_VERSION, &dev, nullptr, &ctx)))
		OK(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, nullptr, 0, D3D11_SDK_VERSION, &dev, nullptr, &ctx));
	// one colour everywhere: what is measured is the choice, not the enlarging
	const int colour[3] = { 150, 120, 90 };
	std::vector<unsigned> dots(640 * 480, 0xff000000u | colour[2] << 16 | colour[1] << 8 | colour[0]);
	D3D11_TEXTURE2D_DESC td{ 640, 480, 1, 1, DXGI_FORMAT_R8G8B8A8_UNORM, { 1, 0 }, D3D11_USAGE_DEFAULT, D3D11_BIND_SHADER_RESOURCE, 0, 0 };
	D3D11_SUBRESOURCE_DATA init{ dots.data(), 640 * 4, 0 };
	ID3D11Texture2D *tex; ID3D11ShaderResourceView *view;
	OK(dev->CreateTexture2D(&td, &init, &tex)); OK(dev->CreateShaderResourceView(tex, nullptr, &view));
	D3D11_SAMPLER_DESC sd{}; sd.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR; sd.AddressU = sd.AddressV = sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP; sd.MaxLOD = D3D11_FLOAT32_MAX; sd.ComparisonFunc = D3D11_COMPARISON_NEVER;
	ID3D11SamplerState *sampler; OK(dev->CreateSamplerState(&sd, &sampler));
	const D3D_SHADER_MACRO vm[] = { { "ROTATE", "0" }, {} };
	ID3DBlob *vb = compile(vs, "vs_4_0", vm);
	ID3D11VertexShader *vshader; OK(dev->CreateVertexShader(vb->GetBufferPointer(), vb->GetBufferSize(), nullptr, &vshader));
	const D3D11_INPUT_ELEMENT_DESC il[] = { { "POSITION", 0, DXGI_FORMAT_R32G32_FLOAT, 0, 0, D3D11_INPUT_PER_VERTEX_DATA, 0 }, { "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT, 0, 8, D3D11_INPUT_PER_VERTEX_DATA, 0 } };
	ID3D11InputLayout *layout; OK(dev->CreateInputLayout(il, 2, vb->GetBufferPointer(), vb->GetBufferSize(), &layout));
	const float quad[] = { -1, -1, 0, 1, -1, 1, 0, 0, 1, -1, 1, 1, 1, 1, 1, 0 };
	D3D11_BUFFER_DESC bd{ sizeof(quad), D3D11_USAGE_DEFAULT, D3D11_BIND_VERTEX_BUFFER, 0, 0, 0 };
	D3D11_SUBRESOURCE_DATA qi{ quad, 0, 0 }; ID3D11Buffer *vertices; OK(dev->CreateBuffer(&bd, &qi, &vertices));
	const float white[] = { 1, 1, 1, 1 }; bd.ByteWidth = 16; bd.BindFlags = D3D11_BIND_CONSTANT_BUFFER; qi.pSysMem = white;
	ID3D11Buffer *constants; OK(dev->CreateBuffer(&bd, &qi, &constants));
	D3D11_RASTERIZER_DESC rd{}; rd.FillMode = D3D11_FILL_SOLID; rd.CullMode = D3D11_CULL_NONE; rd.DepthClipEnable = TRUE;
	ID3D11RasterizerState *raster; OK(dev->CreateRasterizerState(&rd, &raster));
	int bad = 0;
	const int sizes[][2] = { { 1280, 960 }, { 1000, 750 }, { 1920, 1440 }, { 640, 480 } };
	for (int picture = 0; picture < 5; picture++)
	{
		const std::string number = std::to_string(picture);
		const D3D_SHADER_MACRO pm[] = { { "PICTURE", number.c_str() }, { "vec2", "float2" }, { "vec3", "float3" }, {} };
		ID3DBlob *pb = compile(filter + ps, "ps_4_0", pm);
		ID3D11PixelShader *pshader; OK(dev->CreatePixelShader(pb->GetBufferPointer(), pb->GetBufferSize(), nullptr, &pshader));
		for (auto& size : sizes)
		{
			const int W = size[0], H = size[1];
			D3D11_TEXTURE2D_DESC od{ (UINT)W, (UINT)H, 1, 1, DXGI_FORMAT_R8G8B8A8_UNORM, { 1, 0 }, D3D11_USAGE_DEFAULT, D3D11_BIND_RENDER_TARGET, 0, 0 };
			ID3D11Texture2D *out, *copy; ID3D11RenderTargetView *target;
			OK(dev->CreateTexture2D(&od, nullptr, &out)); OK(dev->CreateRenderTargetView(out, nullptr, &target));
			od.Usage = D3D11_USAGE_STAGING; od.BindFlags = 0; od.CPUAccessFlags = D3D11_CPU_ACCESS_READ; OK(dev->CreateTexture2D(&od, nullptr, &copy));
			const D3D11_VIEWPORT vp{ 0, 0, (float)W, (float)H, 0, 1 }; const UINT stride = 16, offset = 0;
			ctx->RSSetViewports(1, &vp); ctx->RSSetState(raster); ctx->OMSetRenderTargets(1, &target, nullptr);
			ctx->IASetInputLayout(layout); ctx->IASetVertexBuffers(0, 1, &vertices, &stride, &offset); ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLESTRIP);
			ctx->VSSetShader(vshader, nullptr, 0); ctx->PSSetShader(pshader, nullptr, 0); ctx->PSSetConstantBuffers(0, 1, &constants);
			ctx->PSSetShaderResources(0, 1, &view); ctx->PSSetSamplers(0, 1, &sampler); ctx->Draw(4, 0); ctx->CopyResource(copy, out);
			D3D11_MAPPED_SUBRESOURCE m; OK(ctx->Map(copy, 0, D3D11_MAP_READ, 0, &m));
			std::vector<double> column(W), row(H);
			for (int x = 0; x < W; x++) column[x] = mean(x * 640. / W, 640. / W, .05, -.05);
			for (int y = 0; y < H; y++) row[y] = mean(y * 480. / H, 480. / H, 1.20, .74);
			double most = 0;
			for (int y = 0; y < H; y++)
				for (int x = 0; x < W; x++)
				{
					const double dx = (x + .5) / W * 2 - 1, dy = (y + .5) / H * 2 - 1;
					const unsigned char *p = (const unsigned char *)m.pData + y * m.RowPitch + x * 4;
					double f = picture == 2 || picture == 4 ? row[y] : 1;
					if (picture >= 3) f *= (1 - (.065 * (pow(dx, 4) + pow(dy, 4)) + .10 * dx * dx * dy * dy)) * (picture == 3 ? 1.02 : 1);
					for (int c = 0; c < 3; c++)
						most = std::fmax(most, std::fabs(std::fmin(255, colour[c] * f * (picture >= 3 ? c == 1 ? 1 - column[x] : 1 + column[x] : 1)) - p[c]));
				}
			ctx->Unmap(copy, 0);
			printf("choice %d, %d x %d: largest difference %.2f of 255\n", picture, W, H, most);
			if (most > 1.5) bad++;
			target->Release(); out->Release(); copy->Release();
		}
	}
	printf(bad ? "%d WRONG\n" : "all as they should be\n", bad);
	return bad != 0;
}
