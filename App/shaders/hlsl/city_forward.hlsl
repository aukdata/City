//-----------------------------------------------
//
//	This file is part of the Siv3D Engine.
//
//	Copyright (c) 2008-2025 Ryo Suzuki
//	Copyright (c) 2016-2025 OpenSiv3D Project
//
//	Licensed under the MIT License.
//
//-----------------------------------------------

//
//	Textures
//
Texture2D		g_texture0 : register(t0);
SamplerState	g_sampler0 : register(s0);

namespace s3d
{
	//
	//	VS Input
	//
	struct VSInput
	{
		float4 position : POSITION;
		float3 normal : NORMAL;
		float2 uv : TEXCOORD0;
	};

	//
	//	VS Output / PS Input
	//
	struct PSInput
	{
		float4 position : SV_POSITION;
		float3 worldPosition : TEXCOORD0;
		float2 uv : TEXCOORD1;
		float3 normal : TEXCOORD2;
	};
}

//
//	Constant Buffer
//
cbuffer VSPerView : register(b1)
{
	row_major float4x4 g_worldToProjected;
}

cbuffer VSPerObject : register(b2)
{
	row_major float4x4 g_localToWorld;
}

cbuffer VSPerMaterial : register(b3)
{
	float4 g_uvTransform;
}

cbuffer PSPerFrame : register(b0)
{
	float3 g_globalAmbientColor;
	float3 g_sunColor;
	float3 g_sunDirection;
}

cbuffer PSPerView : register(b1)
{
	float3 g_eyePosition;
}

cbuffer PSPerMaterial : register(b3)
{
	float3 g_ambientColor;
	uint   g_hasTexture;
	float4 g_diffuseColor;
	float3 g_specularColor;
	float  g_shininess;
	float3 g_emissionColor;
}

//
//	Functions
//
s3d::PSInput VS(s3d::VSInput input)
{
	s3d::PSInput result;

	const float4 worldPosition = mul(input.position, g_localToWorld);

	result.position			= mul(worldPosition, g_worldToProjected);
	result.worldPosition	= worldPosition.xyz;
	result.uv				= (input.uv * g_uvTransform.xy + g_uvTransform.zw);
	result.normal			= mul(input.normal, (float3x3)g_localToWorld);
	return result;
}

float4 GetDiffuseColor(float2 uv)
{
	float4 diffuseColor = g_diffuseColor;

	if (g_hasTexture)
	{
		diffuseColor *= g_texture0.Sample(g_sampler0, uv);
	}

	return diffuseColor;
}

float3 CalculateDiffuseReflection(float3 n, float3 l, float3 lightColor, float3 diffuseColor, float3 ambientColor)
{
	const float3 directColor = lightColor * saturate(dot(n, l));
	return ((ambientColor + directColor) * diffuseColor);
}

float3 CalculateSpecularReflection(float3 n, float3 h, float shininess, float nl, float3 lightColor, float3 specularColor)
{
	const float highlight = pow(saturate(dot(n, h)), shininess) * float(0.0 < nl);
	return (lightColor * specularColor * highlight);
}

// City lighting extensions: manual PCF with Reverse Z and continuous terrain variation.
Texture2D g_shadowMap : register(t1);
Texture2D g_coastalSand : register(t2);
Texture2D g_landUseOrCover : register(t5);
Texture2D g_dynamicShadowMap : register(t3);
SamplerState g_shadowSampler : register(s1);
cbuffer CityParameters : register(b4)
{
	row_major float4x4 g_worldToShadow;
	float4 g_shadowParameters;
	float4 g_fogColorDensity;
	float4 g_dynamicShadow;
	float4 g_altitudeBands;
	float4 g_terrainVariation;
	float4 g_cover; // height reference in XZY order and map extent in metres
	float4 g_night; // local grid origin (XZ), lamp brightness, evening occupancy
	float4 g_atmosphere; // sun angle, daylight, cloud cover, drift
}

float Depth_PS(s3d::PSInput input) : SV_TARGET
{
	return input.position.z;
}

float shadowVisibility(float3 position, float3 normal)
{
	if (g_shadowParameters.w <= 0) return 1;
	float4 projected = mul(float4(position, 1), g_worldToShadow);
	float3 ndc = projected.xyz / projected.w;
	float2 uv = ndc.xy * float2(0.5, -0.5) + 0.5;
	if (any(uv < 0.002) || any(uv > 0.998) || ndc.z < 0 || ndc.z > 1)
		return 1;
	float bias = g_shadowParameters.z * (1 + 3 * (1 - saturate(dot(normal, g_sunDirection))));
	float lit = 0;
	[unroll] for (int y = -1; y <= 1; ++y)
	[unroll] for (int x = -1; x <= 1; ++x)
	{
		float depth = g_shadowMap.SampleLevel(g_shadowSampler, uv + float2(x, y) * g_shadowParameters.xy, 0).r;
		if (g_dynamicShadow.x > 0.5)
		{
			depth = max(depth, g_dynamicShadowMap.SampleLevel(g_shadowSampler, uv + float2(x, y) * g_shadowParameters.xy, 0).r);
		}
		lit += (ndc.z + bias >= depth) ? 1 : 0;
	}
	float border = saturate(min(min(uv.x, uv.y), min(1 - uv.x, 1 - uv.y)) * 24);
	return lerp(1, lit / 9, g_shadowParameters.w * border);
}

// One row of six lights per 8 m tile. The two height bytes distinguish lamps
// mounted on the viaduct, platform and street even at the same XZ coordinate.
Texture2D g_lamps : register(t6);
float3 nearbyLamps(float3 p, float3 normal)
{
	float2 local=p.xz-g_night.xy;
	float2 tile=floor(local/8);
	if (any(tile<0) || any(tile>=128)) return 0;
	float2 center=(tile+.5)*8-local;
	float3 light=0;
	[loop] for (int i=0; i<6; ++i)
	{
		float4 record=round(g_lamps.Load(int3(tile.x*6+i,tile.y,0))*255);
		float kind=floor(record.w/64);
		if (kind<.5) break;
		float height=((record.w-64*kind)*256+record.z-256)*.25;
		float2 horizontal=center+(record.xy-128)/6;
		float3 ray=float3(horizontal.x,height-p.y,horizontal.y);
		float d2=dot(ray,ray);
		float radius=kind==3 ? 15 : (kind==2 ? 12 : 8);
		float down=smoothstep(-.1,.65,ray.y)*(1-smoothstep(radius*.64,radius,ray.y));
		float facing=saturate(dot(normal,ray)*rsqrt(max(.01,d2)));
		float edge=saturate(1-d2/(radius*radius));
		float3 tint=kind==1 ? float3(1,.9,.72) : (kind==2 ? float3(.88,.94,1) : float3(1,.72,.41));
		float power=kind==3 ? 136 : (kind==2 ? 24 : 16);
		light+=tint*(down*(.12+.88*facing)*edge*edge*power/(4+d2));
		// The lenses on utility poles are batched with ordinary street furniture.
		if (kind>1) light+=tint*(1-smoothstep(.05,.135,d2))*2.2;
	}
	return light*(1-smoothstep(450,508,max(abs(local.x-512),abs(local.y-512))));
}

// Project dipped headlamps onto actual surfaces. Heights follow the nose and
// pitch of each vehicle, so a street beneath a bridge does not light its deck.
Texture2D g_headlights : register(t7);
float3 headlightSpill(float3 p,float3 normal)
{
	float2 local=p.xz-(g_night.xy+256);
	float2 tile=floor(local/8);
	if (any(tile<0) || any(tile>=64)) return 0;
	float2 center=local-(tile+.5)*8;
	float power=0;
	[loop] for (int i=0;i<4;++i)
	{
		int3 uv=int3(tile.x*8+i*2,tile.y,0);
		float4 record=round(g_headlights.Load(uv+int3(1,0,0))*255);
		if (record.w<1) break;
		float2 aim=(record.xy-128)/127;
		float4 source=round(g_headlights.Load(uv)*255);
		float2 delta=center-(source.xy-128)/6;
		float forward=dot(delta,aim);
		float across=abs(dot(delta,float2(-aim.y,aim.x)));
		float drop=(source.z+source.w*256-1024)/16-p.y+forward*(record.z-128)/256;
		float beam=smoothstep(.0,1.3,forward)*(1-smoothstep(4,14,forward));
		beam*=smoothstep(-.18,.52,drop)*(1-smoothstep(1.1,2.1,drop));
		float spread=.67+forward*.21;
		float cone=1-smoothstep(.22*spread,max(.001,spread),abs(across-.64));
		float facing=saturate(normal.y-dot(normal.xz,aim));
		power+=beam*cone*facing;
	}
	return float3(.93,.93,.85)*power*(1-smoothstep(216,252,max(abs(local.x-256),abs(local.y-256))));
}

// 上空から見た高さの差を、近接する壁の陰と、通りの向かいの建物による減光に分ける。
// 地面では全周、壁では法線が向く側を見る。標高差の小さな坂や舗装の段差は遮蔽物としない。
float skyObstruction(float3 world, float3 normal)
{
	float2 delta=world.xz-g_cover.xy;
	float fade=1-smoothstep(g_cover.w*.36,g_cover.w*.485,max(abs(delta.x),abs(delta.y)));
	fade*=1-smoothstep(380.,550.,distance(world,g_eyePosition));
	if (fade<=0) return 0;
	float2 scale=float2(1,-1)/g_cover.w;
	float2 uv=.5+(delta+normal.xz*.35)*scale;
	float depth=.5+(world.y-g_cover.z)/1024.;
	float blocked=0;
	static const float2 directions[8]={
		float2(.966,.259),float2(.5,.866),float2(-.259,.966),float2(-.866,.5),
		float2(-.966,-.259),float2(-.5,-.866),float2(.259,-.966),float2(.866,-.5)};
	[unroll] for (int i=0; i<8; ++i)
	{
		float2 dir=directions[i];
		float weight=lerp(1.,2.6*max(0,dot(dir,normal.xz)),saturate(1-normal.y));
		float r=(i%2==0 ? .54 : 1.55);
		float h=(g_landUseOrCover.SampleLevel(g_sampler0,uv+dir*scale*r,0).r-depth)*1024.;
		float nearWall=saturate((h-.14-.24*r)/r);
		float farHeight=(g_landUseOrCover.SampleLevel(g_sampler0,uv+dir*scale*5.2,0).r-depth)*1024.;
		float opposite=saturate((farHeight-1.5)/7.);
		blocked+=weight*(nearWall*.64+opposite*.36);
	}
	return saturate(blocked*.125)*fade;
}

float4 shadeSurface(s3d::PSInput input, float4 albedo, bool useCover)
{
	float3 normal = normalize(input.normal);
	float visibility = shadowVisibility(input.worldPosition, normal);
	float3 sunlight = g_sunColor * visibility;
	float3 ambient = g_globalAmbientColor * lerp(float3(0.58, 0.54, 0.48), float3(0.88, 0.95, 1.06), saturate(normal.y * 0.5 + 0.5));
	[branch] if (useCover && g_cover.w>0)
	{
		float shelter=skyObstruction(input.worldPosition,normal);
		ambient*=1.-float3(.62,.65,.69)*shelter;
		sunlight*=1.-.11*shelter;
	}
	float3 diffuse = CalculateDiffuseReflection(normal, g_sunDirection, sunlight, albedo.rgb, ambient);
	float3 view = normalize(g_eyePosition - input.worldPosition);
	float3 halfVector = normalize(view + g_sunDirection);
	float3 specular = CalculateSpecularReflection(normal, halfVector, max(8, g_shininess), dot(normal, g_sunDirection), sunlight, g_specularColor * 0.35);
	float3 color = diffuse + specular + g_emissionColor;
	[branch] if (g_night.z>0) color+=albedo.rgb*g_night.z*(nearbyLamps(input.worldPosition,normal)+headlightSpill(input.worldPosition,normal));
	float transmittance = exp(-g_fogColorDensity.w * distance(g_eyePosition, input.worldPosition));
	return float4(lerp(g_fogColorDensity.rgb, color, transmittance), albedo.a);
}

float4 shadeCity(s3d::PSInput input, float4 albedo)
{
	return shadeSurface(input,albedo,true);
}

float4 Shading_PS(s3d::PSInput input) : SV_TARGET
{
	return shadeCity(input, GetDiffuseColor(input.uv));
}

// Backlit station names and shop signs retain the texture's actual lettering.
float4 Illuminated_PS(s3d::PSInput input) : SV_TARGET
{
	float4 albedo=GetDiffuseColor(input.uv);
	float4 color=shadeCity(input,albedo);
	float3 glow=g_hasTexture ? albedo.rgb*(.11+.62*g_night.w)
		: (albedo.r>.55 ? float3(1.5,1.4,1.11) : float3(.30,.22,.135)*(.42+.58*g_night.w));
	color.rgb+=glow*g_night.z*exp(-g_fogColorDensity.w*distance(g_eyePosition,input.worldPosition));
	return color;
}

// 高架下の店内。頂点の色と照明種別でまとめて描く。店内光は店先の街灯と独立させる。
float4 Interior_PS(s3d::PSInput input) : SV_TARGET
{
	float2 surface=floor(input.uv);
	float2 local=(frac(input.uv)-float2(.5,.125))*float2(1./.38,4.);
	float kind=floor(surface.y/256.);
	float3 paint=float3(floor(surface.x/64.),fmod(surface.x,64.),fmod(surface.y,256.))/float3(63.,63.,255.);
	float3 lamp=fmod(kind,2.)<.5 ? float3(1.,.74,.46) : float3(.92,.99,1.);
	float downlight=.59+.29*input.normal.y+.11*input.normal.x;
	float occlusion=(1.-.64*smoothstep(.74,1.,abs(local.x)))*(.49+.51*smoothstep(.16,.78,local.y));
	float pool=.68+.28*sin(local.y*.96)+.17*cos(local.x*16.)*smoothstep(.3,1.6,local.y);
	downlight*=pool*occlusion;
	float energy=lerp(1.05,.64+.23*g_night.w,g_night.z);
	float3 light=pow(saturate(paint),2.2)*lamp*downlight*energy;
	if (kind>=2.) { light=paint*lamp*1.48; }
	float visibility=exp(-g_fogColorDensity.w*distance(input.worldPosition,g_eyePosition));
	return float4(lerp(g_fogColorDensity.rgb,light,visibility),1);
}

// ショーウィンドウは一枚ガラス。店内を透かし、斜めから見るほど向かいの街と空を映す。
float4 Showcase_PS(s3d::PSInput input) : SV_TARGET
{
	float3 view=normalize(g_eyePosition-input.worldPosition);
	float3 n=normalize(input.normal);
	float facing=abs(dot(view,n));
	float3 reflected=reflect(-view,n);
	float sky=smoothstep(-.26,.36,reflected.y);
	float3 daylight=lerp(float3(.067,.104,.13),float3(.45,.57,.69),sky);
	float3 reflection=lerp(daylight,float3(.028,.038,.049),g_night.z);
	float gloss=pow(1.-saturate(facing),3.);
	float opacity=lerp(.23,.10,g_night.z)+.39*gloss;
	return float4(reflection,opacity);
}

float hash21(float2 p)
{
	// Keep fine foliage and paving noise stable even 60 km from the origin.
	// A float sine of the unbounded grid coordinate loses neighbouring cells.
	uint2 cell = asuint((int2)floor(p));
	uint n = (cell.x * 0x9e3779b9u) ^ (cell.y * 0x85ebca6bu);
	n ^= n >> 16;
	n *= 0x7feb352du;
	n ^= n >> 15;
	n *= 0x846ca68bu;
	n ^= n >> 16;
	return float(n >> 8) * (1.0 / 16777216.0);
}
float valueNoise(float2 p)
{
	float2 i = floor(p), f = frac(p);
	f = f * f * (3 - 2 * f);
	return lerp(lerp(hash21(i), hash21(i + float2(1, 0)), f.x), lerp(hash21(i + float2(0, 1)), hash21(i + 1), f.x), f.y);
}

// 海面の反射は日の出・日没にも追従する。沖の海と波のある近景で同じ空を使う。
float3 waterSky(float3 direction, float3 horizon, float4 weather)
{
	float height = sin(weather.x);
	float3 sun = normalize(float3(cos(weather.x), height * .72, .45));
	float3 top = lerp(float3(.001,.003,.009), float3(.12,.28,.43), weather.y);
	float3 sky = lerp(.72 * horizon, top, saturate(direction.y * 1.45));
	float toward = saturate(dot(sun,direction));
	float reflection = smoothstep(-.05,.045,height) * (1. - weather.z);
	float3 sunTint = lerp(float3(1.,.38,.12), float3(1.,.94,.81), weather.y);
	return sky + sunTint * reflection * (.16 * pow(toward, 24.) + .82 * pow(toward, 660.));
}

// 地表の描画範囲より外の海面と、遠景の山に使う霞は水平線で同じ色に収束する。
float4 Sky_PS(s3d::PSInput input) : SV_TARGET
{
	float3 ray = normalize(input.worldPosition - g_eyePosition);
	float3 horizon = g_fogColorDensity.rgb;
	[branch] if (ray.y <= 0)
	{
		float range = max(g_eyePosition.y, 1.) / max(1e-6, -ray.y);
		// 詳細な海面を描かない距離では波を平均し、深い海として扱う。
		float fresnel = .025 + .975 * pow(saturate(1. + ray.y), 5.);
		float3 reflection = waterSky(float3(ray.x, -ray.y, ray.z), horizon, g_atmosphere);
		float3 ocean = float3(.025,.12,.15) * (g_globalAmbientColor + .60 * g_sunColor);
		ocean = lerp(ocean, reflection, .03 + .80 * fresnel);
		return float4(lerp(horizon, ocean, exp(-g_fogColorDensity.w * range)), 1.);
	}

	float angle = g_atmosphere.x, day = g_atmosphere.y, cover = g_atmosphere.z;
	float height = sin(angle);
	float3 sun = normalize(float3(cos(angle), height * .72, .45));
	float alignSun = saturate(dot(sun, ray));
	float light = smoothstep(-.24, .08, height);
	float sunset = light * (1. - smoothstep(.01, .42, height)) * (1. - cover);
	float3 zenith = lerp(float3(.0009,.0014,.005), float3(.065,.11,.25), light);
	zenith = lerp(zenith, lerp(float3(.052,.214,.515), float3(.24,.30,.37), cover), day);
	float3 sky = lerp(horizon, zenith, 1. - exp(-4.6 * ray.y));
	float glow = pow(alignSun, 9.);
	float3 warm = float3(1., .36, .095);
	sky += smoothstep(0.,.044,ray.y) * warm * sunset * glow * (.31 + .54 * pow(alignSun, 110.));
	sky += smoothstep(0.,.044,ray.y) * float3(.55,.52,.46) * day * (1. - cover) * pow(alignSun, 35.);
	sky += lerp(1., warm, sunset) * (1. - cover) * 2. * smoothstep(.999978,.999994,alignSun);

	// 視線と雲底の交点に雲を置く。遠くは薄く圧縮し、近くは風とともにゆっくり流す。
	float2 p = (g_eyePosition.xz + ray.xz * max(650., 3000. - g_eyePosition.y) / max(.026, ray.y)) / 2150.;
	p += float2(1., .32) * g_atmosphere.w;
	float2x2 octave = float2x2(1.68, 1.24, -1.24, 1.68);
	float n = .54 * valueNoise(p);
	p = mul(octave, p);
	n += .26 * valueNoise(p);
	p = mul(octave, p);
	n += .13 * valueNoise(p) + .07 * valueNoise(mul(octave, p));
	float cloud = smoothstep(.52, .75, n + .38 * cover) * smoothstep(.018, .14, ray.y);
	float3 mist = lerp(horizon, float3(.95,.97,.99) * day + warm * sunset * (.46 + 1.45 * glow), .64);
	float3 cloudColor = lerp(mist, horizon * .71, smoothstep(.60, .88, n + .14 * cover));
	[branch] if (light < 1.)
	{
		// 球を平面に射影し、カメラが回っても星の方位を保つ。
		float2 grid = ray.xz / (ray.y + 1.) * 360.;
		float star = smoothstep(.986, 1., hash21(grid)) * (1. - smoothstep(.035, .20, length(frac(grid) - .5)));
		sky += star * .23 * (1. - light) * smoothstep(.03, .26, ray.y);
	}
	return float4(lerp(sky, cloudColor, cloud), 1.);
}

// 紅葉: g_terrainVariation.y（0〜1）が季節の進み。樹冠ごとに常緑・黄・橙・赤・褐色を割り当て、
// 山腹が緑の地に黄や橙の斑になる晩秋の見え方にする。
float3 autumnLeaves(float3 color, float3 world)
{
	float season=g_terrainVariation.y;
	if (season<=0) return color;
	float crown=hash21(floor(world.xz/5.5));
	float stand=valueNoise(world.xz/90+7.1);
	// 常緑（杉・松・照葉樹）の割合は林ごとに変える。
	float turning=smoothstep(.30,.62,crown*.55+stand*.45+(season-.5)*.25);
	float hue=hash21(floor(world.xz/5.5)+19.7);
	float3 tint=hue<.38 ? float3(.62,.48,.10) : hue<.66 ? float3(.66,.30,.07) : hue<.84 ? float3(.52,.12,.06) : float3(.36,.24,.10);
	float brightness=dot(color,float3(.2126,.7152,.0722))/.12;
	return lerp(color,tint*.22*clamp(brightness,.6,1.4),turning*season);
}
// Unmanaged Japanese land is not lawn: summer weeds, dry grass, bare earth and dark scrub form a mottled cover.
// Town lots and gardens shift the same mosaic drier or greener, so 16 m material cells do not show as tiles.
// Fine octaves fade out where a texel covers them, so distant land stays calm instead of shimmering.
float3 groundCover(float2 p, float cover, float steepness, float footprint)
{
	float dryness = cover > .625 ? 0 : (cover > .375 ? .08 : -.12);
	float fineWeight = 1 - smoothstep(1.5, 6, footprint);
	// Soil moisture follows broad, irregular bands. Break up the alignment of the finer patches.
	float2 q = float2(.8 * p.x - .6 * p.y, .6 * p.x + .8 * p.y);
	float2 drift = float2(valueNoise(q / 330), valueNoise(q / 490 + 7.2)) - .5;
	float large = valueNoise(p / 185 + drift * 1.7), mid = valueNoise(q / 62 + drift * 2.5 + 17.3);
	float fine = lerp(.5, valueNoise(p / 11 + 41.7) * .7 + valueNoise(p / 3.7 + 7.1) * .3, fineWeight);
	float patches = valueNoise(p / 23 + drift * 2 + 91.3);
	float3 weeds = float3(.062, .100, .024), olive = float3(.092, .104, .038);
	float3 straw = float3(.150, .130, .060), scrub = float3(.038, .060, .020), earth = float3(.140, .112, .072);
	float3 result = lerp(weeds, olive, smoothstep(.25, .75, large * .5 + mid * .3 + fine * .2 + dryness));
	result = lerp(result, straw, smoothstep(.62, .86, mid * .6 + fine * .4 + dryness) * .6);
	result = lerp(result, scrub, smoothstep(.36, .16, mid * .65 + fine * .35 + dryness) * .5);
	result = lerp(result, earth, smoothstep(.60, .85, patches) * saturate(dryness * 8) * .5);
	result = lerp(result, scrub, saturate(steepness * 4) * .5);
	return lerp(result, float3(.060, .102, .026), saturate(-dryness * 4) * .45);
}

// Town ground: UV carries the paved and tended-green share interpolated between 16 m cells.
// A noisy threshold turns the smooth shares into irregular paved yards and weedy patches instead of a cell staircase.
float3 townGround(float2 ground, float2 shares, float steepness, float footprint, float grain)
{
	float edge = valueNoise(ground / 5.3 + 7.7) * .6 + valueNoise(ground / 17 + 2.1) * .4 - .5;
	float paved = smoothstep(.46, .62, shares.x + edge * .55);
	float tended = smoothstep(.30, .50, shares.y + edge * .45);
	float3 green = lerp(groundCover(ground, .5, steepness, footprint), groundCover(ground, .25, steepness, footprint), tended);
	green *= lerp(1, clamp(grain, .55, 1.5), .7);
	float slab = valueNoise(ground / 1.8 + 3.3) * .5 + valueNoise(ground / 7 + 9.1) * .5;
	float rough = lerp(valueNoise(ground * 3.7), .5, smoothstep(.20, 1., footprint));
	float3 paving = lerp(float3(.080,.079,.074),float3(.143,.138,.132),slab)
		* (.83+.34*rough) * lerp(1.,clamp(grain,.68,1.32),.34);
	return lerp(green, paving, paved);
}

// 遠景の農地にも同じ水分・生育のむらを残す。
float cropVariation(float2 world)
{
	float2 p = world * .075;
	float broad = sin(p.x + sin(p.y*.63)) * cos(p.y + sin(p.x*.42));
	float patchy = valueNoise(world/11)*.6 + valueNoise(world/4.3)*.4;
	return (.93 + .09*broad) * (.86 + .26*patchy);
}

float4 Terrain_PS(s3d::PSInput input) : SV_TARGET
{
	float cover = g_diffuseColor.a;
	float2 ground = input.worldPosition.xz;
	float footprint = length(fwidth(ground));
	float steepness = 1 - saturate(normalize(input.normal).y);
	float2 shares = input.uv;
	float forest = cover > .625 && cover < .875 ? saturate(input.uv.x) : 0;
	if (cover < .125 || (cover > .625 && cover < .875))
	{
		// Same rotated 8 m tiling as TerrainSurfaceGeometry::terrainUvAt.
		float2 tile = ground / 8;
		input.uv = float2(.97237 * tile.x - .23345 * tile.y, .23345 * tile.x + .97237 * tile.y);
	}
	float4 albedo = GetDiffuseColor(input.uv);
	albedo.a = 1;
	if (g_hasTexture)
	{
		float2 rotatedUv = float2(-input.uv.y, input.uv.x) * 0.173 + float2(0.31, 0.67);
		float3 broad = g_texture0.Sample(g_sampler0, rotatedUv).rgb;
		// Mixing two scales breaks the repeating grass tile in aerial views.
		albedo.rgb = lerp(albedo.rgb, g_diffuseColor.rgb * broad, .42);
	}
	if (cover < .875)
	{
		// The photograph supplies blade-scale relief only; colour comes from the cover mosaic.
		float detail = dot(albedo.rgb / max(g_diffuseColor.rgb, .01), float3(.3, .6, .1)) / .17;
		detail = lerp(detail, 1, smoothstep(.75, 4.5, footprint));
		albedo.rgb = cover < .125 ? townGround(ground, shares, steepness, footprint, detail)
			: groundCover(ground, cover, steepness, footprint) * lerp(1, clamp(detail, .55, 1.5), .7);
		// Forest floor and, from afar, the closed canopy: all LODs share the same cover, so forests
		// stay in place when individual trees stop being drawn.
		float2 stand = float2(.88 * ground.x + .475 * ground.y, .88 * ground.y - .475 * ground.x);
		float grove = valueNoise(stand / 235 + 3.7);
		float crowns = lerp(valueNoise(ground / 10 + 1.3), .5, smoothstep(4, 18, footprint)) * .56
			+ valueNoise(stand / 45 + grove * 3) * .44;
		// Matches the foliage palette of the drawn trees (cedar darker, broadleaf lighter) so the switch is not visible.
		float3 canopy = lerp(float3(.021, .048, .024), float3(.061, .112, .032),
			smoothstep(.25, .75, grove * .65 + crowns * .35)) * (.52 + crowns * .91);
		canopy = lerp(canopy, autumnLeaves(canopy, float3(ground.x, 0, ground.y)) , .8);
		float woodland = smoothstep(.10, .85, forest + (crowns - .5) * .42);
		// 林の中は直射光が届きにくい。個々の木を間引く距離からは枝葉の起伏を地表にも描く。
		float range = distance(g_eyePosition,input.worldPosition);
		float thinning = smoothstep(930.,2800.,range);
		float shade = woodland * (1.-thinning);
		[branch] if (woodland>.015)
		{
			// 斜面でも林冠が引き伸ばされないよう、高さの違う二方向から葉群を投影する。
			float2 layer = stand + float2(.37,-.64)*input.worldPosition.y;
			float2 clump = layer/11.5 + float2(grove,crowns)*2.25;
			float tuft = valueNoise(clump);
			float light = valueNoise(clump+float2(.88*g_sunDirection.x+.475*g_sunDirection.z,
				.88*g_sunDirection.z-.475*g_sunDirection.x)*.39);
			float relief = lerp(.5,tuft,1.-smoothstep(5.,16.,range*.00095));
			float sprigs = valueNoise(ground*.236+input.worldPosition.y*.136+tuft*.55);
			float grain = lerp(.5,sprigs,1.-smoothstep(1.8,6.5,range*.00095));
			float brightness = clamp(.53+.61*relief+.28*grain+(tuft-light)*.88,.39,1.54);
			canopy *= brightness * lerp(float3(.62,.78,.85),float3(1.04,1.02,.92),smoothstep(.18,.85,grove));
		}
		// 林床の落葉と下草は樹冠より細かい粒度。遠くでは林冠の色に収束する。
		float floorDetail = 1-smoothstep(.25,1.85,footprint);
		float fern = valueNoise(ground / 2.4 + grove * 6.7);
		float litter = valueNoise(ground / .53 + .9);
		float3 understory = lerp(float3(.075,.059,.032),float3(.061,.107,.029),
			smoothstep(.25,.68,.59*fern+.25*litter+.16*crowns));
		understory *= (.62+.44*crowns)*lerp(.72,1.24,litter)*clamp(detail,.65,1.4);
		float3 forestColor=lerp(canopy,understory,.92*floorDetail)*(1.-.57*shade);
		albedo.rgb=lerp(albedo.rgb,forestColor,woodland);
		// Exposed rock and scree interrupt steep forested slopes, away from paved ground.
		float exposure = smoothstep(.19, .39, steepness + (grove - .5) * .08 + (crowns - .5) * .08);
		float3 stone = lerp(float3(.065,.064,.048), float3(.145,.139,.112), crowns);
		albedo.rgb = lerp(albedo.rgb, stone, cover > .625 ? exposure*(1.-.80*woodland) : 0);
	}
	// 遠景の土地利用も、近景と同じ農地・宅地・道路の範囲を使う。
	bool preview = (cover > .79 && cover < .875) || (cover > .04 && cover < .12);
	if (preview)
	{
		float2 uv = clamp(frac(ground / 1024.), .5/512., 1-.5/512.);
		float4 land = g_landUseOrCover.SampleGrad(g_sampler0, uv, ddx(ground)/1024., ddy(ground)/1024.);
		float cropWeight = smoothstep(.012,.05,land.g-land.b);
		land.rgb *= lerp(1., cropVariation(ground), cropWeight);
		land.rgb = lerp(land.rgb, dot(land.rgb,float3(.2126,.7152,.0722)).xxx,.15*cropWeight);
		albedo.rgb = albedo.rgb * (1-land.a) + land.rgb;
	}
	float3 sand = g_coastalSand.Sample(g_sampler0, input.uv).rgb * float3(0.76, 0.70, 0.55);
	// 砂の乾湿の帯と植生の縁を分ける。砂浜でも8mのテクスチャを繰り返さない。
	float2 sandUv = float2(ground.x * .63 + ground.y * .78, ground.y * .63 - ground.x * .78) * .038;
	float3 broadSand = g_coastalSand.Sample(g_sampler0, sandUv).rgb * float3(.74,.68,.56);
	float dune = valueNoise(ground / 24.) * .64 + valueNoise(ground / 7.) * .36;
	sand = lerp(sand, broadSand, .53) * (.88 + .23 * dune);
	float dry = smoothstep(.03, .57, input.worldPosition.y + .15 * (dune - .5));
	sand *= lerp(float3(.50,.57,.63), 1., dry);
	float dryLand = smoothstep(.64, 2.14, input.worldPosition.y + (dune - .5) * .98);
	albedo.rgb = lerp(sand, albedo.rgb, dryLand);
	float variation = sin(ground.x * .008 + sin(ground.y * .006)) * sin(ground.y * .009);
	float altitude = input.worldPosition.y + variation * g_terrainVariation.x;
	float alpine = smoothstep(g_altitudeBands.x, g_altitudeBands.y, altitude);
	float mineral = dot(albedo.rgb, float3(.2126,.7152,.0722));
	float3 alpineCover = lerp(float3(.25,.29,.16),float3(.35,.34,.32),saturate(steepness * 2 + alpine * .5));
	albedo.rgb = lerp(albedo.rgb,alpineCover * (.8 + mineral),alpine);
	float snow = smoothstep(g_altitudeBands.z, g_altitudeBands.w, altitude);
	float3 snowColor = float3(.86,.9,.95) * (1 + variation * .035);
	albedo.rgb = lerp(albedo.rgb,snowColor,snow * (1 - smoothstep(.55,.85,steepness)));
	return shadeSurface(input,albedo,!preview);
}

// Japanese house lots seen from above: concrete and gravel parking, clipped shrubs and a little lawn.
// UV is metres along and behind the front facade. The positive side faces the driveway.
// Alpha selects a paved lot (1) or a garden lot (.5).
float4 Yard_PS(s3d::PSInput input) : SV_TARGET
{
	float2 p = input.worldPosition.xz;
	float2 uv = input.uv;
	float footprint = length(fwidth(uv));
	float garden = 1 - g_diffuseColor.a;
	float resolved = 1 - smoothstep(.5, 2.0, footprint);
	// 家の脇を通る土間と、つながった庭。敷地ごとに舗装側を変え、縁だけ土と芝を混ぜる。
	float grainEdge = valueNoise(p / 1.3 + 18.1) - .5;
	float front = 1 - smoothstep(.0, .4, uv.y);
	float drive = (1 - smoothstep(1.35, 1.52, abs(uv.x - 3.5) + grainEdge * .16)) * front;
	float path = (1 - smoothstep(.58, .73, abs(uv.x) + grainEdge * .12)) * front;
	float gravelShare = smoothstep(.32, .68, valueNoise(p / 7.4) + grainEdge * .15);
	float3 gravel = g_texture0.Sample(g_sampler0, p / 3).rgb;
	float grain = dot(gravel, float3(.3, .6, .1)) / .22;
	float3 paved = float3(.120, .118, .112) * lerp(1, clamp(grain, .7, 1.3), .6);
	float3 lawn = float3(.066, .099, .033), shrub = float3(.045, .075, .025), soil = float3(.110, .092, .066);
	// Let the gravel along the facade give way to turf and soil behind the house.
	float rear = smoothstep(8.4, 12.5, uv.y + grainEdge * 1.8);
	gravelShare *= 1 - .93 * rear;
	float soilMix = smoothstep(.32, .78, valueNoise(p / 3.7 + 13.6) + grainEdge*.42);
	lawn = lerp(lawn, soil * .82, rear * soilMix * .48);
	lawn *= .92 + valueNoise(p / 4.3 + 2.9) * .16;
	float3 plants = lerp(lawn, shrub, smoothstep(.62, .82, valueNoise(p / 1.6 + 5.1)));
	// Unresolved beds blend to the lot's average paving share instead of thresholding into large blotches.
	float share = lerp(lerp(.62, .28, garden)*(1-.87*rear), max(max(drive,path), gravelShare * (1-1.8*garden)), resolved);
	float dapple=valueNoise(p*2.87+3.9);
	plants *= lerp(1.,(.78+.42*dapple)*clamp(grain,.71,1.28),resolved);
	float3 albedo = lerp(plants, paved, share);
	albedo = lerp(albedo, soil, smoothstep(.72, .9, valueNoise(p / 4.1 + 29.3)) * .4);
	return shadeCity(input, float4(albedo, 1));
}

// Construction soil and crushed aggregate: two rotated samples suppress visible
// repetition, while the normal photograph supplies fine mineral relief.
Texture2D g_earthNormal : register(t4);
float4 constructionSurface(s3d::PSInput input, bool aggregate)
{
	float2 uv = input.uv;
	float2 rotated = float2(uv.x * .8 - uv.y * .6, uv.x * .6 + uv.y * .8) * 1.317 + float2(.371, .829);
	float3 first = g_texture0.Sample(g_sampler0, uv).rgb;
	float3 second = g_texture0.Sample(g_sampler0, rotated).rgb;
	float3 albedo = (first + second) * .5;
	float2 position = input.worldPosition.xz;
	float broad = sin(position.x * .19 + sin(position.y * .14)) * sin(position.y * .23 + position.x * .09);
	albedo *= 1 + broad * .07;
	if (aggregate)
	{
		float grey = dot(albedo, float3(.2126, .7152, .0722));
		albedo = lerp(albedo, grey.xxx * float3(.94, .98, 1.02), .88);
	}
	float3 mineral = g_earthNormal.Sample(g_sampler0, uv).xyz * 2 - 1;
	float3 n = normalize(input.normal);
	input.normal = normalize(n + float3(mineral.x, 0, mineral.y) * .22 * saturate(n.y));
	return shadeCity(input, float4(albedo, 1) * g_diffuseColor);
}
float4 Earth_PS(s3d::PSInput input) : SV_TARGET { return constructionSurface(input, false); }
float4 Aggregate_PS(s3d::PSInput input) : SV_TARGET { return constructionSurface(input, true); }

// Metre-space UVs follow each parcel's cultivation axis. Filter rows with screen
// derivatives so subpixel crops turn into a stable average, without moire.
float4 cultivatedSurface(s3d::PSInput input,bool paddy)
{
	// UV.x carries the parcel number in 1024 m spans, so neighbouring parcels differ in crop and growth.
	float2 uv=input.uv;
	float parcel=floor(uv.x/1024);
	uv.x-=parcel*1024+512;
	// DistantLand::Tile と共通の生育度。sin の機種差を避ける。
	uint seed = uint(parcel) * 2654435761u + 1013904223u;
	float crop1 = (seed >> 24)/255., crop2 = ((seed >> 12) & 255u)/255.;
	float spacing=paddy ? .30 : .85;
	float phase=uv.x/spacing;
	float footprint=max(fwidth(phase),fwidth(uv.y/spacing));
	float resolved=1-smoothstep(.2,1.2,footprint);
	float ridge=cos(phase*6.2831853);
	float crop=smoothstep(.45,.9,ridge);
	float2 detailUv=uv/(paddy ? .3 : .18);
	float detailWeight=1-smoothstep(.3,1.0,max(fwidth(detailUv.x),fwidth(detailUv.y)));
	float variation=lerp(.5,hash21(floor(detailUv)),detailWeight);
	float3 soil=g_hasTexture ? g_texture0.Sample(g_sampler0,uv*.21).rgb : float3(.35,.3,.2);
	soil=lerp(float3(.085,.055,.032),float3(.17,.115,.066),saturate(dot(soil,float3(.3,.5,.2))*2));
	soil*=lerp(1, .75+.32*(ridge*.5+.5),resolved);
	float3 green=lerp(float3(.050,.095,.020),float3(.12,.17,.035),variation);
	float3 albedo;
	if (paddy)
	{
		// 株間は保ちつつ、株の中心・葉の広がりを少しずつ変える。
		float2 cell=float2(phase,uv.y/spacing);
		cell.y+=.16*fmod(floor(cell.x+.5)+1024,2);
		float2 row=floor(cell+.5);
		float plant=hash21(row+parcel);
		float2 local=cell-row-float2(plant-.5,hash21(row.yx+parcel+7)-.5)*.19;
		float spread=lerp(.26,.43,crop1)*lerp(.85,1.15,plant);
		float blades=cos(atan2(local.y,local.x)*5+plant*6.28);
		float rice=1-smoothstep(spread*.32,spread,length(local)*(1+.22*blades));
		float3 water=float3(.045,.068,.052)+sin(uv.y*2.4+sin(uv.x*.7))*.004;
		float fresnel=pow(1-saturate(dot(normalize(g_eyePosition-input.worldPosition),normalize(input.normal))),4);
		water=lerp(water,float3(.23,.29,.31),fresnel*.65);
		// 夏の水田は稲が水面をほぼ覆う。株の育ちと品種で区画ごとに緑の濃さ・黄みが変わる。
		float3 young=float3(.074,.150,.020),grown=float3(.122,.205,.028),ripe=float3(.165,.190,.040);
		float3 riceGreen=lerp(young,grown,crop1);
		riceGreen=lerp(riceGreen,ripe,smoothstep(.75,.95,crop2)*.8);
		riceGreen*=lerp(.88,1.12,variation);
		// 田植え直後の区画は水面が多く見える。
		float cover=lerp(.92,.55,step(.9,crop2));
		albedo=lerp(water,riceGreen,lerp(cover,saturate(rice*.74+lerp(.52,.20,step(.9,crop2))),resolved));
	}
	else
	{
		// Intermittent planting leaves exposed soil between cultivated rows; some parcels are fallow or freshly tilled.
		float grown=lerp(.3,.95,crop1);
		// Grown crops spread across the furrows, young ones leave most of the ridge bare.
		crop=smoothstep(.9-grown*1.3,1.2-grown*1.3,ridge)*smoothstep(-.6,.2,cos(uv.y*7.4)+grown);
		green=lerp(green,float3(.035,.070,.020),step(.6,crop2)*.6);
		albedo=lerp(soil,green,lerp(grown,crop*lerp(.5,1,grown),resolved));
	}
	albedo *= cropVariation(input.worldPosition.xz);
	float streak=1-smoothstep(.2,1.2,footprint);
	albedo*=1+(1-streak)*.025*sin(uv.x*(paddy ? 1.9 : .9));
	float grey=dot(albedo,float3(.2126,.7152,.0722));
	albedo=lerp(grey.xxx,albedo,.85);
	float3 across=ddx(input.worldPosition)*ddy(uv.y)-ddy(input.worldPosition)*ddx(uv.y);
	across/=max(length(across),.000001);
	input.normal=normalize(input.normal+across*sin(phase*6.2831853)*(paddy ? .12 : .48)*resolved);
	return shadeCity(input,float4(albedo,1));
}
float4 Field_PS(s3d::PSInput input) : SV_TARGET { return cultivatedSurface(input,false); }
float4 Paddy_PS(s3d::PSInput input) : SV_TARGET { return cultivatedSurface(input,true); }
// Two oblique projections keep the foliage irregular even on near-vertical sprays.
// A second projection fills the direction in which a single noise plane stretches.
float4 Foliage_PS(s3d::PSInput input) : SV_TARGET
{
	if (input.uv.y < -.5) { return shadeCity(input,float4(.062,.039,.024,1)); }
	float3 p=input.worldPosition;
	// Grazing triangles have huge world derivatives precisely at the crown silhouette.
	// Bound those derivatives with the projected pixel size so the outline can break up too.
	float pixel=distance(g_eyePosition,p)*.00095;
	float footprint=min(length(fwidth(p)),pixel*2.0);
	float detail=1-smoothstep(.062,.21,footprint);
	float cluster=1-smoothstep(.35,1.36,footprint);
	float3 color=g_diffuseColor.rgb;
	float3 n=normalize(input.normal);
	float broad=sin(p.x*.73+sin(p.z*.91))*cos(p.y*1.37);
	color*=.94+.09*broad;
	bool crown=input.uv.x>=2;
	if (crown)
	{
		// Vary stands as well as individual trees. Cool, dense canopies alternate
		// with the lighter foliage of younger growth, including in the far meshes.
		float2 slope=float2(.81*p.x+.58*p.z,.81*p.z-.58*p.x);
		float stand=valueNoise(slope/117.)*.66+valueNoise(slope/33.+9.6)*.34;
		color*=lerp(float3(.45,.56,.76),float3(.97,.94,.87),smoothstep(.21,.8,stand));
		color*=lerp(float3(.72,.84,.99),float3(1.14,1.02,.86),saturate(input.uv.x-2));
		color*=lerp(.54,1.22,smoothstep(.26,1,input.uv.y))*lerp(.76,1.12,saturate(n.y*.52+.48));
	}
	// 軽量な遠景メッシュでも、枝先の明暗と輪郭を数メートルの房に分ける。
	float lobes=smoothstep(.25,.56,pixel)*(1-smoothstep(.82,2.7,pixel));
	[branch] if (crown && lobes>0.)
	{
		float2 q=float2(p.x+.49*p.z-.66*p.y,p.z-.54*p.x+.75*p.y);
		float crownShade=valueNoise(q*.50);
		float fringe=valueNoise(float2(p.y+.60*p.z+.47*p.x,p.x-.35*p.z-.44*p.y)*.93+crownShade*.53);
		float density=.56*crownShade+.44*fringe;
		float rim=1-abs(dot(n,normalize(g_eyePosition-p)));
		clip(density-(.14+.22*rim)*lobes*(1.-.45*smoothstep(.55,1.45,pixel)));
		color*=lerp(1.,lerp(.43,1.26,smoothstep(.2,.8,density)),lobes);
		input.normal=normalize(n+float3(crownShade-.5,fringe-.5,density-.5)*(.83*lobes));
	}
	[branch] if (cluster>0)
	{
		float2 plane=float2(p.x+.47*p.z-.69*p.y,p.z-.46*p.x+.51*p.y);
		float shade=valueNoise(plane*1.53);
		color*=lerp(1,.52+.93*shade,cluster);
		// Small sprays at middle distance, below the size of a main branch.
		// Use the same world coordinates at all three mesh resolutions.
		float spray=1-smoothstep(.15,.56,pixel);
		[branch] if (crown && spray>0)
		{
			float2 q=float2(p.y+.68*p.z-.73*p.x,p.x+.54*p.z+.24*p.y);
			float twig=valueNoise(q*3.27+shade*.62);
			float leaf=valueNoise(plane*5.41-twig*.87);
			float light=saturate((.56*twig+.44*leaf-.5)*2.27+.5);
			float contrast=spray*(1-.65*detail);
			color*=lerp(1,lerp(float3(.40,.46,.55),float3(1.53,1.45,1.27),light),contrast);
			float rim=1-abs(dot(n,normalize(g_eyePosition-p)));
			clip(twig*.57+leaf*.43-(.21+.195*rim)*contrast);
			input.normal=normalize(n+float3(leaf-.5,twig-.5,shade-.5)*(.89*contrast));
		}
		[branch] if (detail>0)
		{
			float2 crossPlane=float2(p.y+.83*p.x+.37*p.z,p.z-.67*p.y-.48*p.x);
			float lobe=valueNoise(crossPlane*5.4);
			float a=valueNoise(plane*14.3+lobe*.42);
			float b=valueNoise(crossPlane*23.1+shade*.84);
			float blade=a*.47+b*.53;
			float lit=saturate((blade-.50)*2.33+.5+(lobe-.5)*.78);
			color*=lerp(1,lerp(float3(.24,.36,.48),float3(1.64,1.55,1.28),lit),detail);
			if (crown)
			{
				// Open the outline at leaf scale. The dense inner crown keeps its colour in the distance.
				float edge=1-abs(dot(n,normalize(g_eyePosition-p)));
				clip(blade+lobe*.22-(.393+edge*.14)*detail);
			}
			input.normal=normalize(input.normal+float3(a-.5,b-.5,lobe-.5)*(.64*detail));
		}
	}
	return shadeCity(input,float4(autumnLeaves(color,p),1));
}


// Streamed riverbeds carry signed distance from the channel in UV.x and a
// local gravel extent in UV.y. The underlying terrain remains the walking bed.
float4 RiverBank_PS(s3d::PSInput input) : SV_TARGET
{
	float2 ground = input.worldPosition.xz;
	float bankDistance = input.uv.x, width = clamp(input.uv.y,1,22);
	// RiverNetwork の断面に合わせる。未整備の河原は幅22m以下。平野の堤防は川裏の法尻まで52m。
	float managed = smoothstep(22,52,input.uv.y)*(1-smoothstep(50,52,bankDistance));
	float aa = clamp(fwidth(bankDistance)*.55,.07,1.4);
	float variation = sin(ground.x * .071 + sin(ground.y * .037)) * sin(ground.y * .061 + ground.x * .013);
	// 乾いた河原には草が入り、湿った水際に砂利が残る。
	float patch = valueNoise(ground / 27 + 9.6) * .65 + valueNoise(ground / 6.8) * .35;
	float edge = bankDistance + variation * 2.3 + (patch - .5) * width * .75;
	float coverage = max(managed,1 - smoothstep(width - 5, width + 2, edge));
	if (coverage < .008) discard;
	float2 uv = float2(ground.x * .97237 - ground.y * .23345, ground.x * .23345 + ground.y * .97237) / 10;
	float2 rotated = float2(-uv.y,uv.x) * .173 + float2(.31,.67);
	float3 gravel = lerp(g_texture0.Sample(g_sampler0,uv).rgb,g_texture0.Sample(g_sampler0,rotated).rgb,.38);
	float dry = smoothstep(1, max(5,width*.78), bankDistance);
	float3 soil = lerp(float3(.37,.38,.36),float3(.78,.78,.72),dry);
	float3 stones = gravel * soil * (.88 + patch * .24 + variation * .065);
	float grass = dry * smoothstep(.30,.71,patch + .13*variation);
	float3 reed = lerp(float3(.052,.084,.029),float3(.117,.139,.052),valueNoise(ground/4.5));
	float3 shore = lerp(stones,reed,grass);
	// 低水護岸の前の寄せ石と草の生えた砂利地。水際と護岸の境を流下方向に途切れさせる。
	float pixel = max(length(ddx(ground)),length(ddy(ground)));
	float sharp = 1 - smoothstep(.16,1.05,pixel);
	float fine = lerp(.5, valueNoise(ground * 1.78 + 18.3), sharp);
	float shoal = valueNoise(ground / 39.7 + 11.2) * .68 + valueNoise(ground / 8.2) * .32;
	float wet = 1 - smoothstep(2,10,bankDistance + patch * 3);
	float grassEdge = patch + (fine - .5) * .26 + (shoal - .5) * .41;
	float3 rushes = lerp(float3(.052,.091,.031),float3(.169,.180,.065),fine);
	float3 riprap = gravel * float3(.61,.61,.56) * lerp(.66,1.23,fine);
	float3 shoalColor = lerp(riprap,rushes,smoothstep(.52,.75,grassEdge)*(1-wet));
	float3 lowBank = lerp(stones,shoalColor,smoothstep(2,7,bankDistance));
	// 護岸ブロックの横目地は法の勾配に沿わせ、遠景で縞にならないようにする。
	float joint = smoothstep(.41,.48,abs(frac(bankDistance*.91)-.5)) * (1-smoothstep(.08,.36,aa));
	float3 blocks = float3(.202,.201,.177)*(.73+.3*patch+.19*fine-.32*joint) + gravel*.12;
	float toe = 8.7 + (shoal-.5)*12 + (fine-.5)*.95;
	float3 armour = lerp(lowBank,blocks,smoothstep(toe-.95,toe+.18,bankDistance));
	float windrow = sin(bankDistance * 3.2 + variation*.42) * .034 * sharp;
	float3 meadow = lerp(float3(.056,.098,.037),float3(.196,.217,.086),smoothstep(.18,.86,grassEdge));
	meadow *= .8 + .26 * valueNoise(ground / 2.8) + .14 * fine;
	float3 grassSlope = lerp(meadow,float3(.143,.171,.061),.26) * (.92 + windrow + .11*fine);
	float trailEdge = abs(bankDistance-18.8)+(fine-.5)*.17;
	float trail = 1-smoothstep(1.06-aa,1.06+aa,trailEdge);
	float tracks = 1-smoothstep(.05,.23+aa,abs(trailEdge-.68));
	float3 bench = lerp(meadow,gravel*.21 + float3(.162,.144,.113) * (.80+.32*fine+.30*tracks),trail);
	float3 works = lerp(armour,bench,smoothstep(12.7-aa,13.2+aa,bankDistance + .53*(fine-.5)));
	works = lerp(works,grassSlope,smoothstep(23.6-aa,25.9+aa,bankDistance));
	// 道路網にない天端には草の残る管理用の轍だけを描く。舗装と路肩は実際の道路に任せる。
	float crest = abs(bankDistance-38 + (shoal-.5)*.68 + (fine-.5)*.12);
	float tread = 1-smoothstep(.12-aa,.29+aa,abs(crest-.74));
	float wear = (1-smoothstep(1.2-aa,1.8+aa,crest))*(.18+.62*tread)*(.56+.44*patch);
	float3 packed = gravel*.22 + float3(.177,.146,.099)*(.76+.39*fine);
	works = lerp(works,packed,wear);
	return shadeCity(input,float4(lerp(shore,works,managed*smoothstep(1,4,bankDistance)),coverage));
}

float4 River_PS(s3d::PSInput input) : SV_TARGET
{
    float2 p = input.worldPosition.xz;
    float2 phase = float2(dot(p, float2(.073, .119)), dot(p, float2(-.107, .061)));
    float footprint = max(length(ddx(phase)), length(ddy(phase)));
    float detail = 1 - smoothstep(.25, .9, footprint);
    float ripple = sin(phase.x + sin(phase.y * .37)) * sin(phase.y + cos(phase.x * .41));
    input.normal = normalize(input.normal);
    float fresnel = pow(1 - saturate(dot(normalize(g_eyePosition - input.worldPosition), input.normal)), 4);
    float3 water = lerp(float3(.028,.115,.13), float3(.28,.42,.49), fresnel * .75);
    water = lerp(water, float3(.48,.57,.56), smoothstep(.08,.45,1-saturate(input.normal.y))*.65);
    float streamTexture = ripple * .008 + sin(phase.x * 2.7 + sin(phase.y * 1.3) * 1.5) * .004;
    water += streamTexture * detail;
    return shadeCity(input, float4(water, 1));
}


// Sidewalk coordinates are lateral distance and curve arc length in metres.
float4 Pavement_PS(s3d::PSInput input) : SV_TARGET
{
	float2 p = input.uv / float2(.40,.60);
	p.y += fmod(floor(p.x),2) * .5;
	float2 edge = min(frac(p),1-frac(p));
	float2 footprint = max(fwidth(p),.0001);
	float2 seams = 1 - smoothstep(.008,.008+footprint,edge);
	float seam = max(seams.x,seams.y);
	float resolved = 1-smoothstep(.2,1.0,max(footprint.x,footprint.y));
	float tile = hash21(floor(p));
	float3 albedo = g_diffuseColor.rgb * lerp(.88,1.12,tile);
	albedo *= 1-seam*.36*resolved;
	float grain = hash21(floor(input.worldPosition.xz*160));
	albedo *= lerp(1,.93+grain*.14,1-smoothstep(.08,.4,length(fwidth(input.worldPosition.xz))));
	return shadeCity(input,float4(albedo,1));
}

// TrainRenderer::trackTag と共通。高欄は通常 UV、軌道は負の V に状態・材質と個体差を持つ。
float4 Track_PS(s3d::PSInput input) : SV_TARGET
{
	if (input.uv.y >= 0) { return Shading_PS(input); }
	float tag = floor(-input.uv.y);
	float style = floor(tag / 8);
	float variant = (tag - style * 8) / 7;
	float condition = floor(style / 2);
	float timber = style - condition * 2;
	float fresh = condition == 1 ? 1 : 0;
	float aged = condition == 2 ? 1 : 0;
	float x = abs(input.uv.x);
	float detail = frac(-input.uv.y);
	float pixel = max(.001, fwidth(input.uv.x) * .55);
	float2 p = input.worldPosition.xz;
	float stain = valueNoise(p * .61);
	float closeUp = 1 - smoothstep(.044,.27,pixel);
	float grain = hash21(floor(p * 24)) - .5;
	if (detail < .25)
	{
		// 踏面は磨かれたまま、古いレールは側面から不均一に錆が広がる。
		float polish = detail * (1 - aged * (.10 + stain * .28 + grain * .12 * closeUp));
		float top = 1 - smoothstep(polish - pixel, polish + pixel, x);
		float3 rust = lerp(float3(.082,.039,.021),float3(.15,.082,.051),stain);
		rust = lerp(rust, float3(.21,.206,.196), fresh * .82);
		rust *= 1 + aged * (.38 * grain * closeUp + .54 * stain - .25);
		float3 steel = float3(.36,.365,.35) * (.88 + .16 * stain + .28 * fresh - .17 * aged);
		return shadeCity(input,float4(lerp(rust,steel,top),1));
	}
	// 1067 mm 軌間と 65 mm の頭部幅から求めた締結位置。木目は枕木の長手に沿わせる。
	float seat = abs(x - .566);
	float clipBand = (1 - smoothstep(.126 - pixel,.126 + pixel,seat)) * closeUp;
	float dust = (1 - smoothstep(.1,.38,seat)) * (.22 + aged * .24 - fresh * .15);
	float concrete = (.122 + .056 * stain) * (1 + .38 * fresh - aged * (.18 + .42 * variant));
	float3 color = concrete * float3(1.04,1,.925);
	if (timber > 0)
	{
		float fibres = valueNoise(float2(input.uv.x * 2.1, detail * 96) + variant * 37);
		color = lerp(float3(.055,.027,.014),float3(.138,.079,.037),variant);
		color = lerp(color, float3(.094,.075,.056), aged * (.25 + .59 * stain));
		color *= 1 + (fibres - .5) * (.87 + .54 * aged) * closeUp - .18 * fresh;
	}
	color *= (1 - dust) * (1 + (.22 + aged * .45) * closeUp * grain);
	float3 fastener = lerp(float3(.042,.031,.024), float3(.134,.064,.031), aged * stain);
	return shadeCity(input,float4(lerp(color,fastener,clipBand),1));
}

// 駅のバスベイと高架下。施工の継ぎ目は広場・車路の向きに合わせる。
float4 StationAsphalt_PS(s3d::PSInput input) : SV_TARGET
{
	float2 p = input.worldPosition.xz;
	float footprint = length(fwidth(p));
	float joint = abs(frac(input.uv.x / 3.5 + .5) - .5) * 3.5;
	float seam = (1 - smoothstep(.016, .022 + footprint, joint)) * (1 - smoothstep(.08, .55, footprint));
	float aggregate = hash21(floor(p * 35)) - .5;
	float ageing = valueNoise(p / 6.2) * .6 + valueNoise(p / 2.1) * .4;
	float albedo = lerp(.063, .103, ageing) * (1 - .28 * seam);
	albedo *= 1 + aggregate * .42 * (1 - smoothstep(.045, .32, footprint));
	return shadeCity(input, float4(albedo * float3(.985, 1, 1.035), 1));
}

// 舗装の退色と骨材。交差点と車道が同じ位置で同じ粒度になるようワールド座標で引く。
float4 Asphalt_PS(s3d::PSInput input) : SV_TARGET
{
	float2 p = input.worldPosition.xz;
	float2 uv = p * .5;
	float footprint = length(fwidth(p));
	float close = 1-smoothstep(.06,.37,footprint);
	float4 albedo = GetDiffuseColor(uv);
	float grey = dot(albedo.rgb,float3(.2126,.7152,.0722));
	float age = .6*valueNoise(p*.092)+.4*valueNoise(p*.47);
	float grain = hash21(p*34.)-.5;
	float tone = (.80+.46*age)*(1+grain*.34*close);
	// 走行帯には車輪の通る二筋と、車線端の打継ぎ目。幅は透視投影後も路面上のメートルで扱う。
	float2 dx=ddx(p), dy=ddy(p);
	float2 du=float2(ddx(input.uv.x),ddy(input.uv.x));
	float laneWidth=clamp(abs(dx.x*dy.y-dx.y*dy.x)/max(length(du.x*dy-du.y*dx),.00001),2.35,4.3);
	if (input.uv.y < -99.5)
	{
		float s=-input.uv.y-100.;
		float across=(frac(input.uv.x)-.5)*laneWidth;
		float center=abs(across+.075*sin(.34*s+input.uv.x));
		float wheel=1-smoothstep(.06,.38+footprint,abs(center-.76));
		float joint=1-smoothstep(.014,.045+footprint,laneWidth*.5-abs(across));
		float wear=.65+.58*valueNoise(p*.25);
		float track=(.065-.19*wheel)*wear*smoothstep(0.,2.,s);
		tone*=1+track*(1-smoothstep(.20,.72,footprint))-.24*joint*close;
		// 埋設管の掘り返し跡。舗装区間によって長さ・幅・左右の位置を変える。
		float2 cell=float2(floor(input.uv.x),floor(s/21.));
		float pick=hash21(cell);
		float2 halfSize=float2(.24+.55*frac(pick*11),1.2+3.7*frac(pick*17));
		float2 delta=abs(float2(across-(frac(pick*9)-.5)*1.65,frac(s/21.)*21.-6.-9.*frac(pick*7)))-halfSize;
		float repair=(1-smoothstep(-.01,.03+footprint,max(delta.x,delta.y)))*step(.74,pick);
		tone*=1-repair*.28;
	}
	albedo.rgb=lerp(albedo.rgb,grey*float3(.99,1.,1.035),.92)*tone;
	float3 detail=g_earthNormal.Sample(g_sampler0,uv).xyz*2-1;
	input.normal=normalize(input.normal+float3(detail.x,0,detail.y)*.14*close);
	return shadeCity(input,albedo);
}

// 路面標示のかすれ。遠くでは粒を消し、横断歩道や文字の形を保つ。
float4 RoadPaint_PS(s3d::PSInput input) : SV_TARGET
{
	float2 p=input.worldPosition.xz;
	float footprint=length(fwidth(p));
	float grain=hash21(p*29.);
	float wear=valueNoise(p*1.6);
	float flake=1-smoothstep(.10,.36,.58*wear+.42*grain);
	float3 paint=g_diffuseColor.rgb*float3(.985,.978,.94)*(.51+.23*wear);
	paint*=1-.8*flake*(1-smoothstep(.055,.23,footprint));
	return shadeCity(input,float4(paint,g_diffuseColor.a));
}

// Baked building atlases use blue-grey texels for glass. Approximate sky reflection
// with Fresnel; preserve the photographed recesses and diffuse facade shading.
cbuffer BuildingTint : register(b6) { float4 g_buildingTint; }
// Japanese roofs mix dark blue, charcoal and silver tiles with brown, rust and green sheet metal.
// Only dark pitched roof texels are recoloured; flat roofs and lots keep their colour and facades get a slight tone shift.
// 住宅ごとにカーテンの色域が異なる。線形色の平方根で元の明度と色差を近似する。
// 001〜004 と 011〜014 は模型の番号。塗装前の拡散色で木部・サッシと分ける。
float homeCurtain(float3 source, uint model)
{
	// Kd は模型の既定値で減衰するため、テクスチャ自体の色に戻す。
	float3 c = sqrt(saturate(source / max(g_diffuseColor.rgb,.001)));
	float rb = c.r-c.b;
	float lo, hi, tint;
	if (model == 0)      { lo=.448; hi=.670; tint=1-smoothstep(.042,.077,abs(rb)); }
	else if (model == 1) { lo=.503; hi=.742; tint=1-smoothstep(.010,.032,c.r-c.g); }
	else if (model == 2) { lo=.436; hi=.695; tint=1-smoothstep(.024,.060,abs(rb)); }
	else if (model == 3) { lo=.385; hi=.666; tint=1-smoothstep(.064,.103,abs(rb)); }
	else if (model==10)  { lo=.341; hi=.469; tint=1-smoothstep(.036,.062,abs(rb)); }
	else if (model==11)  { lo=.499; hi=.683; tint=1-smoothstep(.126,.164,rb); }
	else if (model==12)  { lo=.345; hi=.459; tint=1-smoothstep(.033,.056,abs(rb)); }
	else                 { lo=.366; hi=.481; tint=smoothstep(.042,.073,rb)*(1-smoothstep(.132,.155,rb)); }
	return tint*smoothstep(lo,lo+.027,c.g)*(1-smoothstep(hi-.027,hi,c.g));
}

float3 buildingVariant(float3 albedo, float3 normal, float variant)
{
	if (variant < .5) { return albedo; }
	static const float3 roofs[8] = {
		float3(1, 1, 1), float3(1.05, 1.08, 1.0), float3(1.9, 1.35, .95), float3(2.2, 1.05, .75),
		float3(.95, 1.25, 1.0), float3(2.4, 2.4, 2.3), float3(1, 1, 1), float3(1.5, 1.5, 1.45) };
	float lum = dot(albedo, float3(.2126, .7152, .0722));
	uint number = (uint)(variant + .5) - 1;
	uint index = number % 8;
	if (number >= 48)
	{
		// 戸建ての瓦、板金、外壁。木目や窓、基礎の暗い部分まで一色に塗り潰さない。
		static const float3 siding[8] = {
			float3(1.31,1.27,1.16), float3(.74,.67,.59), float3(.90,.92,.90), float3(.58,.58,.55),
			float3(1.14,1.03,.87), float3(.48,.53,.61), float3(1.18,1.20,1.21), float3(.69,.51,.42) };
		static const float3 tile[8] = {
			float3(.49,.54,.63), float3(.96,.92,.86), float3(.57,.65,.77), float3(1.12,.68,.50),
			float3(1.35,1.41,1.42),float3(.91,.81,.71),float3(.52,.69,.63),float3(.44,.42,.41) };
		uint model=(number-48)/16;
		float plaster=(1-smoothstep(.22,.55,abs(normal.y)))*smoothstep(.12,.36,lum/max(g_diffuseColor.g,.001));
		float3 paint=lum*siding[index];
		float3 facade=lerp(albedo,paint,plaster*(1-homeCurtain(albedo,model))*.90);
		float pitch=smoothstep(.49,.74,normal.y)*(1-smoothstep(.975,.999,normal.y));
		float3 tiles=lum*tile[(index*3+(number/8)%2*5)%8];
		return lerp(facade,tiles,pitch*(1-smoothstep(.22,.43,lum/max(g_diffuseColor.g,.001)))*.84);
	}
	float roof = smoothstep(.5, .7, normal.y) * (1 - smoothstep(.95, .99, normal.y)) * (1 - smoothstep(.06, .14, lum));
	float3 recoloured = lum * roofs[index];
	albedo = lerp(albedo, index == 0 || index == 6 ? albedo : recoloured, roof);
	float wall = 1 - smoothstep(.3, .5, abs(normal.y));
	float3 tone = lerp(float3(1.04, 1.0, .95), float3(.95, .98, 1.03), frac(variant * .37)) * lerp(.92, 1.08, frac(variant * .61));
	albedo = lerp(albedo, albedo * tone, wall);
	if (number < 8) { return albedo; }
	// 高層棟の外装パネルとガラス。タイルの目地と陰影を残し、屋上と足元の舗装は変えない。
	if (number >= 40)
	{
		static const float3 panels[8] = {
			float3(1.25,1.26,1.28), float3(.60,.66,.70), float3(.96,.74,.60), float3(1.36,1.31,1.16),
			float3(.43,.46,.51), float3(.91,.98,.96), float3(.96,.87,.78), float3(.72,.78,.86) };
		float3 window = index % 3 == 0 ? float3(.76,1.04,1.10) :
			(index % 3 == 1 ? float3(.89,.96,.94) : float3(.80,.92,1.16));
		float glazing = smoothstep(.004,.028,albedo.b-albedo.r);
		float3 panel = lerp(albedo,lum*panels[index],.90);
		return lerp(albedo,lerp(panel,albedo*window,glazing),wall*smoothstep(.004,.024,lum));
	}
	// Downtown buildings are composed of a few facades, so paint their walls and awnings in different colours.
	static const float3 walls[8] = {
		float3(1, 1, 1), float3(1.0, .80, .56), float3(.62, .38, .27), float3(.96, .90, .74),
		float3(.56, .60, .64), float3(.80, .56, .42), float3(.74, .82, .74), float3(.42, .39, .37) };
	static const float3 awnings[8] = {
		float3(.02, .13, .05), float3(.32, .03, .025), float3(.025, .05, .17), float3(.45, .36, .20),
		float3(.10, .045, .025), float3(.42, .16, .02), float3(.05, .05, .055), float3(.03, .20, .24) };
	uint paint = number - 8;
	float cloth = smoothstep(.02, .05, albedo.g - max(albedo.r, albedo.b)) * (1 - smoothstep(.45, .6, albedo.r / max(albedo.g, .001)));
	float plaster = wall * smoothstep(.08, .22, lum) * (1 - smoothstep(.07, .14, albedo.b - albedo.r)) * (1 - cloth);
	albedo = lerp(albedo, albedo * walls[paint % 8], plaster);
	return lerp(albedo, awnings[(paint / 8 * 3 + paint * 5) % 8] * clamp(lum / .075, .4, 1.6), cloth);
}

// Glass reflects the skyline along the view ray. The top-down height map also
// contains the current building, so start outside the wall and soften the horizon.
float3 glazingReflection(float3 world, float3 normal, float3 ray)
{
	float3 sky = lerp(float3(.095,.115,.134),float3(.38,.52,.68),smoothstep(-.38,.48,ray.y));
	float2 delta = world.xz - g_cover.xy;
	[branch] if (g_cover.w > 0 && distance(g_eyePosition,world) < 500.)
	{
		float2 scale = float2(1,-1)/g_cover.w;
		float2 base = .5 + (delta + normal.xz*.65)*scale;
		float blocked = 0.;
		static const float distances[8] = {3., 6., 10., 15., 21., 29., 40., 54.};
		[unroll] for (int i=0; i<8; ++i)
		{
			float d = distances[i];
			float2 uv = base + ray.xz*d*scale;
			float height = (g_landUseOrCover.SampleLevel(g_sampler0,uv,0).r-.5)*1024. + g_cover.z;
			float2 edge = abs(uv-.5);
			float fade = 1-smoothstep(.43,.495,max(edge.x,edge.y));
			float shadow = smoothstep(-.1,.45+d*.035,height-world.y-ray.y*d);
			blocked = max(blocked,fade*shadow*(1.-d*.006));
		}
		blocked *= 1.-smoothstep(340.,500.,distance(g_eyePosition,world));
		sky = lerp(sky,float3(.043,.055,.064),blocked);
	}
	return sky;
}

float4 shadeBuilding(s3d::PSInput input, float4 house)
{
	// Merged distant meshes carry the variant in the integer part of U; instances pass it in a constant buffer.
	float baked = floor(input.uv.x);
	input.uv.x -= baked;
	float variant = baked > .5 ? baked : g_buildingTint.x;
	float4 albedo = GetDiffuseColor(input.uv);
	float3 source=albedo.rgb;
	albedo.rgb = buildingVariant(albedo.rgb, normalize(input.normal), variant);
	float glass = g_hasTexture * smoothstep(.008,.035,albedo.b-albedo.r) * (1-smoothstep(.10,.25,albedo.r)) * (1-smoothstep(.1,.4,abs(input.normal.y)));
	float3 view = normalize(g_eyePosition-input.worldPosition);
	float3 reflected = reflect(-view,normalize(input.normal));
	[branch] if (glass > .001)
	{
		float fresnel = .16+.48*pow(1-saturate(abs(dot(view,normalize(input.normal)))),4);
		float3 sky = glazingReflection(input.worldPosition,normalize(input.normal),reflected);
		albedo.rgb = lerp(albedo.rgb,sky,glass*fresnel);
	}
	float4 color=shadeCity(input,albedo);
	[branch] if (g_night.z>0 && g_hasTexture && abs(input.normal.y)<.25)
	{
		// Use the original blue-grey glazing, before wall paint and sky reflection.
		float blue=source.b-source.r, green=source.g-source.r;
		float glassBlue=smoothstep(.021,.051,blue)*smoothstep(.009,.024,green);
		// Shop and office tiles are grey-blue too. Glazed office panes in the atlas
		// have a much brighter sky reflection than the tiles, homes are green-grey.
		float office=glassBlue*smoothstep(.38,.60,source.b);
		float apartment=smoothstep(.016,.037,green)*smoothstep(.004,.024,blue)
			*(1-smoothstep(.006,.019,source.b-source.g))*smoothstep(.12,.31,source.g);
		bool tower=variant>40 && variant<49;
		bool home=variant>=49;
		float mask=tower ? glassBlue*(1-smoothstep(.16,.24,source.r)) : max(office,apartment);
		if (home)
		{
			uint model=(uint)(variant-49+.5)/16;
			mask=homeCurtain(source,model);
			// 軒と基礎の帯、ベランダの手すりを除く。高さは建物配置前の模型上のメートル値。
			float floorHeight=house.y>3.15 ? house.y-3.1 : house.y;
			float heightMask=smoothstep(.66,.89,floorHeight)*(1-smoothstep(2.43,2.62,floorHeight));
			if (model==13 && house.y>3.15) { heightMask=0; }
			mask*=heightMask;
		}
		float3 p=input.worldPosition;
		float along=dot(p.xz,normalize(float2(-input.normal.z,input.normal.x)));
		float2 room=float2(along/(tower ? 4.85 : 4.3),p.y/3.4)+variant*7;
		if (home)
		{
			// ガラス面の凹凸に左右されないようにし、階と部屋で点灯時刻を変える。
			float floorNumber=house.y>3.15 ? 1 : 0;
			room=float2(house.w*271+variant*3,floorNumber*13+variant*.7)+house.xz*.09;
		}
		float occupied=valueNoise(room);
		float threshold=tower ? .52*g_night.w : .57*(.49+.51*g_night.w);
		float on=1-smoothstep(threshold-.14,threshold+.14,occupied);
		float r=valueNoise(room+float2(76,341));
		float3 tint=lerp(float3(1,.52,.21),float3(.8,.91,1),saturate(r*1.18+(tower ? .38 : -.28)));
		float intensity=lerp(.045,.31,valueNoise(room+float2(28,1)))*lerp(.44,1,saturate(source.b*7))*(tower ? 1.45 : 1.12);
		if (home)
		{
			// 在宅していても全ての階が同時に明るくならないようにする。
			on=1-smoothstep(threshold-.12,threshold+.13,occupied+.07);
			tint=lerp(float3(1,.44,.15),float3(1,.93,.82),saturate(r*1.5-.25));
			intensity=lerp(.12,.38,saturate(source.g*2.5));
		}
		color.rgb+=tint*(g_night.z*mask*on*intensity*exp(-g_fogColorDensity.w*distance(g_eyePosition,p)));
	}
	return color;
}

float4 Building_PS(s3d::PSInput input) : SV_TARGET
{
	// 単体および遠景の統合描画では模型座標がないため、戸建ての室内灯は近景だけに限る。
	return shadeBuilding(input,float4(0,0,0,0));
}

float4 BuildingInstance_PS(s3d::PSInput input, float4 house : TEXCOORD3) : SV_TARGET
{
	return shadeBuilding(input,house);
}

// Color is instance data, so thousands of differently painted cars share a draw.
struct VehiclePSInput
{
    float4 position : SV_POSITION; float3 worldPosition : TEXCOORD0;
    float2 uv : TEXCOORD1; float3 normal : TEXCOORD2; float4 paint : TEXCOORD3;
};
float4 VehicleLamp_PS(VehiclePSInput input) : SV_TARGET
{
	float d=distance(g_eyePosition,input.worldPosition);
	return float4(input.paint.rgb*g_night.z*(1-smoothstep(660,1100,d)),1);
}
float4 VehicleInstance_PS(VehiclePSInput input) : SV_TARGET
{
    s3d::PSInput surface;
    surface.position=input.position;surface.worldPosition=input.worldPosition;
    surface.uv=input.uv;surface.normal=input.normal;
    return shadeCity(surface,GetDiffuseColor(input.uv)*input.paint);
}
cbuffer VehiclePaint : register(b5) { float4 g_vehiclePaint; }
float4 VehiclePaint_PS(s3d::PSInput input) : SV_TARGET
{
    float4 albedo=GetDiffuseColor(input.uv);
    // The baked sedan and kei paint runs from sRGB (130,128,125) in shade to
    // (215,210,205) in sunlight. Work in linear light and retain the baked occlusion.
    float3 source = albedo.rgb;
    float low = min(source.r,min(source.g,source.b));
    float high = max(source.r,max(source.g,source.b));
    float neutral = 1-smoothstep(.18,.38,(high-low)/max(.01,high));
    float body = smoothstep(.052,.15,low)*neutral;
    // Cold glass, chrome and white lights have no warm base coat.
    body *= smoothstep(.001,.026,(source.r-source.b)/max(.01,high));
    body *= 1-smoothstep(.81,.95,low);
    float3 painted = g_vehiclePaint.rgb * dot(source,float3(.2126,.7152,.0722)) / .65;
    albedo.rgb = lerp(source,painted,body);
    return shadeCity(input,albedo);
}
