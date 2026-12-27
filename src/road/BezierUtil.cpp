#include "BezierUtil.hpp"
#include <emmintrin.h>

namespace
{
	/// @brief 弧長テーブルの標本ごとの制御点の重み。evaluate(i / SAMPLES) と同じ式で求める。
	struct SampleWeights
	{
		alignas(16) double b[CubicBezier::SAMPLES], c[CubicBezier::SAMPLES], d[CubicBezier::SAMPLES];

		constexpr SampleWeights() : b{}, c{}, d{}
		{
			for (int i = 1; i <= CubicBezier::SAMPLES; ++i)
			{
				const double fraction = static_cast<float>(i) / CubicBezier::SAMPLES, remaining = 1.0 - fraction;
				b[i - 1] = 3 * remaining * remaining * fraction;
				c[i - 1] = 3 * remaining * fraction * fraction;
				d[i - 1] = fraction * fraction * fraction;
			}
		}
	};
	constexpr SampleWeights kSampleWeights;

	/// @brief 曲線全体の曲率を調べる標本ごとの、速度と加速度の重み。
	struct CurvatureWeights
	{
		static constexpr int kSamples = 130; ///< 0〜1 を 128 等分した 129 点。2 点ずつ計算するため最後の点を重ねる。
		alignas(16) double velocity[3][kSamples], acceleration[2][kSamples];

		constexpr CurvatureWeights() : velocity{}, acceleration{}
		{
			for (int i = 0; i < kSamples; ++i)
			{
				const double t = (i < 128 ? i : 128) / 128.0, u = 1 - t;
				velocity[0][i] = 3 * u * u; velocity[1][i] = 6 * u * t; velocity[2][i] = 3 * t * t;
				acceleration[0][i] = 6 * u; acceleration[1][i] = 6 * t;
			}
		}
	};
	constexpr CurvatureWeights kCurvatureWeights;
}

CubicBezier::CubicBezier(Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3)
	: p0(p0), p1(p1), p2(p2), p3(p3)
{
	buildTable();
}

void CubicBezier::buildTable()
{
	// 弧長パラメータ化を近似するため、等間隔 t サンプルの累積距離テーブルを先に作る。
	// 道路の処理では曲線を何百万本も作る。evaluate() と同じ計算を 2 標本ずつ行い、結果は変えない。
	static_assert(SAMPLES % 2 == 0);
	arcTable[0] = 0.0f;
	const Vec3 b = p1 - p0, c = p2 - p0, d = p3 - p0;
	const auto splat = [](double value) { return _mm_set1_pd(value); };
	const __m128d origin[3]{splat(p0.x), splat(p0.y), splat(p0.z)};
	const __m128d towardB[3]{splat(b.x), splat(b.y), splat(b.z)};
	const __m128d towardC[3]{splat(c.x), splat(c.y), splat(c.z)};
	const __m128d towardD[3]{splat(d.x), splat(d.y), splat(d.z)};
	__m128d previous[3]{origin[0], origin[1], origin[2]};
	for (int i = 0; i < SAMPLES; i += 2)
	{
		const __m128d weightB = _mm_load_pd(kSampleWeights.b + i), weightC = _mm_load_pd(kSampleWeights.c + i), weightD = _mm_load_pd(kSampleWeights.d + i);
		__m128d squared[3];
		for (int axis = 0; axis < 3; ++axis)
		{
			const __m128d current = _mm_add_pd(_mm_add_pd(_mm_add_pd(origin[axis], _mm_mul_pd(towardB[axis], weightB)),
				_mm_mul_pd(towardC[axis], weightC)), _mm_mul_pd(towardD[axis], weightD));
			// 1 つ前の標本との差。上位は同じ組の下位、下位は前の組の上位。
			const __m128d step = _mm_sub_pd(current, _mm_shuffle_pd(previous[axis], current, 1));
			squared[axis] = _mm_mul_pd(step, step);
			previous[axis] = current;
		}
		const __m128 lengths = _mm_cvtpd_ps(_mm_sqrt_pd(_mm_add_pd(_mm_add_pd(squared[0], squared[1]), squared[2])));
		arcTable[i + 1] = arcTable[i] + _mm_cvtss_f32(lengths);
		arcTable[i + 2] = arcTable[i + 1] + _mm_cvtss_f32(_mm_shuffle_ps(lengths, lengths, 1));
	}

	totalLength = arcTable[SAMPLES];
}

Vec3 CubicBezier::evaluate(float t) const
{
	// Work relative to p0: absolute 65km coordinates magnified float-weight rounding.
	const double fraction = t, remaining = 1.0-fraction;
	return p0 + (p1-p0)*(3*remaining*remaining*fraction)
		+ (p2-p0)*(3*remaining*fraction*fraction)
		+ (p3-p0)*(fraction*fraction*fraction);
}

Vec3 CubicBezier::tangent(float t) const
{
	// 接線は導関数を正規化して返し、退化区間では固定の右向きベクトルへフォールバックする。
	const float u  = 1.0f - t;
	const float u2 = u * u;
	const float t2 = t * t;

	const Vec3 d = 3.0f * u2 * (p1 - p0)
		+ 6.0f * u * t * (p2 - p1)
		+ 3.0f * t2 * (p3 - p2);

	const double len = d.length();
	if (len < 1e-10)
		return Vec3::Right();

	return d / static_cast<float>(len);
}

std::pair<CubicBezier, CubicBezier> CubicBezier::split(float t) const
{
	// De Casteljau 分割で t 位置の左右 2 本へ分け、部分曲線をそのまま再利用できるようにする。
	const auto lerp = [](Vec3 a, Vec3 b, float u) { return a + (b - a) * u; };

	const Vec3 a = lerp(p0, p1, t);
	const Vec3 b = lerp(p1, p2, t);
	const Vec3 c = lerp(p2, p3, t);
	const Vec3 d = lerp(a, b, t);
	const Vec3 e = lerp(b, c, t);
	const Vec3 f = lerp(d, e, t);

	return { CubicBezier{p0, a, d, f}, CubicBezier{f, e, c, p3} };
}

float CubicBezier::tFromArcLength(float s) const
{
	// 累積距離テーブルを二分探索し、弧長 s に対応する t を区間内線形補間で近似する。
	if (s <= 0.0f)
		return 0.0f;
	if (s >= totalLength)
		return 1.0f;

	// 二分探索で arcTable[lo] <= s < arcTable[hi] となる区間を探す
	int lo = 0;
	int hi = SAMPLES;
	while (hi - lo > 1)
	{
		const int mid = (lo + hi) / 2;
		if (arcTable[mid] <= s)
			lo = mid;
		else
			hi = mid;
	}

	// lo と hi の間で線形補間
	const float sLo = arcTable[lo];
	const float sHi = arcTable[hi];
	const float tLo = static_cast<float>(lo) / SAMPLES;
	const float tHi = static_cast<float>(hi) / SAMPLES;

	const float denom = sHi - sLo;
	if (denom < 1e-10f)
		return tLo;

	const float alpha = (s - sLo) / denom;
	return tLo + alpha * (tHi - tLo);
}

double CubicBezier::minimumHorizontalRadius(double from,double to) const
	{
		double maximumCurvature = 0;
		if (from == 0 && to == 1)
		{
			// 道の経路探索で最も多く呼ばれる。下の一般の場合と同じ計算を 2 標本ずつ行い、結果は変えない。
			const Vec3 v0 = p1-p0, v1 = p2-p1, v2 = p3-p2, a0 = p2-p1*2+p0, a1 = p3-p2*2+p1;
			const auto velocity = [](double x, double y, double z, int i)
			{
				return _mm_add_pd(_mm_add_pd(_mm_mul_pd(_mm_set1_pd(x), _mm_load_pd(kCurvatureWeights.velocity[0] + i)),
					_mm_mul_pd(_mm_set1_pd(y), _mm_load_pd(kCurvatureWeights.velocity[1] + i))), _mm_mul_pd(_mm_set1_pd(z), _mm_load_pd(kCurvatureWeights.velocity[2] + i)));
			};
			const auto acceleration = [](double x, double y, int i)
			{
				return _mm_add_pd(_mm_mul_pd(_mm_set1_pd(x), _mm_load_pd(kCurvatureWeights.acceleration[0] + i)),
					_mm_mul_pd(_mm_set1_pd(y), _mm_load_pd(kCurvatureWeights.acceleration[1] + i)));
			};
			__m128d highest = _mm_setzero_pd(), slowest = _mm_set1_pd(Math::Inf);
			for (int i = 0; i < CurvatureWeights::kSamples; i += 2)
			{
				const __m128d vx = velocity(v0.x, v1.x, v2.x, i), vz = velocity(v0.z, v1.z, v2.z, i);
				const __m128d ax = acceleration(a0.x, a1.x, i), az = acceleration(a0.z, a1.z, i);
				const __m128d speed = _mm_sqrt_pd(_mm_add_pd(_mm_mul_pd(vx, vx), _mm_mul_pd(vz, vz)));
				const __m128d cross = _mm_andnot_pd(_mm_set1_pd(-0.0), _mm_sub_pd(_mm_mul_pd(vx, az), _mm_mul_pd(vz, ax)));
				slowest = _mm_min_pd(slowest, speed);
				highest = _mm_max_pd(highest, _mm_div_pd(cross, _mm_mul_pd(_mm_mul_pd(speed, speed), speed)));
			}
			if (_mm_movemask_pd(_mm_cmplt_pd(slowest, _mm_set1_pd(1e-8)))) { return 0; }
			maximumCurvature = Max(_mm_cvtsd_f64(highest), _mm_cvtsd_f64(_mm_unpackhi_pd(highest, highest)));
			return maximumCurvature > 1e-10 ? 1/maximumCurvature : Math::Inf;
		}
		for (int index = 0; index <= 128; ++index)
		{
			const double t = Math::Lerp(from,to,index / 128.0), u = 1-t;
			const Vec3 velocity = (p1-p0)*(3*u*u)
				+ (p2-p1)*(6*u*t) + (p3-p2)*(3*t*t);
			const Vec3 acceleration = (p2-p1*2+p0)*(6*u)
				+ (p3-p2*2+p1)*(6*t);
			const double speed = Vec2{velocity.x, velocity.z}.length();
			if (speed < 1e-8) { return 0; }
			maximumCurvature = Max(maximumCurvature,
				Abs(velocity.x*acceleration.z-velocity.z*acceleration.x)/(speed*speed*speed));
		}
		return maximumCurvature > 1e-10 ? 1/maximumCurvature : Math::Inf;
	}
