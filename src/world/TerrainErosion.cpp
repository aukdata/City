#include "TerrainErosion.hpp"
#include "../gen/GenerationSettings.hpp"
#include "../sim/ParallelJobs.hpp"
#include "../debug/DebugLog.hpp"
#include <mutex>
#include <queue>

namespace TerrainErosion
{
	namespace
	{
		uint64 mix(uint64 value)
		{
			value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
			value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
			return value ^ (value >> 31);
		}

		double random(uint64 seed, int x, int y, uint64 purpose)
		{
			const uint64 cell = (static_cast<uint64>(static_cast<uint32>(x)) << 32) ^ static_cast<uint32>(y);
			return static_cast<double>(mix(mix(seed + purpose * 0x9e3779b97f4a7c15ULL) ^ cell) >> 11) / 9007199254740992.0;
		}

		double transition(double distance, double width)
		{
			const double t = Clamp(distance / width, 0.0, 1.0);
			return t * t * (3 - 2 * t);
		}

		/// @brief 地図の短辺。配置はすべてこの長さに対する比で決める。
		double span(const Region& region) { return Min(region.width, region.depth); }

		/// @brief 名目上の海岸線から内陸へ進んだ割合と、海岸に沿った割合から地図上の位置を求める。
		Vec2 locate(const Region& region, double transect, double lateral)
		{
			const double inland = transect + GenerationSettings::get().terrain_coastOffset;
			const Vec2 along{ -region.inlandAxis.y, region.inlandAxis.x };
			return Vec2{ region.width, region.depth } * .5 + (region.inlandAxis * inland + along * lateral) * span(region);
		}

		/// @brief 場所ごとの隆起の速さ。最も高い山塊が1前後。
		class UpliftMap
		{
		public:
			explicit UpliftMap(const Region& region)
				: m_region{ region }, m_ranges{ layoutRanges(region) }, m_basin{ basinCenter(region) }, m_span{ span(region) }, m_noise{ mix(region.seed + 17) } {}

			double at(Vec2 point) const
			{
				const auto& settings = GenerationSettings::get();
				const Vec2 warped = point + Vec2{ noise(point, .11, 3), noise(point, .11, 41) } * (m_span * .045);
				double highest = 0, squares = 0, foot = 0;
				for (const Range& range : m_ranges)
				{
					const Vec2 offset = warped - range.center;
					const double across = offset.dot(Vec2{ -range.direction.y, range.direction.x });
					const double width = range.width * (1 + (across > 0 ? .6 : -.6) * range.skew);
					const double edge = std::cbrt(Math::Pow(Abs(offset.dot(range.direction)) / range.length, 3) + Math::Pow(Abs(across) / width, 3));
					const double value = range.uplift * (1 - transition(edge - .35, .65));
					highest = Max(highest, value); squares += value * value;
					foot = Max(foot, range.uplift * settings.terrain_footUplift * (1 - transition(edge - .8, .9)));
				}
				const double summits = (.6 * highest + .4 * Math::Sqrt(squares)) * (1 + .3 * noise(point, .05, 7));
				const double transect = (warped - Vec2{ m_region.width, m_region.depth } * .5).dot(m_region.inlandAxis) / m_span - settings.terrain_coastOffset;
				const double patches = noise(warped, .055, 13);
				// 山すその丘陵、平野の台地、内陸の低い山地。内陸で隆起しない所が盆地になる。
				const double foothills = foot * (.4 + .6 * transition(patches + .3, .5));
				const double uplands = settings.terrain_hillUplift * transition(patches, .35) * transition(transect - .1, .2);
				const double interior = settings.terrain_innerUplift * transition(transect - .55, .3) * transition(noise(warped, .10, 11) + .25, .45);
				const double basin = transition(warped.distanceFrom(m_basin) / (settings.terrain_basinRadius * m_span) - .6, .7);
				// 地図の端に沿って流れる不自然な川を防ぐ、低い分水界。
				const double border = Min({ point.x, point.y, m_region.width - point.x, m_region.depth - point.y }) / m_span;
				const double divide = settings.terrain_borderUplift * (1 - transition(border, .04)) * transition(transect - .05, .1) * (.6 + .8 * transition(patches + .4, .8));
				return Max({ summits, foothills, uplands, interior, divide }) * (.03 + .97 * basin);
			}

		private:
			double noise(Vec2 point, double scale, int purpose) const
			{
				return m_noise.octave2D(point.x / (m_span * scale) + purpose * 57.3, point.y / (m_span * scale) - purpose * 31.7, 4) * 1.6;
			}

			const Region& m_region;
			Array<Range> m_ranges;
			Vec2 m_basin;
			double m_span;
			PerlinNoise m_noise;
		};

		/// @brief 侵食を計算する点の格子。点を不規則にずらし、谷が格子の方向にそろうのを防ぐ。
		class Landscape
		{
		public:
			Landscape(const Region& region, const UpliftMap& uplift, Size size, const Landscape* coarse)
				: m_size{ size }, m_step{ region.width / (size.x - 1), region.depth / (size.y - 1) }, m_points(size.x * size.y), m_height(m_points.size()),
				m_uplift(m_points.size()), m_filled(m_points.size()), m_area(m_points.size()), m_run(m_points.size(), 1.0f), m_receiver(m_points.size(), -1), m_outlet(m_points.size(), 0)
			{
				const auto& settings = GenerationSettings::get();
				const double base = settings.terrain_erosionBaseLevel, rate = settings.terrain_upliftRate;
				ParallelJobs::run(size.y, [&](int y)
				{
					for (int x = 0; x < size.x; ++x)
					{
						const int id = y * size.x + x;
						const bool inside = 0 < x && x < size.x - 1, within = 0 < y && y < size.y - 1;
						const Vec2 point{ (x + (inside ? (random(region.seed, x, y, size.x) - .5) * .8 : 0)) * m_step.x,
							(y + (within ? (random(region.seed, x, y, size.x + 7) - .5) * .8 : 0)) * m_step.y };
						m_points[id] = point;
						const double inland = region.inland(point);
						m_outlet[id] = inland < 0;
						m_uplift[id] = static_cast<float>(rate * uplift.at(point) + 2e-6);
						const double rough = random(region.seed, x, y, size.x + 13);
						m_height[id] = static_cast<float>(inland < 0 ? base : (coarse ? Max(base + 1, coarse->sample(coarse->m_height, point)) + rough * 2
							: base + 1 + inland * .002 + rough * 10));
					}
				});
				// 海のない地図では、地図の端を流出口にする。
				if (m_outlet.none([](uint8 value) { return value != 0; }))
				{
					for (int y = 0; y < size.y; ++y) { for (int x = 0; x < size.x; ++x) { if (x == 0 || y == 0 || x == size.x - 1 || y == size.y - 1) { m_outlet[y * size.x + x] = 1; m_height[y * size.x + x] = static_cast<float>(base); } } }
				}
			}

			/// @brief 隆起と河川侵食を1段階進める。下流から順に解くので、長い時間刻みでも発散しない（Braun and Willett 2013）。
			void advance(double years, bool reroute)
			{
				const auto& settings = GenerationSettings::get();
				if (reroute || m_order.isEmpty()) { route(); }
				for (const int id : m_order)
				{
					const int next = m_receiver[id];
					if (next < 0) { continue; }
					const double incision = settings.terrain_erodibility * years * Math::Sqrt(static_cast<double>(m_area[id])) / m_run[id];
					const double height = (Max(m_height[id], m_filled[id]) + m_uplift[id] * years + incision * m_height[next]) / (1 + incision);
					// 谷壁が崩れて保てる傾きを超えない。
					m_height[id] = static_cast<float>(Clamp(height, m_height[next] + 1e-4 * m_run[id], m_height[next] + settings.terrain_talusSlope * m_run[id]));
				}
				m_filled = m_height;
			}

			/// @brief 海面が上がった後、谷と低地を土砂が埋めて平野・谷底平野・扇状地になる。
			void fillLowlands()
			{
				const auto& settings = GenerationSettings::get();
				smooth(m_height, .25f, 1, [&](int id) { return !m_outlet[id]; }, [](int) { return true; });
				route();
				m_rock = m_height;
				m_alluvial.assign(m_points.size(), 0);
				// 山が海に迫る岸では土砂が足りず、谷の下流が海に沈んで入り江になる（リアス海岸）。
				Array<float> coastal(m_points.size(), 0.0f);
				for (size_t id = 0; id < coastal.size(); ++id) { coastal[id] = m_outlet[id] ? 0.0f : m_uplift[id] / static_cast<float>(settings.terrain_upliftRate); }
				smooth(coastal, 1.0f, 12, [](int) { return true; }, [&](int id) { return !m_outlet[id]; });
				Array<float> drowned(m_points.size());
				for (size_t id = 0; id < drowned.size(); ++id) { drowned[id] = static_cast<float>(-settings.terrain_riaDepth * transition(coastal[id] - .06, .12)); }
				for (const int id : m_order)
				{
					const int next = m_receiver[id];
					if (next < 0) { m_height[id] = drowned[id]; continue; }
					// 流域の広い川ほど緩く、谷の出口では急な扇状地になる。
					const double grade = Clamp(settings.terrain_alluvialGrade * Math::Pow(m_area[id] / 1e8, -settings.terrain_alluvialExponent),
						settings.terrain_alluvialMinimumGrade, settings.terrain_alluvialMaximumGrade);
					const double surface = m_height[next] + grade * m_run[id];
					if (surface > m_rock[id]) { m_height[id] = static_cast<float>(surface); m_alluvial[id] = 1; }
				}
				const auto soft = [&](int id) { return m_alluvial[id] || m_outlet[id]; };
				smooth(m_height, .5f, settings.terrain_alluvialSmoothing, [&](int id) { return m_alluvial[id] != 0; }, soft);
				for (size_t id = 0; id < m_height.size(); ++id) { m_height[id] = Max(m_height[id], m_outlet[id] ? 0.0f : m_rock[id]); }
			}

			Result finish(Size samples, const Region& region) const
			{
				Result result;
				result.height.resize(samples); result.relief.resize(samples);
				// 周囲1km弱の高低差。山と平野の区別に使う。
				Array<float> low = m_height, high = m_height;
				const int passes = Max(1, static_cast<int>(400 / Min(m_step.x, m_step.y)));
				for (int pass = 0; pass < passes; ++pass) { spread(low, [](float a, float b) { return Min(a, b); }); spread(high, [](float a, float b) { return Max(a, b); }); }
				Array<float> relief(m_height.size());
				for (size_t id = 0; id < relief.size(); ++id) { relief[id] = m_alluvial[id] ? 0 : high[id] - low[id]; }
				// 地形を削った流向を上流からたどり、十分な集水が始まる山の谷を一度だけ採る。
				// 低地で流域が広くなっても新たに本流を湧かせない。上流に沢のない小支谷も独立して判定する。
				const double sizeFactor = Min(1., Min(region.width, region.depth) / GenerationSettings::get().terrain_fullReliefMapSize);
				const double minimumArea = Max(12. * m_step.x * m_step.y, 1.45e6 * Square(sizeFactor));
				Array<uint8> fed(m_height.size(), 0);
				for (auto it = m_order.rbegin(); it != m_order.rend(); ++it)
				{
					const int id = *it, next = m_receiver[id];
					if (next < 0) { continue; }
					if (fed[id]) { fed[next] = 1; continue; }
					if (m_area[id] < minimumArea || m_alluvial[id] || m_height[id] < 80 * sizeFactor
						|| high[id] - m_height[id] < 48 * sizeFactor || relief[id] < 75 * sizeFactor) { continue; }
					// 高原の平場や閉じた窪地を避け、谷底が下流へ続く所から流し始める。
					int below = next;
					for (int i = 0; i < 4 && m_receiver[below] >= 0; ++i) { below = m_receiver[below]; }
					if (m_height[id] - m_height[below] < 6 * sizeFactor) { continue; }
					result.headwaters << Headwater{m_points[id], m_area[id]};
					fed[next] = 1;
				}
				ParallelJobs::run(samples.y, [&](int y)
				{
					for (int x = 0; x < samples.x; ++x)
					{
						const Vec2 point{ x * region.width / (samples.x - 1), y * region.depth / (samples.y - 1) };
						result.height[y][x] = static_cast<float>(sample(m_height, point));
						result.relief[y][x] = static_cast<float>(sample(relief, point));
					}
				});
				for (size_t id = 0; id < m_height.size(); ++id)
				{
					if (m_outlet[id]) { continue; }
					const bool rising = m_uplift[id] > 1e-5;
					result.uplifted += rising; result.eroded += rising && !m_alluvial[id]; result.deposited += m_alluvial[id];
					result.upliftMetres += m_uplift[id]; result.depositionMetres += m_height[id] - m_rock[id];
					result.erosionMetres += rising ? m_uplift[id] : 0;
				}
				return result;
			}

			double highest() const { return *std::max_element(m_height.begin(), m_height.end()); }

		private:
			template <class Visit>
			void neighbours(int id, Visit&& visit) const
			{
				const int x = id % m_size.x, y = id / m_size.x;
				for (int dy = -1; dy <= 1; ++dy)
				{
					for (int dx = -1; dx <= 1; ++dx)
					{
						const int nx = x + dx, ny = y + dy;
						if ((dx || dy) && 0 <= nx && nx < m_size.x && 0 <= ny && ny < m_size.y) { visit(ny * m_size.x + nx); }
					}
				}
			}

			/// @brief 窪地を満たした面で下流を決め、流域面積を集計する（Priority-Flood）。
			void route()
			{
				const int count = static_cast<int>(m_points.size());
				using Entry = std::pair<float, int>;
				std::vector<Entry> seeds;
				Array<uint8> visited = m_outlet;
				m_order.clear(); m_order.reserve(count);
				m_filled = m_height;
				for (int id = 0; id < count; ++id)
				{
					m_receiver[id] = -1;
					if (!m_outlet[id]) { continue; }
					bool shore = false;
					neighbours(id, [&](int next) { shore |= !m_outlet[next]; });
					if (shore) { seeds.emplace_back(m_filled[id], id); }
					else { m_order << id; }
				}
				std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pending{ std::greater<Entry>{}, std::move(seeds) };
				while (!pending.empty())
				{
					const int id = pending.top().second; pending.pop();
					m_order << id;
					neighbours(id, [&](int next)
					{
						if (visited[next]) { return; }
						visited[next] = 1; m_receiver[next] = id;
						m_filled[next] = Max(m_height[next], m_filled[id] + 1e-3f);
						pending.emplace(m_filled[next], next);
					});
				}
				const float cell = static_cast<float>(m_step.x * m_step.y);
				for (const int id : m_order)
				{
					m_area[id] = cell;
					if (m_receiver[id] < 0) { continue; }
					double steepest = 0;
					neighbours(id, [&](int next)
					{
						const double distance = m_points[id].distanceFrom(m_points[next]), grade = (m_filled[id] - m_filled[next]) / distance;
						if (grade > steepest) { steepest = grade; m_receiver[id] = next; }
					});
					m_run[id] = static_cast<float>(m_points[id].distanceFrom(m_points[m_receiver[id]]));
				}
				for (auto it = m_order.rbegin(); it != m_order.rend(); ++it) { if (m_receiver[*it] >= 0) { m_area[m_receiver[*it]] += m_area[*it]; } }
			}

			template <class Target, class Source>
			void smooth(Array<float>& field, float amount, int passes, Target&& target, Source&& source) const
			{
				Array<float> before;
				for (int pass = 0; pass < passes; ++pass)
				{
					before = field;
					ParallelJobs::run(m_size.y, [&](int y)
					{
						for (int id = y * m_size.x; id < (y + 1) * m_size.x; ++id)
						{
							if (!target(id)) { continue; }
							float sum = 0; int used = 0;
							neighbours(id, [&](int next) { if (source(next)) { sum += before[next]; ++used; } });
							if (used) { field[id] += amount * (sum / used - before[id]); }
						}
					});
				}
			}

			template <class Select>
			void spread(Array<float>& field, Select&& select) const
			{
				const Array<float> before = field;
				ParallelJobs::run(m_size.y, [&](int y)
				{
					for (int id = y * m_size.x; id < (y + 1) * m_size.x; ++id) { neighbours(id, [&](int next) { field[id] = select(field[id], before[next]); }); }
				});
			}

			/// @brief 不規則な点の値を、近い点ほど重く平均する。
			double sample(const Array<float>& field, Vec2 point) const
			{
				const int x = Clamp(static_cast<int>(Round(point.x / m_step.x)), 0, m_size.x - 1), y = Clamp(static_cast<int>(Round(point.y / m_step.y)), 0, m_size.y - 1);
				double sum = 0, total = 0;
				const auto add = [&](int id)
				{
					const Vec2 offset = (m_points[id] - point) / m_step;
					const double weight = std::exp(-4.5 * offset.lengthSq());
					sum += weight * field[id]; total += weight;
				};
				add(y * m_size.x + x);
				neighbours(y * m_size.x + x, add);
				return sum / total;
			}

			Size m_size;
			Vec2 m_step;
			Array<Vec2> m_points;
			Array<float> m_height, m_uplift, m_filled, m_area, m_run, m_rock;
			Array<int> m_receiver, m_order;
			Array<uint8> m_outlet, m_alluvial;
		};
	}

	Vec2 basinCenter(const Region& region)
	{
		return locate(region, GenerationSettings::get().terrain_basinPosition, region.mainAxis / span(region));
	}

	Array<Range> layoutRanges(const Region& region)
	{
		int drawn = 0;
		const auto roll = [&](double low, double high) { return low + (high - low) * random(region.seed, drawn++, 0, 999); };
		const Vec2 along{ -region.inlandAxis.y, region.inlandAxis.x };
		Array<Range> ranges;
		const auto add = [&](double transect, double lateral, double angle, double length, double width, double uplift)
		{
			const Vec2 direction = along * Cos(angle) + region.inlandAxis * Sin(angle);
			ranges << Range{ locate(region, transect, lateral), direction, length * span(region), width * span(region), uplift, roll(-.5, .5) };
		};
		// 主山脈と手前の山地は、海岸に対して斜めに向いた山塊が互い違いに並ぶ（雁行）。
		const double tilt = (roll(0, 1) < .5 ? -1 : 1) * roll(.25, .55);
		for (int index = -3; index <= 3; ++index) { const double transect = roll(.835, .885), lateral = index * .21 + roll(-.025, .025), angle = tilt + roll(-.1, .1); add(transect, lateral, angle, .17, .11, roll(.75, 1.25)); }
		for (int index = -3; index <= 2; ++index) { const double transect = roll(.54, .64), lateral = (index + .5) * .24 + roll(-.03, .03), angle = tilt + roll(-.2, .2); add(transect, lateral, angle, .13, .075, roll(.4, .75)); }
		// 両脇では山地が海の近くまで迫る。
		for (const double side : { -1.0, 1.0 })
		{
			{ const double transect = roll(.40, .50), lateral = side * roll(.36, .43), angle = Math::HalfPi + roll(-.35, .35); add(transect, lateral, angle, .18, .07, roll(.45, .75)); }
			{ const double transect = roll(.02, .16), lateral = side * roll(.38, .48), angle = Math::HalfPi + roll(-.45, .45); add(transect, lateral, angle, .12, .05, roll(.3, .55)); }
		}
		// 平野に残る独立した山と丘。
		const int isolated = GenerationSettings::get().terrain_isolatedHills;
		for (int index = 0; index < isolated; ++index)
		{
			const double transect = roll(.1, .52), lateral = roll(-.375, .375), angle = roll(0, Math::Pi), length = roll(.03, .08), width = roll(.018, .036);
			add(transect, lateral, angle, length, width, roll(.12, .3));
		}
		return ranges;
	}

	namespace
	{
	Result compute(const Region& region, Size samples)
	{
		const Stopwatch timer{ StartImmediately::Yes };
		const auto& settings = GenerationSettings::get();
		const UpliftMap uplift{ region };
		struct Stage { int divisor, steps; double years; };
		// 粗い格子で大きな水系を決めてから、細かい格子で支流と尾根を刻む。
		const std::array<Stage, 3> stages{ Stage{ 4, settings.terrain_coarseSteps, 25000 }, Stage{ 2, settings.terrain_mediumSteps, 8000 }, Stage{ 1, settings.terrain_fineSteps, 3000 } };
		std::unique_ptr<Landscape> landscape;
		for (const Stage& stage : stages)
		{
			const Size size{ Max(3, (samples.x - 1) / stage.divisor + 1), Max(3, (samples.y - 1) / stage.divisor + 1) };
			auto next = std::make_unique<Landscape>(region, uplift, size, landscape.get());
			landscape = std::move(next);
			for (int step = 0; step < stage.steps; ++step) { landscape->advance(stage.years, stage.divisor > 1 || step % 2 == 0); }
		}
		landscape->fillLowlands();
		Result result = landscape->finish(samples, region);
		DBG_LOG(U"[TerrainErosion] samples={} highest={:.0f} deposited={} ms={:.0f}"_fmt(samples, landscape->highest(), result.deposited, timer.msF()));
		return result;
	}
	}

	std::shared_ptr<const Result> evolve(const Region& region, Size samples)
	{
		// 計算は十数秒かかる。同じ街を読み直すときのために、最後の結果を残す。
		static std::mutex mutex;
		static String cachedKey;
		static std::shared_ptr<const Result> cached;
		const auto& settings = GenerationSettings::get();
		String key = U"{} {} {} {} {} {} {:.17g} {:.17g} {:.17g} "_fmt(region.seed, region.width, region.depth, samples, region.inlandAxis, region.mainAxis,
			region.inland(Vec2{ region.width, region.depth } * .25), region.inland(Vec2{ region.width, region.depth } * .5), region.inland(Vec2{ region.width * .75, region.depth * .25 }));
#define GENERATION_SETTING(type, field, group, name, minimum, maximum) if (StringView{ group } == U"terrain") { key += U"{:.9g},"_fmt(static_cast<double>(settings.field)); }
#include "../gen/GenerationSettings.def"
#undef GENERATION_SETTING
		std::lock_guard lock{ mutex };
		if (!cached || cachedKey != key) { cached = std::make_shared<const Result>(compute(region, samples)); cachedKey = key; }
		return cached;
	}
}
