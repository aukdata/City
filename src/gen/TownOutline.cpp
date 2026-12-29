#include "TownOutline.hpp"
#include <queue>

namespace TownOutline
{
	using UrbanMorphology::Footprint;
	using UrbanMorphology::Plan;

	namespace
	{
		double random(const Plan& plan, Point cell, uint64 purpose)
		{
			const uint64 x = static_cast<uint32>(cell.x), y = static_cast<uint32>(cell.y);
			return (UrbanMorphology::mix(UrbanMorphology::mix(plan.salt ^ purpose) ^ (x << 32) ^ y) % 100000) / 100000.0;
		}

		/// @brief 0以上1以下のなめらかな乱数。
		double smoothNoise(const Plan& plan, Vec2 point, double scale, uint64 purpose)
		{
			const Vec2 scaled = point / scale;
			const Point base{ static_cast<int>(Floor(scaled.x)), static_cast<int>(Floor(scaled.y)) };
			const auto ease = [](double t) { return t * t * (3 - 2 * t); };
			const double u = ease(scaled.x - base.x), v = ease(scaled.y - base.y);
			return (random(plan, base, purpose) * (1 - u) + random(plan, base + Point{ 1, 0 }, purpose) * u) * (1 - v)
				+ (random(plan, base + Point{ 0, 1 }, purpose) * (1 - u) + random(plan, base + Point{ 1, 1 }, purpose) * u) * v;
		}

		/// @brief 街の成立に欠かせない地点。中心街、駅、各拠点。
		Array<Vec2> keyPoints(const Plan& plan)
		{
			Array<Vec2> points{ plan.oldCore };
			if (plan.station) { points << *plan.station; }
			for (const auto& center : plan.centers) { points << center.position; }
			return points;
		}

		double sizeRatio(const Plan& plan) { return plan.scale == 0 ? 1.0 : GenerationSettings::get().settlements_townScale; }

		constexpr std::array<Point, 4> kNeighbours{ Point{ 1, 0 }, Point{ -1, 0 }, Point{ 0, 1 }, Point{ 0, -1 } };

		/// @brief 旧市街と駅から、平坦な土地や街道沿いへ先に広がった市街地を求める。
		/// @details 40m格子上の開発コスト。川の対岸に届く可能性は残し、実際の接続は後段の橋の検査で決める。
		Grid<double> growthCost(const Plan& plan, const Terrain& terrain, const Footprint& land, const Grid<double>& grade)
		{
			const Size size = land.cells.size();
			const auto& settings = GenerationSettings::get();
			const double radius = Sqrt(plan.halfExtent.x * plan.halfExtent.y);
			Grid<double> resistance(size, 1.0), cost(size, Math::Inf);
			for (const Point cell : step(size))
			{
				const Vec2 p = land.center(cell);
				const double rim = Max(Abs(p.x) / plan.halfExtent.x, Abs(p.y) / plan.halfExtent.y);
				double distance = Abs(p.y);
				for (const auto& route : terrain.approaches)
				{
					const Vec2 span = route.end - route.begin;
					const double t = Clamp((p - route.begin).dot(span) / Max(1., span.lengthSq()), 0., 1.);
					distance = Min(distance, p.distanceFrom(route.begin + span * t));
				}
				const double corridor = Clamp(1 - distance / 180, 0., 1.);
				const double slope = Clamp(grade[cell] / settings.districtRoads_outlineMaximumGrade, 0., 1.);
				// まとまった田畑を残し、隣の集落に続く街道では外縁まで家並みを通す。
				const double patch = smoothNoise(plan, p, settings.districtRoads_outlineIndentScale * .82, 0xB17CULL);
				const double edge = Clamp((rim - .78) / .22, 0., 1.);
				resistance[cell] = (.55 + patch + 2.5 * slope * slope + edge * edge) * (1 - .63 * corridor);
			}

			using Entry = std::pair<double, int>;
			std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> frontier;
			const auto visit = [&](Point cell, double value)
			{
				if (cost[cell] <= value) { return; }
				cost[cell] = value;
				frontier.emplace(value, cell.y * size.x + cell.x);
			};
			const auto seed = [&](Vec2 p, double delay)
			{
				const Vec2 index = (p - land.origin) / Footprint::kCell;
				const Point cell{ static_cast<int>(Floor(index.x)), static_cast<int>(Floor(index.y)) };
				if (cost.inBounds(cell)) { visit(cell, delay * radius); }
			};
			seed(plan.oldCore, 0);
			seed({ 0, 0 }, .12);
			for (const auto& center : plan.centers)
			{
				seed(center.position, .10 + (1 - center.strength) * .46);
			}
			while (!frontier.empty())
			{
				const auto [value, index] = frontier.top();
				frontier.pop();
				const Point p{ index % size.x, index / size.x };
				if (cost[p] < value) { continue; }
				for (const Point delta : step(Point{ -1, -1 }, Size{ 3, 3 }))
				{
					const Point q = p + delta;
					if (!cost.inBounds(q) || cost[q] <= value) { continue; }
					const double length = Footprint::kCell * (delta.x && delta.y ? Math::Sqrt2 : 1.);
					visit(q, value + length * .5 * (resistance[p] + resistance[q]));
				}
			}
			return cost;
		}

		/// @brief 条件を満たすセルのつながりに番号を付ける。
		Grid<int> labelComponents(const Footprint& footprint, bool built, Array<Array<Point>>& components)
		{
			Grid<int> labels(footprint.cells.size(), -1);
			for (const Point start : step(footprint.cells.size()))
			{
				if (labels[start] >= 0 || (footprint.at(start) == Footprint::Use::Built) != built) { continue; }
				const int label = static_cast<int>(components.size());
				Array<Point> members{ start }; labels[start] = label;
				for (size_t cursor = 0; cursor < members.size(); ++cursor)
				{
					for (const Point offset : kNeighbours)
					{
						const Point next = members[cursor] + offset;
						if (!labels.inBounds(next) || labels[next] >= 0 || (footprint.at(next) == Footprint::Use::Built) != built) { continue; }
						labels[next] = label; members << next;
					}
				}
				components << std::move(members);
			}
			return labels;
		}

		struct Crossing { Line line; double length = Math::Inf; };

		/// @brief 2つの市街地を、川をまたいで最も短く結べる街路の線を探す。
		Optional<Crossing> findCrossing(const Plan& plan, const Terrain& terrain, const Grid<int>& labels, const HashSet<int>& linked, int target)
		{
			const auto& settings = GenerationSettings::get();
			const auto x = UrbanMorphology::streetCoordinates(plan, false), z = UrbanMorphology::streetCoordinates(plan, true);
			Footprint grid; grid.resize(plan.halfExtent);
			const auto labelAt = [&](Vec2 point)
			{
				const Point cell{ static_cast<int>(Floor((point.x - grid.origin.x) / Footprint::kCell)), static_cast<int>(Floor((point.y - grid.origin.y) / Footprint::kCell)) };
				return labels.inBounds(cell) ? labels[cell] : -1;
			};
			Crossing best;
			const auto scan = [&](const Array<float>& along, const Array<float>& across, bool alongX)
			{
				for (const float fixed : across)
				{
					Optional<Vec2> previous; int previousLabel = -1;
					for (const float moving : along)
					{
						const Vec2 point = alongX ? Vec2{ moving, fixed } : Vec2{ fixed, moving };
						const int label = labelAt(point);
						const bool near = linked.contains(label), far = label == target;
						if (!near && !far) { continue; }
						if (previous && near != linked.contains(previousLabel))
						{
							const double length = previous->distanceFrom(point);
							if (length < best.length && length <= settings.districtRoads_outlineMaximumBridge)
							{
								const double ends = Max(terrain.height(*previous), terrain.height(point));
								bool wet = false, clear = true;
								const int samples = Max(4, static_cast<int>(length / 8));
								for (int sample = 1; sample < samples; ++sample)
								{
									const Vec2 middle = previous->lerp(point, static_cast<double>(sample) / samples);
									const double ground = terrain.height(middle);
									wet |= ground < terrain.water(middle) + settings.districtRoads_minimumTerrainHeight;
									clear &= ground < ends + 6;
								}
								if (wet && clear) { best = { Line{ *previous, point }, length }; }
							}
						}
						previous = point; previousLabel = label;
					}
				}
			};
			scan(x, z, true); scan(z, x, false);
			return best.length < Math::Inf ? Optional<Crossing>{ best } : none;
		}
	}

	Result build(const Plan& plan, const Terrain& terrain)
	{
		using Use = Footprint::Use;
		const auto& settings = GenerationSettings::get();
		const double size = sizeRatio(plan);
		Result result;
		Footprint& footprint = result.footprint;
		footprint.resize(plan.halfExtent);
		const Size cells{ footprint.cells.size() };
		const auto keys = keyPoints(plan);
		const auto keyDistance = [&](Vec2 point)
		{
			double distance = Math::Inf;
			for (const Vec2 key : keys) { distance = Min(distance, key.distanceFrom(point)); }
			return distance;
		};

		// 造成できる場所と勾配を先に調べ、平地の少ない街かどうかを決める。
		constexpr double kUnusable = 1e9, kProbe = 15;
		Grid<double> grades(cells, kUnusable);
		int gentle = 0;
		for (const Point cell : step(cells))
		{
			const Vec2 center = footprint.center(cell);
			if (!terrain.inWorld(center)) { continue; }
			const double height = terrain.height(center);
			double grade = 0; bool dry = height >= terrain.water(center) + settings.districtRoads_outlineFreeboard;
			std::array<double, 4> corners{};
			const std::array<Vec2, 4> offsets{ Vec2{ -kProbe, -kProbe }, Vec2{ kProbe, -kProbe }, Vec2{ kProbe, kProbe }, Vec2{ -kProbe, kProbe } };
			for (size_t i = 0; i < corners.size() && dry; ++i)
			{
				const Vec2 point = center + offsets[i];
				corners[i] = terrain.height(point);
				dry = corners[i] >= terrain.water(point) + settings.districtRoads_outlineFreeboard;
				grade = Max(grade, Abs(corners[i] - height) / offsets[i].length());
			}
			if (!dry) { continue; }
			grades[cell] = grade;
			gentle += grade < settings.districtRoads_outlineThinningStart * 1.6;
		}
		// 平地の少ない街では、斜面も平地と同じように使う。
		const bool mountainLocked = gentle < settings.districtRoads_outlineMountainShare * cells.x * cells.y;

		const bool city = plan.structure != UrbanStructure::Type::None;
		Grid<double> cost;
		double limit = 0;
		if (city)
		{
			cost = growthCost(plan, terrain, footprint, grades);
			// 幹線の間に農地が入り込む余地を残し、低地の少ない街では使える土地を優先する。
			Array<double> candidates;
			for (const Point cell : step(cells))
			{
				if (grades[cell] <= settings.districtRoads_outlineMaximumGrade) { candidates << cost[cell]; }
			}
			if (!candidates.isEmpty())
			{
				candidates.sort();
				const double share = Clamp(.82 - settings.districtRoads_outlineIndent * .55, .50, .90);
				limit = candidates[static_cast<size_t>(Min(share * cells.x * cells.y, candidates.size() * .94))];
			}
		}

		result.coreFits = true;
		for (const Vec2 key : keys)
		{
			int usable = 0, total = 0;
			for (const Point cell : step(cells))
			{
				if (footprint.center(cell).distanceFrom(key) > settings.districtRoads_outlineCoreRadius * .6 * size) { continue; }
				++total; usable += grades[cell] <= settings.districtRoads_outlineMaximumGrade;
			}
			result.coreFits &= total == 0 || usable >= total * .8;
		}

		for (const Point cell : step(cells))
		{
			if (grades[cell] > settings.districtRoads_outlineMaximumGrade) { continue; }
			const Vec2 center = footprint.center(cell);
			bool built = keyDistance(center) < settings.districtRoads_outlineCoreRadius * size
				|| (plan.civic && plan.civic->stretched(Footprint::kCell).contains(center));
			if (!built && city) { built = cost[cell] <= limit; }
			else if (!built)
			{
				// 角を丸めた外形を、場所ごとに違う深さで欠く。
				const double radius = Math::Pow(Math::Pow(Abs(center.x) / plan.halfExtent.x, 4) + Math::Pow(Abs(center.y) / plan.halfExtent.y, 4), .25);
				const double indent = settings.districtRoads_outlineIndent * smoothNoise(plan, center, settings.districtRoads_outlineIndentScale * size, 0x0171EULL);
				built = radius <= 1.02 - indent;
				if (built && !mountainLocked)
				{
					const double keep = 1 - Clamp((grades[cell] - settings.districtRoads_outlineThinningStart)
						/ Max(.001, settings.districtRoads_outlineThinningEnd - settings.districtRoads_outlineThinningStart), 0.0, 1.0);
					built = smoothNoise(plan, center, settings.districtRoads_outlineThinningPatch, 0x510BEULL) <= keep + .1;
				}
			}
			if (built) { footprint.cells[cell] = static_cast<uint8>(Use::Built); }
		}

		// 1セル幅の突起をならし、造成できる小さな穴を埋める。
		for (int pass = 0; pass < 2; ++pass)
		{
			const auto before = footprint;
			for (const Point cell : step(cells))
			{
				int around = 0;
				for (int dy = -1; dy <= 1; ++dy) { for (int dx = -1; dx <= 1; ++dx) { around += (dx || dy) && before.at(cell + Point{ dx, dy }) == Use::Built; } }
				if (around <= 2) { footprint.cells[cell] = static_cast<uint8>(Use::Outside); }
				else if (around >= 6 && grades[cell] <= settings.districtRoads_outlineMaximumGrade) { footprint.cells[cell] = static_cast<uint8>(Use::Built); }
			}
		}
		constexpr size_t kSmallHole = 8;
		Array<Array<Point>> holes;
		(void)labelComponents(footprint, false, holes);
		for (const auto& hole : holes)
		{
			if (hole.size() > kSmallHole || hole.any([&](Point cell) { return grades[cell] > settings.districtRoads_outlineMaximumGrade
				|| cell.x == 0 || cell.y == 0 || cell.x == cells.x - 1 || cell.y == cells.y - 1; })) { continue; }
			for (const Point cell : hole) { footprint.cells[cell] = static_cast<uint8>(Use::Built); }
		}

		// 中心街のある市街地を残し、対岸は橋を架けられる広い土地だけを残す。
		Array<Array<Point>> parts;
		const Grid<int> labels = labelComponents(footprint, true, parts);
		int main = -1; double mainDistance = Math::Inf;
		for (const Point cell : step(cells))
		{
			const double distance = footprint.center(cell).distanceFrom(keys.front());
			if (labels[cell] >= 0 && distance < mainDistance) { mainDistance = distance; main = labels[cell]; }
		}
		HashSet<int> linked;
		if (main >= 0) { linked.insert(main); }
		Array<int> others;
		for (int part = 0; part < static_cast<int>(parts.size()); ++part)
		{
			if (part != main && parts[part].size() * Square(Footprint::kCell) >= settings.districtRoads_outlineOppositeArea * 10000 * size) { others << part; }
		}
		others.sort_by([&](int a, int b) { return parts[a].size() != parts[b].size() ? parts[a].size() > parts[b].size() : a < b; });
		for (const int part : others)
		{
			if (const auto crossing = findCrossing(plan, terrain, labels, linked, part)) { linked.insert(part); result.bridges << crossing->line; }
		}
		int built = 0;
		for (const Point cell : step(cells))
		{
			if (footprint.at(cell) != Use::Built) { continue; }
			if (linked.contains(labels[cell])) { ++built; }
			else { footprint.cells[cell] = static_cast<uint8>(Use::Outside); }
		}
		for (const Vec2 key : keys) { result.coreFits &= footprint.at(key) == Use::Built; }
		result.builtShare = static_cast<double>(built) / Max(1, cells.x * cells.y);
		footprint.rebuildDistances();
		return result;
	}

	void leaveFarmland(Plan& plan)
	{
		using Use = Footprint::Use;
		const auto& settings = GenerationSettings::get();
		const double size = settings.districtRoads_farmPocketSize * Math::Sqrt(sizeRatio(plan));
		const auto keys = keyPoints(plan);
		const auto before = plan.footprint;
		for (const Point cell : step(before.cells.size()))
		{
			if (before.at(cell) != Use::Built) { continue; }
			const Vec2 center = before.center(cell);
			const auto district = UrbanMorphology::sample(plan, center).district;
			if (district != UrbanMorphology::District::Housing && district != UrbanMorphology::District::PlannedHousing) { continue; }
			if (keys.any([&](Vec2 key) { return key.distanceFrom(center) < settings.districtRoads_outlineCoreRadius * 1.5 * sizeRatio(plan); })
				|| plan.riverBridges.any([&](const Line& bridge) { return Min(bridge.begin.distanceFrom(center), bridge.end.distanceFrom(center)) < 100; })
				|| plan.industrialEstates.any([&](const RectF& estate) { return estate.stretched(30).contains(center); })) { continue; }
			// 田畑は1マスずつではなく、不規則な丸いまとまりで残す。
			const Point patch{ static_cast<int>(Floor(center.x / size)), static_cast<int>(Floor(center.y / size)) };
			bool farm = false;
			for (int dy = -1; dy <= 1 && !farm; ++dy)
			{
				for (int dx = -1; dx <= 1 && !farm; ++dx)
				{
					const Point other = patch + Point{ dx, dy };
					const Vec2 middle = (Vec2{ other } + Vec2{ .2 + .6 * random(plan, other, 0xFA201ULL), .2 + .6 * random(plan, other, 0xFA202ULL) }) * size;
					const double ratio = UrbanMorphology::radialRatio(plan, middle);
					const double share = ratio < .5 ? 0 : (ratio < .75 ? settings.districtRoads_farmPocketInner : settings.districtRoads_farmPocketOuter);
					farm = random(plan, other, 0xFA203ULL) < share && center.distanceFrom(middle) < size * (.45 + .23 * random(plan, other, 0xFA204ULL));
				}
			}
			if (farm) { plan.footprint.cells[cell] = static_cast<uint8>(Use::Farm); }
		}
		plan.footprint.rebuildDistances();
	}
}
