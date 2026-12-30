#pragma once
#include "TestRunner.hpp"
#include "src/road/GuideSign.hpp"
#include "src/road/RoadNetwork.hpp"
#include "src/road/RoadGeometry.hpp"
#include "src/road/RoadMarkingGenerator.hpp"
#include "src/save/GuideSignStorage.hpp"

namespace JunctionGuideTests
{
	/// @brief +Z に進む車から見て正面・右・左の各出口を持つ交差点。右側は斜交にもできる。
	struct Crossing
	{
		RoadNetwork roads;
		int center = roads.addNode({ 0, 0, 0 });
		int incoming, straight, right, left;

		int connect(int a, int b, int lanes, RoadType type = RoadType::Arterial)
		{
			const Vec3 from = roads.getNode(a)->position, to = roads.getNode(b)->position;
			const int id = *roads.addEdge(a, b, from.lerp(to, 1.0 / 3), from.lerp(to, 2.0 / 3), type, lanes);
			roads.getEdge(id)->edgeState = EdgeState::Open;
			return id;
		}

		explicit Crossing(int lanes, bool diagonal = false, bool reverse = false)
		{
			const int south = roads.addNode({ 0, 0, -1200 });
			incoming = reverse ? connect(center, south, lanes) : connect(south, center, lanes);
			const int north = roads.addNode({ 0, 0, 1500 });
			const int east = roads.addNode({ 1200, 0, diagonal ? 900.0 : 0.0 });
			const int west = roads.addNode({ -1800, 0, 0 });
			straight = connect(center, north, lanes);
			right = connect(center, east, lanes);
			left = connect(west, center, lanes);
			roads.addNamedDestination(south, U"南町", U"Minami", 1);
			roads.addNamedDestination(north, U"北市", U"Kita", 0);
			roads.addNamedDestination(east, U"東町", U"Higashi", 1);
			roads.addNamedDestination(west, U"西村", U"Nishi", 2);
			roads.addRoute(RoadRouteKind::NationalRoute, U"国道7号", { incoming, right }, 7);
			roads.addRoute(RoadRouteKind::PrefectureRoute, U"県道28号", { left }, 28);
			roads.recomputeAllAutoSigns();
		}

		[[nodiscard]] float arc(const GuideSignPlacement& sign) const
		{
			const auto& edge = *roads.getEdge(sign.parentEdgeId);
			return sign.nodeEndId == edge.nodeA ? edge.cutoffA + sign.arcOffset : edge.length - edge.cutoffB - sign.arcOffset;
		}

		[[nodiscard]] Vec3 position(const GuideSignPlacement& sign) const
		{
			return roads.getBezier(sign.parentEdgeId)->positionAt(arc(sign));
		}

		[[nodiscard]] Array<GuideSignPlacement> signs() const
		{
			return GuideSign::InferAutoForEdge(*roads.getEdge(incoming), roads, nullptr, nullptr, center);
		}
	};

	inline bool has(const GuideSignPlacement& sign, SignElementKind kind, float number)
	{
		return sign.elements.any([&](const SignElement& el) { return el.kind == kind && el.value == number; });
	}

	/// @brief 交差点中心・切り口・表示距離を区別し、左右両方向と斜交を確認する。
	inline void rows(TestContext& context)
	{
		for (const bool reverse : { false, true })
		{
			Crossing c{ 2, true, reverse };
			const auto& edge = *c.roads.getEdge(c.incoming);
			const GuideSign::AutoPlacementClearance clearance{ c.roads };
			const auto approach = RoadMarkingGenerator::approachAt(c.roads, edge, c.center);
			const auto signs = c.signs();
			context.expect(!signs.empty() && signs.front().kind == GuideSignKind::JunctionDistance, U"Simple two-lane approach uses 105");
			if (signs.empty()) { continue; }
			const auto& sign = signs.front();
			const double distance = -c.position(sign).z;
			context.expect(distance > 0 && distance <= 30 && (sign.lateralOffset > 0) == reverse, U"105 sits on the driver's left within 30m of the junction center");
			context.expect(!clearance.allows(c.position(sign)) && clearance.allows(c.position(sign), 2, c.center),
				U"Only the target junction can admit a 105 in its 30m buffer");
			const double cutoff = reverse ? edge.cutoffA : edge.cutoffB;
			context.expect(distance > cutoff + approach.stopLine.value_or(0.f) + 2, U"Post stays behind the stop line");
			if (approach.crosswalk)
			{
				context.expect(Abs(c.arc(sign) - approach.crosswalk->arcOffset) > approach.crosswalk->length * .5 + 2, U"Post clears the crosswalk");
			}
			Array<float> angles;
			Array<String> names;
			int distances = 0;
			for (const auto& el : sign.elements)
			{
				if (el.kind == SignElementKind::Arrow) { angles << el.arrowAngle; }
				if (el.kind == SignElementKind::DestName) { names << el.text; }
				if (el.kind == SignElementKind::DestDistance)
				{
					const double meters = el.text == U"西村" ? 1800 : 1500;
					context.expectNear(el.value * 1000, meters + distance, .1, U"105 includes the actual approach length");
					++distances;
				}
			}
			context.expect(angles == Array<float>{ 0, 45, 270 } && names == Array<String>{ U"北市", U"東町", U"西村" } && distances == 3,
				U"105 rows follow the exit geometry and order, including the skew branch");
			context.expect(has(sign, SignElementKind::RouteNumber, 7) && has(sign, SignElementKind::PrefectureRouteNumber, 28),
				U"National and prefectural routes use distinct symbols");
			context.expect(!signs.any([](const auto& s) { return s.kind == GuideSignKind::Advance; }), U"No routine advance on a simple one-lane approach");

			RoadMarkingPlacement manual;
			manual.kind = RoadMarkingKind::StopLine;
			manual.scope = RoadMarkingScope::Node;
			manual.nodeId = c.center;
			manual.edgeId = edge.id;
			manual.overrideMode = RoadMarkingOverrideMode::Replace;
			manual.arcOffset = reverse ? 29.f : edge.length - 29.f;
			manual.length = .5f;
			c.roads.addManualMarking(manual);
			const auto fallback = c.signs();
			context.expect(!fallback.empty() && fallback.front().kind == GuideSignKind::DirectionArrow && -c.position(fallback.front()).z <= 150,
				U"An occupied 105 site falls back to an in-range 108-2");
		}
	}

	/// @brief 三段階の配置、流出路の番号、歩道側の障害物、通過後の残距離を検証する。
	inline void stages(TestContext& context)
	{
		Crossing c{ 4 };
		c.roads.addRoute(RoadRouteKind::NationalRoute, U"国道19号", { c.straight }, 19);
		auto* edge = c.roads.getEdge(c.incoming);
		for (const float distance : { 100.f, 150.f, 250.f })
		{
			RoadSignPlacement obstacle;
			obstacle.autoGenerated = false;
			obstacle.type = RoadSignType::SpeedLimit;
			obstacle.nodeEndId = c.center;
			obstacle.arcOffset = distance - edge->cutoffB;
			obstacle.lateralOffset = distance == 150 ? 9.f : -9.f;
			edge->signs << obstacle;
		}
		const auto signs = c.signs();
		context.expectEqual(signs.size(), 3, U"Four lanes receive junction, advance and confirmation");
		if (signs.size() != 3) { return; }
		const auto& main = signs[0];
		const auto& advance = signs[1];
		const auto& confirm = signs[2];
		const double at = -c.position(main).z, before = -c.position(advance).z, after = -c.position(confirm).z;
		context.expect(main.kind == GuideSignKind::DirectionArrow && advance.kind == GuideSignKind::Advance
			&& confirm.kind == GuideSignKind::DirectionDistance && at <= 150 && before > 150 && before <= 300,
			U"108-2 and advance use distinct windows");
		context.expect(Abs(at - 100) >= 4 && Abs(before - 250) >= 4 && Abs(after - 150) >= 4,
			U"All three posts moved away from the small signs");
		context.expect(advance.elements.back().text == U"{}m"_fmt(static_cast<int>(Round(before))), U"Advance prints the actual junction distance");
		context.expect(main.nodeEndId == advance.nodeEndId && confirm.nodeEndId == c.center && main.lateralOffset < 0 && confirm.lateralOffset > 0,
			U"Confirmation faces the outbound driver on the opposite shoulder");
		for (const auto* board : { &main, &advance })
		{
			context.expect(board->elements.any([](const auto& e) { return e.kind == SignElementKind::RouteNumber && e.posX > .5f && e.value == 7; })
				&& board->elements.any([](const auto& e) { return e.kind == SignElementKind::RouteNumber && e.posX == .5f && e.value == 19; })
				&& has(*board, SignElementKind::PrefectureRouteNumber, 28), U"Turning route 7 is on the right and route 19 is straight");
		}
		context.expectNear(confirm.elements.back().value * 1000, 1200 - after, .1, U"Confirmation subtracts actual traveled distance");
		c.roads.getNode(c.center)->laneConnections.remove_if([&](const LaneConnection& move)
			{ return move.fromEdgeId == c.incoming && move.toEdgeId == c.right; });
		const auto prohibited = c.signs();
		context.expect(!prohibited.empty() && !prohibited.front().elements.any([](const auto& e) { return e.text == U"東町"; })
			&& !has(prohibited.front(), SignElementKind::RouteNumber, 7), U"No destination or shield on a prohibited turn");
	}

	/// @brief 連続分割と手動編集した板の JSON 往復。高速の門型と古い enum 値も保持する。
	inline void splitAndSave(TestContext& context)
	{
		Crossing c{ 4 };
		GuideSignPlacement manual;
		manual.autoGenerated = false;
		manual.kind = GuideSignKind::DirectionArrow;
		manual.parentEdgeId = c.incoming;
		manual.nodeEndId = c.roads.getEdge(c.incoming)->nodeA;
		manual.arcOffset = 830;
		manual.lateralOffset = -9;
		manual.elements = GuideSign::BuildDistanceBoard({ { U"手動", U"Manual", 1.2f } });
		const int id = c.roads.addGuideSign(manual);
		const Vec3 original = c.position(*c.roads.getGuideSign(id));
		for (const float distance : { 600.f, 215.f, 180.f, 135.f, 75.f, 40.f })
		{
			const int middle = c.roads.splitEdgeAt(c.incoming, c.roads.getEdge(c.incoming)->length - distance);
			context.expect(middle >= 0, U"Approach split succeeds");
			if (middle < 0) { return; }
			for (int child : c.roads.getNode(middle)->edgeIds())
			{
				if (c.roads.getEdge(child)->nodeB == c.center) { c.incoming = child; }
			}
		}
		c.roads.recomputeAllAutoGuideSigns();
		const auto* retained = c.roads.getGuideSign(id);
		context.expect(retained && c.position(*retained).distanceFrom(original) < .1, U"Split reattaches by arc, preserving manual world position");
		const auto signs = c.signs();
		context.expect(signs.size() == 3 && signs[1].parentEdgeId != c.incoming && Abs(c.position(signs[1]).z + 250) < .1,
			U"Advance crosses multiple cutoffs without counting them twice");
		if (signs.size() != 3) { return; }
		context.expectNear(signs[2].elements.back().value * 1000, 1200 + c.position(signs[2]).z, .1, U"Post-split confirmation uses accumulated length");
		auto advance = signs[1];
		advance.autoGenerated = false;
		const int edited = c.roads.addGuideSign(advance);
		manual.kind = GuideSignKind::DirectionDistance;
		manual.parentEdgeId = c.straight;
		manual.nodeEndId = c.center;
		manual.overhead = true;
		manual.gantryLeft = -10;
		manual.gantryRight = 10;
		manual.lift = 1;
		const int gantry = c.roads.addGuideSign(manual);
		const int north = c.roads.getEdge(c.straight)->nodeB;
		const int east = c.roads.getEdge(c.right)->nodeB;
		c.roads.addNamedDestination(north, U"北市", U"Kita", 0, true);
		c.roads.addNamedDestination(east, U"東IC", U"Higashi IC", 1);
		const FilePath path = U"TestResults/junction_signs.json";
		context.expect(GuideSignStorage::writeJson(path, c.roads), U"Save guide signs");
		c.roads.clearGuideSigns();
		c.roads.clearNamedDestinations();
		context.expect(GuideSignStorage::readJson(path, c.roads), U"Reload guide signs");
		const auto* ic = c.roads.getDestinationName(east);
		context.expect(ic && *ic == U"東IC" && c.roads.getDestinationTier(east) == 1 && !c.roads.getDestinationName(north),
			U"Only destinations independent of district data need saving");
		c.roads.addNamedDestination(north, U"北市", U"Kita", 0, true);
		JSON legacy;
		legacy[U"signs"] = JSON::Load(path)[U"signs"];
		const FilePath oldPath = U"TestResults/junction_signs_legacy.json";
		RoadNetwork previous;
		context.expect(legacy.save(oldPath) && GuideSignStorage::readJson(oldPath, previous)
			&& previous.getGuideSign(gantry) && previous.getGuideSign(id) && previous.namedDestinations().empty(),
			U"Files without the optional destination list still load");
		context.expectEqual(c.roads.guideSigns().size(), 3, U"Only manual boards survive JSON");
		c.roads.recomputeAllAutoGuideSigns();
		const auto* read = c.roads.getGuideSign(edited);
		const auto* overhead = c.roads.getGuideSign(gantry);
		context.expect(read && !read->autoGenerated && read->kind == GuideSignKind::Advance
			&& has(*read, SignElementKind::PrefectureRouteNumber, 28) && read->elements.back().text == advance.elements.back().text,
			U"Edited advance preserves elements and symbols");
		context.expect(overhead && overhead->overhead && overhead->gantryLeft == -10 && overhead->lift == 1
			&& static_cast<int>(overhead->kind) == 0 && c.roads.getGuideSign(id) && static_cast<int>(c.roads.getGuideSign(id)->kind) == 1,
			U"Legacy enum values and overhead fields remain intact");
		context.expect(!c.roads.guideSigns().any([&](const auto& sign)
			{ return sign.id >= 0 && sign.autoGenerated && c.position(sign).distanceFrom(c.position(advance)) < 15; }),
			U"Recalculation keeps clear of manual boards");
		c.roads.recomputeAutoGuideSignsForNode(c.center);
		context.expectEqual(c.roads.guideSigns().count_if([&](const GuideSignPlacement& sign)
		{
			return sign.id >= 0 && sign.kind == GuideSignKind::Advance && sign.sourceNodeId == c.center && c.position(sign).z < -150;
		}), 1, U"Rebuilding a junction does not duplicate an edited advance");
		const GuideSign::AutoPlacementClearance clearance{ c.roads, edited };
		const GuideSign::DestinationRouter router{ c.roads };
		const auto reset = c.roads.inferAutoGuideSigns(*c.roads.getNode(c.center), clearance, &router);
		context.expect(reset.any([&](const GuideSignPlacement& sign)
		{
			return sign.kind == advance.kind && sign.parentEdgeId == advance.parentEdgeId && sign.nodeEndId == advance.nodeEndId
				&& sign.elements.back().text == advance.elements.back().text;
		}), U"Editor reset follows the original junction across split edges");
	}

	/// @brief 曲線の弧長、国道同士の交差、途中で経路が分かれる地名、直進なしを検証する。
	inline void routing(TestContext& context)
	{
		Crossing curve{ 4 };
		auto* approach = curve.roads.getEdge(curve.incoming);
		approach->ctrlA = { -700, 0, -680 };
		approach->ctrlB = { 0, 0, -190 };
		approach->length = curve.roads.getBezier(curve.incoming)->totalLength;
		curve.roads.rebuildLaneConnections(curve.center);
		const auto bend = curve.signs();
		context.expect(bend.size() == 3, U"Curved approach supports all three stages");
		if (bend.size() == 3)
		{
			const float distance = approach->length - curve.arc(bend[1]);
			context.expectNear(distance, 250, .1, U"Advance distance follows the curve");
			context.expect(distance - curve.position(bend[1]).length() > 1 && bend[1].elements.back().text == U"250m",
				U"The chord is shorter than the displayed arc");
			context.expectNear(bend[2].elements.back().value * 1000, curve.arc(bend[2]), .1, U"Remaining curved route is measured to the destination");
		}

		Crossing turn{ 2 };
		turn.roads.addRoute(RoadRouteKind::NationalRoute, U"国道19号", { turn.straight }, 19);
		const auto turnBoards = turn.signs();
		context.expect(turnBoards.size() == 3 && turnBoards[1].kind == GuideSignKind::Advance,
			U"Junction ranking also notices the other national route straight ahead when the first route bends");

		Crossing important{ 2 };
		important.roads.addRoute(RoadRouteKind::NationalRoute, U"国道19号", { important.left }, 19);
		important.roads.getNode(important.center)->laneConnections.remove_if([&](const LaneConnection& move)
			{ return move.fromEdgeId == important.incoming && move.toEdgeId == important.straight; });
		const auto tee = important.signs();
		context.expect(tee.size() == 3 && tee.front().kind == GuideSignKind::DirectionArrow
			&& tee[1].kind == GuideSignKind::Advance && tee.front().elements.front().kind == SignElementKind::ArrowNoHead
			&& has(tee[1], SignElementKind::RouteNumber, 19) && has(tee[1], SignElementKind::RouteNumber, 7)
			&& !has(tee[1], SignElementKind::PrefectureRouteNumber, 28),
			U"National crossing warrants advance on two lanes, with no straight arrow for a forbidden movement");

		Crossing branch{ 4 };
		const int access = branch.roads.splitEdgeAt(branch.incoming, 1120);
		context.expect(access >= 0, U"Local branch setup");
		if (access < 0) { return; }
		for (const int id : branch.roads.getNode(access)->edgeIds())
		{
			if (branch.roads.getEdge(id)->nodeB == branch.center) { branch.incoming = id; }
		}
		const int village = branch.roads.addNode({ 560, 0, -80 });
		branch.connect(access, village, 2, RoadType::LocalRoad);
		branch.roads.addNamedDestination(village, U"浜", U"Hama", 2);
		const auto ahead = GuideSign::DestinationRouter{ branch.roads }.ahead(*branch.roads.getEdge(branch.incoming), branch.center);
		context.expect(ahead.size() >= 2, U"Village is reachable from the junction");
		const auto signs = branch.signs();
		context.expect(signs.size() == 3 && branch.position(signs[2]).z < -80
			&& !signs[2].elements.any([](const SignElement& e) { return e.text == U"浜"; })
			&& signs[2].elements.any([](const SignElement& e) { return e.text == U"南町"; }),
			U"The confirmation omits a destination whose turn is already behind the driver");
	}

	/// @brief 実際の接続がない場所、生活道路、方向規制、直近の別の交差点を越えない。
	inline void exclusions(TestContext& context)
	{
		Crossing c{ 4 };
		const auto* incoming = c.roads.getEdge(c.incoming);
		const int south = incoming->nodeA;
		const int middle = c.roads.splitEdgeAt(c.incoming, incoming->length - 65);
		context.expect(middle >= 0, U"Short block setup");
		if (middle < 0) { return; }
		for (int id : c.roads.getNode(middle)->edgeIds())
		{
			if (c.roads.getEdge(id)->nodeB == c.center) { c.incoming = id; }
		}
		c.connect(middle, c.roads.addNode({ 900, 0, -65 }), 4);
		const auto dense = c.signs();
		context.expect(!dense.any([&](const auto& sign) { return sign.kind == GuideSignKind::Advance || sign.parentEdgeId != c.incoming; }),
			U"Advance never jumps the adjacent major junction");
		c.roads.clearNamedDestinations();
		context.expect(c.signs().empty(), U"No registered place means no board");
		const int isolated = c.roads.addNode({ 1, 12, 1500 });
		c.connect(isolated, c.roads.addNode({ 1, 12, -1200 }), 4);
		c.roads.addNamedDestination(isolated, U"高架上", U"", 0);
		const GuideSign::DestinationRouter disconnected{ c.roads };
		context.expect(disconnected.ahead(*c.roads.getEdge(c.straight), c.center).empty(), U"Overpass or nearest point cannot create a connection");
		c.roads.addNamedDestination(south, U"南", U"", 0);
		c.roads.getEdge(c.incoming)->roadType = RoadType::LocalRoad;
		context.expect(c.signs().empty(), U"Local road is not a guide approach");

		Crossing narrow{ 2 };
		for (auto& part : narrow.roads.getEdge(narrow.incoming)->parts)
		{
			if (part.type != RoadPartType::Roadbed) { continue; }
			part.offsetA_L = part.offsetB_L = -2.5f;
			part.offsetA_R = part.offsetB_R = 2.5f;
		}
		context.expect(narrow.signs().empty(), U"Nominal arterial class cannot force a narrow approach to carry guides");
		Crossing unnamed{ 4 };
		unnamed.roads.addRoute(RoadRouteKind::NationalRoute, U"国道99号", { unnamed.straight }, 0);
		const auto unnumbered = unnamed.signs();
		context.expect(!unnumbered.empty() && !unnumbered.front().elements.any([](const SignElement& e)
			{ return e.kind == SignElementKind::RouteNumber && e.posX == .5f; }), U"Unsigned road does not inherit a number from free text");
		unnamed.roads.getEdge(unnamed.incoming)->edgeState = EdgeState::Closed;
		context.expect(unnamed.signs().empty(), U"Closed approach has no boards");

		Crossing grade{ 2 };
		grade.roads.getEdge(grade.right)->useElevation = true;
		const auto connectedGrade = grade.signs();
		context.expect(connectedGrade.size() == 3 && connectedGrade[0].kind == GuideSignKind::DirectionArrow
			&& connectedGrade[1].kind == GuideSignKind::Advance, U"An actual connection with an elevated road merits a diagram");
		grade.roads.getEdge(grade.incoming)->tunnel = true;
		context.expect(grade.signs().empty(), U"No roadside pole inside a tunnel");

		Crossing signal{ 4 };
		const int joint = signal.roads.splitEdgeAt(signal.incoming, 955.f);
		context.expect(joint >= 0, U"Signal setup");
		if (joint < 0) { return; }
		signal.roads.getNode(joint)->signalPlacement = SignalPlacement{};
		for (const int id : signal.roads.getNode(joint)->edgeIds())
		{
			if (signal.roads.getEdge(id)->nodeB == signal.center) { signal.incoming = id; }
		}
		const auto signalBoards = signal.signs();
		context.expect(signalBoards.size() == 3, U"Look for a safe advance near the signal");
		if (signalBoards.size() == 3)
		{
			const auto& advance = signalBoards[1];
			const auto curve = signal.roads.getBezier(advance.parentEdgeId);
			const Vec3 foot = signal.position(advance) + tangentToRight(curve->tangentAt(signal.arc(advance))) * advance.lateralOffset;
			for (const int id : signal.roads.getNode(joint)->edgeIds())
			{
				const auto anchor = RoadGeometry::signalAnchor(*signal.roads.getEdge(id), *signal.roads.getBezier(id), joint, &signal.roads);
				context.expect(anchor && foot.distanceFrom(anchor->position) > 7.0, U"Guide pole clears the signal at the neighboring joint");
			}
		}

		Crossing oneWay{ 4 };
		for (auto& lane : oneWay.roads.getEdge(oneWay.right)->lanes) { lane.dir = LaneDir::Backward; }
		oneWay.roads.rebuildLaneConnections(oneWay.center);
		const auto restricted = oneWay.signs();
		context.expect(!restricted.empty() && !restricted.front().elements.any([](const auto& e) { return e.text == U"東町"; }),
			U"No wrong-way branch");
		const int north = oneWay.roads.getEdge(oneWay.straight)->nodeB;
		const int town = oneWay.roads.addNode({ 0, 0, 1650 });
		const int local = oneWay.connect(north, town, 2, RoadType::LocalRoad);
		oneWay.roads.clearNamedDestinations();
		oneWay.roads.addNamedDestination(town, U"港", U"Minato", 0);
		const auto route = GuideSign::DestinationRouter{ oneWay.roads }.ahead(*oneWay.roads.getEdge(oneWay.straight), oneWay.center);
		context.expect(route.size() == 1 && Abs(route.front().distance - 1650) < .1, U"Last local leg is counted along the road");
		oneWay.roads.getNode(north)->laneConnections.remove_if([&](const LaneConnection& move) { return move.toEdgeId == local; });
		context.expect(GuideSign::DestinationRouter{ oneWay.roads }.ahead(*oneWay.roads.getEdge(oneWay.straight), oneWay.center).empty(),
			U"A prohibited downstream transfer cannot be traversed");
	}
}
