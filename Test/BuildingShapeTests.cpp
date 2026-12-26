#include "TestCases.hpp"
#include "TestRunner.hpp"
#include "src/gen/FrontSetback.hpp"
#include "src/zone/Building.hpp"

namespace
{
	void testNarrowFrontages(TestContext& context)
	{
		const auto& settings = GenerationSettings::get();
		for (const auto& [type, ratio] : { std::pair{ BuildingType::Shop, settings.buildings_pairedRatio_Shop },
			std::pair{ BuildingType::Office, settings.buildings_pairedRatio_Office } })
		{
			constexpr int kSide = 100;
			int paired = 0, sameModel = 0;
			for (int gz = 0; gz < kSide; ++gz) for (int gx = 0; gx < kSide; ++gx)
			{
				const auto layout = buildingModelLayout(type, gx, gz);
				context.expect(layout.items[0].variant == buildingModelVariant(type, gx, gz), U"先頭の棟は保存データと同じモデルを使う");
				if (!layout.paired())
				{
					context.expect(layout.items[0].lateral == 0.0f && !layout.items[0].narrow, U"1棟の敷地は従来の位置と形を保つ");
					continue;
				}
				++paired;
				sameModel += layout.items[0].variant == layout.items[1].variant;
				const float half = pairedBuildingFrontage(type) * 0.5f, lot = buildingFootprintXZ(type) * 0.5f;
				context.expect(layout.items[0].lateral + half <= layout.items[1].lateral - half, U"2棟は重ならない");
				context.expect(layout.items[0].lateral - half >= -lot - 0.001f && layout.items[1].lateral + half <= lot + 0.001f, U"2棟は敷地の中に収まる");
			}
			context.expect(Abs(paired / static_cast<double>(kSide * kSide) - ratio) < 0.03, U"2棟に分ける割合は設定どおりになる");
			context.expect(sameModel * 50 < paired, U"隣り合う2棟はほとんど別のモデルになる");
			const float frontage = pairedBuildingFrontage(type);
			context.expect(InRange(frontage, 5.0f, 8.0f) && buildingFootprintXZ(type) / frontage > 1.6f, U"実測した中心街と同じく、間口より奥行が長い");
		}
		for (int gx = 0; gx < 200; ++gx)
		{
			const auto homes = buildingModelLayout(BuildingType::UrbanHousePair, gx, 7);
			context.expect(homes.paired() && homes.items[0].variant != homes.items[1].variant, U"狭小住宅は違う外観の2戸を並べる");
			const float back = homes.items[0].inward + (buildingFootprintXZ(BuildingType::UrbanHousePair) - kUrbanHouseApronDepth) * 0.5f;
			context.expect(Abs(back - buildingFootprintXZ(BuildingType::UrbanHousePair) * 0.5f) < 0.001f, U"狭小住宅は前に土間を残し、敷地の奥までに収まる");
		}
		for (const auto type : { BuildingType::Detached, BuildingType::MidApartment, BuildingType::PublicFacility, BuildingType::RoadsideConvenience })
		{
			for (int gx = 0; gx < 200; ++gx) { context.expect(!buildingModelLayout(type, gx, 7).paired(), U"店・事務所・狭小住宅のほかは1棟のまま"); }
		}
	}

	void testFrontSetbackDistribution(TestContext& context)
	{
		const auto& settings = GenerationSettings::get();
		Array<double> samples;
		for (uint32 hash = 0; hash < 10000; ++hash) { samples << FrontSetback::sample(hash * 7919u); }
		samples.sort();
		context.expect(samples.front() >= settings.development_minimumRoadSetback, U"道路との最低限の離隔を守る");
		context.expect(samples.back() <= settings.urbanFabric_localSetbackMaximum, U"最大の後退距離を超えない");
		context.expect(Abs(samples[2500] - settings.urbanFabric_localSetbackLowerQuartile) < 0.05, U"下位の四分位が設定と一致する");
		context.expect(Abs(samples[5000] - settings.urbanFabric_localSetbackMedian) < 0.05, U"中央値が設定と一致する");
		context.expect(Abs(samples[7500] - settings.urbanFabric_localSetbackUpperQuartile) < 0.05, U"上位の四分位が設定と一致する");
		context.expect(FrontSetback::sample(12345) == FrontSetback::sample(12345), U"同じ位置では同じ距離になる");
	}
}

void registerBuildingShapeTests(TestRunner& runner)
{
	runner.add(U"BuildingShape.NarrowFrontages", testNarrowFrontages);
	runner.add(U"BuildingShape.FrontSetbackDistribution", testFrontSetbackDistribution);
}
