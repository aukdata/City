#pragma once
#include "../world/LandPlot.hpp"

/// @brief Shared parcel information layout, previewed by the Test application.
namespace LandParcelPanel
{
	inline void draw(const Font& font,const LandPatch& patch,Vec2 origin)
	{
		const s3d::Polygon shape=LandPlot::shape(patch);
		font(LandPlot::name(patch)).draw(18,origin,Palette::White);
		font(U"面積: {:.0f} m²"_fmt(shape.area())).draw(14,origin+Vec2{0,34},Palette::White);
		const Vec2 center=shape.boundingRect().center();
		font(U"位置: {:.0f}, {:.0f}"_fmt(center.x,center.y)).draw(14,origin+Vec2{0,58},Palette::White);
		font(patch.sourceParcelKey>=0 ? U"建物に付属する敷地"
			: patch.type==LandPatchType::ServiceCourt ? U"店舗の裏庭・設備用地"
			: patch.type==LandPatchType::CycleParking ? U"駅の屋根付き駐輪場"
			: patch.type==LandPatchType::GardenSoil ? U"緑地"
			: patch.type==LandPatchType::OpenParking ? U"時間貸しの駐車場"
			: (patch.type==LandPatchType::FarmTrack || patch.type==LandPatchType::IrrigationDitch) ? U"農地のアクセス・水利施設" : U"農地の区画").draw(14,origin+Vec2{0,82},ColorF{.72,.82,.72});
	}
}
