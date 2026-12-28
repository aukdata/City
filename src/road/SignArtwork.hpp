#pragma once
#include "RoadTypes.hpp"

/// @brief reference/ks084812_INDEX.md: 202, 323 and 326. Draw once into cached sign textures.
namespace SignArtwork
{
	inline bool wide(RoadSignType type) { return type==RoadSignType::RoadName || type==RoadSignType::Municipality || type==RoadSignType::ClimbingLane; }
	inline bool dynamic(RoadSignType type)
	{
		return type==RoadSignType::SpeedLimit || type==RoadSignType::OneWay || type==RoadSignType::CurveWarning
			|| type==RoadSignType::DirectionalRestriction || type==RoadSignType::NationalRoute
			|| type==RoadSignType::PrefectureRoute || type==RoadSignType::SteepGrade || type==RoadSignType::NarrowRoad || type==RoadSignType::LaneReduction || wide(type);
	}
	/// @brief 板の寸法 [m]。標識令の基準寸法を、一般道で使われる 1.3〜1.5 倍に拡大した大きさ。
	inline Vec2 boardSize(RoadSignType type)
	{
		switch (type)
		{
		case RoadSignType::Municipality: return {1.35,.90};
		case RoadSignType::RoadName: return {1.20,.36};      // 119-A: 80×24cm
		case RoadSignType::ClimbingLane: return {1.60,.60};  // 117の2-A: 160×60cm
		case RoadSignType::OneWay: return {.46,.90};
		case RoadSignType::PrefectureRoute:
		case RoadSignType::NationalRoute:
		case RoadSignType::SpeedLimit:
		case RoadSignType::NoEntry:
		case RoadSignType::DirectionalRestriction: return {.60,.60};
		case RoadSignType::Stop:
		case RoadSignType::Yield: return {.80,.70};
		default: return {.90,.90};
		}
	}
	/// @brief 板と同じ縦横比の画像。文字がつぶれないよう高さをそろえる。
	inline Size textureSize(RoadSignType type)
	{
		const Vec2 board=boardSize(type);
		return wide(type) ? Size{static_cast<int32>(Round(256*board.x/board.y)),256} : Size{256,256};
	}
	inline String textureKey(RoadSignType type,int value,StringView label) { return U"{}:{}:{}"_fmt(static_cast<int>(type),value,label); }
	inline int key(RoadSignType type,int value) { return static_cast<int>(type)*1000+value; }
	/// @param linearTarget 描画先が sRGB 形式で、渡した色が線形値として扱われる場合は true。
	inline void draw(RoadSignType type,int value,const Font& font,StringView label=U"",bool linearTarget=false)
	{
		const auto tone=[linearTarget](const Color& color) { return linearTarget ? ColorF{color}.removeSRGBCurve() : ColorF{color}; };
		const ColorF blue=tone(Color{20,62,142}),red=tone(Color{202,28,44}),yellow=tone(Color{255,199,25});
		const Vec2 canvas=textureSize(type);
		const auto line=[&](StringView text,Vec2 centre,double height,double widest,const ColorF& ink)
		{
			const double size=Min(height,widest/Max(1.0,font(text).region().w)*font.fontSize());
			const ScopedRenderStates2D textBlend{BlendState::Default2D};
			// 標識の文字は太い角ゴシック。基準の書体を少しずつずらして重ね、線を太らせる。
			for (const Vec2 shift : {Vec2{-1,0},Vec2{1,0},Vec2{0,-1},Vec2{0,1},Vec2{0,0}}) { font(text).drawAt(size,centre+shift*(size*.014),ink); }
		};
		if (type==RoadSignType::ClimbingLane)
		{
			// 登坂車線（117の2-A）: 青地に白文字、右端に車線が分かれる矢印。
			RectF{0,0,canvas}.draw(blue);
			RoundRect{8,8,canvas.x-16,canvas.y-16,18}.drawFrame(6,0,Palette::White);
			line(U"登坂車線",{canvas.x*.40,100},112,canvas.x*.66,Palette::White);
			line(U"SLOWER TRAFFIC",{canvas.x*.40,196},54,canvas.x*.66,Palette::White);
			const double right=canvas.x*.90,left=canvas.x*.80;
			Line{right,214,right,44}.draw(15,Palette::White);
			Line{right-10,204,left,150}.draw(13,Palette::White);
			Line{left,152,left,52}.drawArrow(15,Vec2{42,40},Palette::White);
		}
		else if (type==RoadSignType::Municipality)
		{
			// 市町村（101）: 白地に青の文字と縁。日本語の下にローマ字を添える。
			RectF{0,0,canvas}.draw(Palette::White);
			RoundRect{10,10,canvas.x-20,canvas.y-20,20}.drawFrame(7,0,blue);
			const auto names=String{label}.split(U'\n');
			const bool reading=names.size()>1 && !names[1].isEmpty();
			line(names.isEmpty() ? String{} : names[0],{canvas.x*.5,reading ? 100.0 : 128.0},112,canvas.x-64,blue);
			if (reading) { line(names[1],{canvas.x*.5,194},54,canvas.x-64,blue); }
		}
		else if (type==RoadSignType::RoadName)
		{
			// 道路の通称名（119-A）: 白地に青文字、道の先を指す青い矢じり。
			RectF{0,0,canvas}.draw(Palette::White);
			RoundRect{10,10,canvas.x-20,canvas.y-20,16}.drawFrame(8,0,blue);
			RectF{22,22,32,canvas.y-44}.draw(blue);
			Triangle{Vec2{canvas.x-92,24},Vec2{canvas.x-24,canvas.y*.5},Vec2{canvas.x-92,canvas.y-24}}.draw(blue);
			line(label,{canvas.x*.5-16,canvas.y*.5},128,canvas.x-190,blue);
		}
		else if (type==RoadSignType::NationalRoute || type==RoadSignType::PrefectureRoute)
		{
			const Polygon board=type==RoadSignType::NationalRoute
				? Polygon{Array<Vec2>{{36,22},{220,22},{244,75},{181,218},{128,246},{75,218},{12,75}}}
				: Polygon{Array<Vec2>{{69,10},{187,10},{247,128},{187,246},{69,246},{9,128}}};
			board.draw(blue).drawFrame(7,Palette::White);
			const bool national=type==RoadSignType::NationalRoute;
			line(national ? U"国道" : U"県道",{128,national ? 54.0 : 52.0},42,96,Palette::White);
			line(Format(value),{128,national ? 120.0 : 138.0},national ? 92 : 104,national ? 150 : 176,Palette::White);
			if (national) { line(U"ROUTE",{128,186},34,84,Palette::White); }
		}
		else if (type==RoadSignType::DirectionalRestriction)
		{
			Circle{128,128,123}.draw(blue).drawFrame(5,Palette::White);
			Line{128,209,128,119}.draw(20,Palette::White);
			if (value&1) { Line{128,140,128,64}.drawArrow(20,Vec2{42,38},Palette::White); }
			if (value&2) { Line{128,126,48,126}.drawArrow(20,Vec2{42,38},Palette::White); }
			if (value&4) { Line{128,126,208,126}.drawArrow(20,Vec2{42,38},Palette::White); }
			if (value&8) { Line{128,109,188,109}.draw(16,Palette::White); Line{188,109,188,192}.drawArrow(16,Vec2{30,30},Palette::White); }
		}
		else if (type==RoadSignType::SteepGrade || type==RoadSignType::NarrowRoad || type==RoadSignType::LaneReduction)
		{
			Quad{Vec2{128,3},Vec2{253,128},Vec2{128,253},Vec2{3,128}}.draw(yellow).drawFrame(7,Palette::Black);
			if (type==RoadSignType::SteepGrade)
			{
				Triangle{Vec2{61,170},Vec2{197,170},Vec2{value>0 ? 197.0 : 61.0,108}}.draw(Palette::Black);
				const ScopedRenderStates2D textBlend{BlendState::Default2D};
				font(U"{}%"_fmt(Abs(value))).drawAt(46,Vec2{128,95},Palette::Black);
			}
			else if (type==RoadSignType::LaneReduction)
			{
				// 左側の付加車線が右の車線へ合流する。
				Line{158,200,158,58}.draw(15,Palette::Black);
				Line{98,200,98,142}.draw(15,Palette::Black);
				Line{98,142,146,94}.draw(15,Palette::Black);
			}
			else
			{
				for (int side:{-1,1}) { Line{128+side*48.0,193,128+side*48.0,143}.draw(15,Palette::Black); Line{128+side*48.0,143,128+side*22.0,103}.draw(15,Palette::Black); Line{128+side*22.0,103,128+side*22.0,61}.draw(15,Palette::Black); }
			}
		}
		else if (type==RoadSignType::SpeedLimit)
		{
			Circle{128,128,124}.draw(Palette::White); Circle{128,128,111}.drawFrame(14,0,red);
			line(Format(value),{128,126},value>=100 ? 108 : 132,172,blue);
		}
		else if (type==RoadSignType::OneWay)
		{
			RectF{5,5,246,246}.draw(Palette::White); RectF{13,13,230,230}.draw(blue);
			Line{128,212,128,76}.draw(37,Palette::White);
			Triangle{Vec2{56,102},Vec2{128,36},Vec2{200,102}}.draw(Palette::White);
		}
		else if (type==RoadSignType::CurveWarning)
		{
			const Quad diamond{Vec2{128,3},Vec2{253,128},Vec2{128,253},Vec2{3,128}};
			diamond.draw(yellow); diamond.drawFrame(7,Palette::Black);
			const double direction=value==1 ? -1.0 : 1.0;
			// reference/06 ... (202): 曲線の先端へ向いた矢印。左は右図形の鏡像。
			const auto point=[&](double x,double y) { return Vec2{128+direction*(x-128),y}; };
			Bezier3{point(98,191),point(98,130),point(107,113),point(165,87)}.draw(LineStyle::RoundCap,20,Palette::Black);
			Triangle{point(184,80),point(151,68),point(164,112)}.draw(Palette::Black);
		}
	}
}
