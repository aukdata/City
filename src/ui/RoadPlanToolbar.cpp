#include "RoadPlanToolbar.hpp"
#include "ConstructionStatus.hpp"

namespace RoadPlanToolbar
{
	namespace
	{
		/// @brief 進行方向と車線数を道路の選択肢に示す。上が始点から終点へ進む向き。
		void drawLanes(Point center, int count, const ColorF& color)
		{
			for (int lane = 0; lane < count; ++lane)
			{
				const int x = center.x + (2 * lane - count + 1) * 4;
				const int sign = lane < (count + 1) / 2 ? -1 : 1;
				const Point tip{x, center.y + sign * 9};
				Line{Point{x, center.y - sign * 9}, tip}.draw(1.5, color);
				Line{tip, tip + Point{-3, -sign * 4}}.draw(1.5, color);
				Line{tip, tip + Point{3, -sign * 4}}.draw(1.5, color);
			}
		}
	}

	Action draw(const Font& font, const Font& bold, int width, const State& state)
	{
		Action action = Action::None;
		constexpr int kPad = 8;
		const int inner = width - 2 * kPad;
		const int half = (inner - 8) / 2;
		const int right = kPad + half + 8;
		const ColorF accent{0.45, 0.85, 0.96};
		const ColorF muted{0.69, 0.76, 0.81};
		const ColorF warning{1.0, 0.66, 0.48};
		const bool railway = state.preset >= 4;
		const bool ready = state.generated && state.valid && !state.dragging;
		const bool shortFunds = ready && state.cost > state.funds;
		const bool canBuild = ready && !shortFunds && !state.missingRoute;
		const auto button = [&](Rect rect, StringView label, Action value, bool enabled = true, bool selected = false)
		{
			const bool hover = enabled && rect.mouseOver();
			const bool primary = enabled && (value == Action::Construct || (value == Action::Generate && !state.generated));
			const ColorF fill = !enabled ? ColorF{0.12, 0.14, 0.17}
				: primary ? ColorF{0.10, 0.43, 0.49} : selected ? ColorF{0.13, 0.30, 0.38} : ColorF{0.17, 0.21, 0.26};
			rect.rounded(5).draw(fill);
			if (selected || hover) { rect.rounded(5).drawFrame(1, hover ? ColorF{0.95} : accent); }
			if (hover)
			{
				Cursor::RequestStyle(CursorStyle::Hand);
				rect.rounded(5).draw(value == Action::Clear ? ColorF{1.0, 0.33, 0.20, 0.22} : ColorF{1.0, 0.09});
				if (MouseL.down()) { action = value; }
			}
			if (!label.isEmpty()) { (primary ? bold : font)(label).drawAt(rect.center(), enabled ? ColorF{0.97} : ColorF{0.54}); }
		};

		bold(railway ? U"1   軌道を選ぶ" : U"1   道路を選ぶ").draw(kPad, 4, accent);
		font(U"幅員 {:.1f} m"_fmt(state.width)).draw(Arg::topRight = Point{width - 104, 4}, muted);
		button({width - 92, 0, 84, 28}, railway ? U"道路へ" : U"鉄道へ", railway ? Action::Local : Action::RailBallast);
		constexpr StringView names[] = {U"生活道路", U"サブ幹線", U"幹線道路", U"一方通行", U"複線・バラスト", U"複線・スラブ", U"軌道併設道路"};
		constexpr StringView details[] = {U"2車線  30 km/h", U"2車線  40 km/h", U"4車線  50 km/h", U"1車線  30 km/h", U"上下線  80 km/h", U"上下線  80 km/h", U"車道＋複線  40 km/h"};
		for (int i = 0; i < (railway ? 3 : 4); ++i)
		{
			const int preset = i + (railway ? 4 : 0);
			const Rect rect{i % 2 ? right : kPad, 34 + (i / 2) * 54, half, 48};
			const bool selected = state.preset == preset;
			button(rect, U"", static_cast<Action>(static_cast<int>(Action::Local) + preset), true, selected);
			if (!railway)
			{
				drawLanes(rect.pos + Point{25, 24}, preset == 2 ? 4 : (preset == 3 ? 1 : 2), selected ? accent : muted);
			}
			const int x = rect.x + (railway ? 10 : 48);
			bold(names[preset]).draw(x, rect.y + 3, ColorF{0.96});
			font(details[preset]).draw(x, rect.y + 24, selected ? ColorF{0.81, 0.94, 0.98} : muted);
		}

		bold(U"2   経路を作る").draw(kPad, 146, accent);
		const StringView step = state.dragging ? U"離して位置を確定" : state.points == 0 ? U"始点をクリック"
			: state.points == 1 ? U"終点をクリック" : !state.generated ? U"「経路生成」を押す" : U"点・線をドラッグで調整";
		font(step).draw(Arg::topRight = Point{width - kPad, 146}, ColorF{0.93});
		button({kPad, 171, half, 34}, state.generated ? U"経路を再生成" : U"経路生成", Action::Generate, state.points >= 2 && !state.dragging);
		const bool snap = state.snapping && !state.altHeld;
		button({right, 171, half, 34}, !state.snapping ? U"自動吸着  OFF" : snap ? U"自動吸着  ON" : U"自動吸着  一時停止", Action::Snap, true, snap);
		const int undoWidth = (half - 6) / 2;
		button({kPad, 211, undoWidth, 32}, U"戻す", Action::Undo, state.canUndo);
		button({kPad + undoWidth + 6, 211, undoWidth, 32}, U"やり直す", Action::Redo, state.canRedo);
		button({right, 211, 36, 32}, U"−", Action::Lower, state.elevation > -100);
		button({right + 40, 211, half - 80, 32}, state.elevation == 0 ? U"地表  0 m" : U"{:+.0f} m"_fmt(state.elevation), Action::Ground, state.elevation != 0);
		button({right + half - 36, 211, 36, 32}, U"＋", Action::Raise, state.elevation < 100);
		font(!state.generated && state.points >= 2 ? U"Shift＋クリックで延長" : U"右クリックで戻す").draw(kPad, 248, muted);
		font(state.elevation == 0 ? U"Alt で吸着を一時解除" : U"高さを押すと地表へ").draw(Arg::topRight = Point{width - kPad, 248}, muted);

		bold(U"3   見積もりと着工").draw(kPad, 278, accent);
		if (ready)
		{
			font(U"工期 {}（標準速度）"_fmt(ConstructionStatus::durationLabel(state.constructionSeconds))).draw(Arg::topRight = Point{width - kPad, 278}, muted);
			font(U"延長 {:.0f} m"_fmt(state.length)).draw(kPad, 304, ColorF{0.93});
			bold(U"概算 {:.2f} 億円"_fmt(state.cost)).draw(Arg::topRight = Point{width - kPad, 304}, shortFunds ? warning : ColorF{0.96});
		}
		else
		{
			font(state.generated ? U"経路の調整後に見積もりを更新" : U"経路生成後に延長・費用・工期を表示").draw(kPad, 304, muted);
		}

		const bool missingRoute = ready && state.missingRoute;
		const bool alert = state.error || shortFunds || missingRoute;
		String status = state.message;
		if (missingRoute) { status = U"下の一覧で追加先の路線を選んでください"; }
		else if (shortFunds) { status = U"資金不足　あと {:.2f} 億円必要です"_fmt(Ceil((state.cost - state.funds) * 100) / 100); }
		else if (status.isEmpty() && ready)
		{
			status = IsFinite(state.funds) ? U"着工後の残高  {:.2f} 億円"_fmt(state.funds - state.cost) : U"サンドボックスでは支払い不要";
		}
		else if (status.isEmpty() && state.preset == 3) { status = U"一方通行は始点から終点へ進みます"; }
		else if (status.isEmpty()) { status = U"高さは − / ＋ または PgUp / PgDn で調整"; }
		Rect{kPad, 331, inner, 46}.rounded(4).draw(alert ? ColorF{0.25, 0.17, 0.15} : ColorF{0.12, 0.17, 0.21});
		const double textSize = 14.0 * Min(1.0, (inner - 16.0) / Max(1.0, font(status).region().w));
		font(status).draw(textSize, kPad + 8, 334, alert ? warning : ColorF{0.88});
		const StringView tip = ready ? U"着工時に用地内の建物・敷地を撤去"
			: !state.generated && state.points >= 2 ? U"Shift＋経路生成で始終点の高低差を均等配分"
			: U"Ctrl+Z で戻す　Ctrl+Y でやり直す";
		font(tip).draw(kPad + 8, 355, muted);
		button({kPad, 385, inner - 116, 40}, U"確定して着工   Enter", Action::Construct, canBuild);
		button({width - kPad - 108, 385, 108, 40}, U"破棄   Esc", Action::Clear, state.points > 0);
		return action;
	}
}
