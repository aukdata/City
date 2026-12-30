#pragma once
#include <Siv3D.hpp>

/// @brief 道路計画パネルの状態と入力。Test と本体で同じ表示を使う。
namespace RoadPlanToolbar
{
	enum class Action : uint8
	{
		None, Local, Collector, Arterial, OneWay, RailBallast, RailSlab, Tram,
		Generate, Snap, Undo, Redo, Lower, Ground, Raise, Construct, Clear
	};

	struct State
	{
		int preset = 0;
		size_t points = 0;
		bool valid = false, canUndo = false, canRedo = false;
		bool generated = false, snapping = true;
		bool altHeld = false, dragging = false, missingRoute = false;
		double elevation = 0;
		double width = 7.14, length = 0, cost = 0, funds = 0;
		double constructionSeconds = 0;
		String message;
		bool error = false;

		/// @brief 編集が終わり、見積もりを表示できる状態か。
		bool ready() const { return generated && valid && !dragging; }
		/// @brief 現在の見積もりに対して資金が不足しているか。
		bool shortFunds() const { return ready() && cost > funds; }
		/// @brief 着工ボタンと Enter の共通条件。
		bool canBuild() const { return ready() && !missingRoute && !shortFunds(); }
		/// @brief 下書きのエラーを保持したまま、現在の路線選択・残高を反映する。
		String statusText() const;
	};

	inline constexpr int kHeight = 426;
	/// @brief 道路種別、経路の編集、着工の操作を描画し、このフレームの選択を返す。
	Action draw(const Font& font, const Font& bold, int width, const State& state);
}
