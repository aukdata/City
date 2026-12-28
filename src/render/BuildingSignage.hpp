#pragma once
#include <Siv3D.hpp>
#include "../zone/Building.hpp"

/// @brief 店・ビルの看板。1枚の画像 (scripts/build_sign_atlas.py) を参照する面だけで作り、チャンクごとに1回で描く。
/// @details 座標は FrontageGeometry と同じく、道路側が -Z、道路に沿う方向が X のメートル単位。
///   寸法は屋外広告物条例の一般的な基準（歩道上の袖看板は下端 3m 以上・出幅 1.2m 以下、屋上広告は建物の高さの 2/3 以下）に収める。
namespace BuildingSignage
{
	inline constexpr int kMaterial = 149;       ///< 建物に付く看板と自立看板。遠くからも見える。
	inline constexpr int kStreetMaterial = 150; ///< のぼり旗・立て看板。近くのチャンクだけで描く。
	inline constexpr uint32 kShops = 48, kAds = 16;
	inline constexpr float kMaxProjection = 1.2f, kMinClearance = 3.0f;

	/// @brief 模型ごとの取り付け位置 [モデル m]。TOML の値をそのまま持つ（X は OBJ の向き）。
	struct Mount
	{
		Optional<std::array<float, 5>> sign;   ///< 無地の看板 [中心 x, y, z, 幅, 高さ]
		Optional<std::array<float, 4>> sleeve; ///< 袖看板 [x, 下端, 上端, 壁面 z]
		Optional<std::array<float, 3>> roof;   ///< 屋上 [高さ, z, 使える幅]
		bool any() const { return sign || sleeve || roof; }

		static Mount read(const TOMLReader& toml)
		{
			const auto numbers = [&](const String& name, auto& output)
			{
				if (!toml[name].isArray()) { return; }
				typename std::remove_reference_t<decltype(output)>::value_type values{};
				size_t index = 0;
				for (const auto& value : toml[name].arrayView())
				{
					if (index < values.size()) { values[index++] = value.template getOr<float>(0.0f); }
				}
				if (index == values.size()) { output = values; }
			};
			Mount mount;
			numbers(U"sign_m", mount.sign);
			numbers(U"sleeve_m", mount.sleeve);
			numbers(U"roof_sign_m", mount.roof);
			return mount;
		}
	};

	struct Site
	{
		BuildingType type = BuildingType::Shop;
		Float3 scale{ 1, 1, 1 };
		float width = 0;       ///< 棟の幅 [m]
		float front = 0;       ///< 道路側の壁面 z [m]
		uint32 hash = 0;       ///< 位置だけで決まる値
		bool roadside = false; ///< まわりに店の少ない沿道店。ポール看板とのぼり旗を立てる。
	};

	/// @brief 画像内の区画 [px]。scripts/build_sign_atlas.py と一致させる。
	namespace Atlas
	{
		inline constexpr float kWidth = 4096, kHeight = 3072, kBlockW = 512, kBlockH = 384;
		inline RectF cell(uint32 block, float x, float y, float w, float h, float inset = 2)
		{
			const float left = (block % 8) * kBlockW + x + inset, top = (block / 8) * kBlockH + y + inset;
			return RectF{ left / kWidth, top / kHeight, (w - inset * 2) / kWidth, (h - inset * 2) / kHeight };
		}
		inline RectF sleeve(uint32 shop) { return cell(shop, 0, 0, 96, 384); }
		inline RectF name(uint32 shop) { return cell(shop, 96, 0, 416, 104); }
		inline RectF tagline(uint32 shop) { return cell(shop, 96, 104, 416, 64); }
		inline RectF square(uint32 shop) { return cell(shop, 96, 168, 216, 216); }
		inline RectF flag(uint32 shop) { return cell(shop, 312, 168, 72, 216); }
		inline RectF stand(uint32 shop) { return cell(shop, 384, 168, 128, 216); }
		/// @brief 店名の区画の隅。文字のない地色。
		inline RectF ground(uint32 shop) { return cell(shop, 98, 2, 8, 8, 1); }
		inline RectF advert(uint32 index) { return cell(kShops + index, 0, 0, 512, 256); }
		inline RectF plate(uint32 number, float inset = 2) { return cell(kShops + number / 4, (number % 4) * 128.0f, 256, 128, 128, inset); }
		enum Paint : uint32 { Steel, Dark, White, LightGrey, Wood, Panel, Blue, Red };
		inline RectF paint(Paint paint) { return plate(paint, 40); }
		enum Plate : uint32 { ParkingYellow = 8, ParkingBlue, ParkingGreen, MonthlyParking, TenantWanted, CustomerParking };
	}

	/// @brief 局所座標で面を積み、最後に置き場所へ動かす。
	class Builder
	{
	public:
		explicit Builder(MeshData& mesh) : m_mesh(mesh), m_first(mesh.vertices.size()) {}

		/// @brief 表から見て右が right、上が +Y の四角形。
		void face(const Float3& centre, const Float3& normal, float width, float height, const RectF& uv, const Float3& up = { 0, 1, 0 })
		{
			const Float3 right = up.cross(-normal) * (width * .5f), rise = up * (height * .5f);
			const uint32 base = static_cast<uint32>(m_mesh.vertices.size());
			const Float2 from{ uv.tl() }, to{ uv.br() };
			m_mesh.vertices << Vertex3D{ centre - right - rise, normal, { from.x, to.y } } << Vertex3D{ centre - right + rise, normal, from }
				<< Vertex3D{ centre + right + rise, normal, { to.x, from.y } } << Vertex3D{ centre + right - rise, normal, to };
			m_mesh.indices << TriangleIndex32{ base, base + 1, base + 2 } << TriangleIndex32{ base, base + 2, base + 3 };
		}
		void box(const Float3& centre, const Float3& size, const RectF& uv)
		{
			for (const float side : { -1.0f, 1.0f })
			{
				face(centre + Float3{ side * size.x * .5f, 0, 0 }, { side, 0, 0 }, size.z, size.y, uv);
				face(centre + Float3{ 0, 0, side * size.z * .5f }, { 0, 0, side }, size.x, size.y, uv);
				face(centre + Float3{ 0, side * size.y * .5f, 0 }, { 0, side, 0 }, size.x, size.z, uv, { 0, 0, 1 });
			}
		}
		/// @brief 道路を走る人に向けて、±X の両面に絵を貼った薄い板。
		void sidePanel(const Float3& centre, float depth, float height, float thickness, const RectF& picture, const RectF& edge)
		{
			box(centre, { thickness, height, depth }, edge);
			for (const float side : { -1.0f, 1.0f }) { face(centre + Float3{ side * (thickness * .5f + .012f), 0, 0 }, { side, 0, 0 }, depth, height, picture); }
		}
		void place(const Float3& position, float angle)
		{
			const Mat4x4 rotation = Mat4x4::RotateY(-angle), transform = rotation.translated(position);
			for (size_t index = m_first; index < m_mesh.vertices.size(); ++index)
			{
				auto& vertex = m_mesh.vertices[index];
				vertex.pos = transform.transformPoint(vertex.pos);
				vertex.normal = rotation.transformPoint(vertex.normal);
			}
			m_first = m_mesh.vertices.size();
		}
	private:
		MeshData& m_mesh;
		size_t m_first;
	};

	/// @brief 位置ごとの値から、用途の違う独立した値を取り出す。
	inline uint32 pick(uint32 hash, uint32 purpose)
	{
		uint32 value = hash ^ (purpose * 2654435761u);
		value = (value ^ (value >> 15)) * 2246822519u;
		value = (value ^ (value >> 13)) * 3266489917u;
		return value ^ (value >> 16);
	}
	inline bool chance(uint32 hash, uint32 purpose, uint32 percent) { return pick(hash, purpose) % 100 < percent; }

	/// @brief 1階の店。事務所ビルには飲食・娯楽より、医院・塾・銀行などを多く入れる。
	inline uint32 groundShop(const Site& site)
	{
		constexpr uint32 kServices = 26; // これより後ろは医院・教室・サービス・事務所。
		if (site.type == BuildingType::Shop) { return pick(site.hash, 1) % (site.roadside ? kServices : 43u); }
		return chance(site.hash, 2, 70) ? kServices + pick(site.hash, 1) % (kShops - kServices) : pick(site.hash, 1) % kServices;
	}

	/// @brief 店先の横長の看板。地色を板いっぱいに敷き、店名と業種の文字を縦横比を保って載せる。
	inline void fascia(Builder& builder, const std::array<float, 5>& sign, const Float3& scale, uint32 shop, bool nameFirst)
	{
		constexpr float kNameAspect = 4.0f, kTaglineAspect = 6.5f, kLift = .03f;
		// 描画時の半回転で、模型の左右は OBJ と逆になる。
		const Float3 centre = Float3{ -sign[0], sign[1], sign[2] } * scale;
		const float width = sign[3] * scale.x, height = sign[4] * scale.y;
		builder.face(centre - Float3{ 0, 0, kLift }, { 0, 0, -1 }, width, height, Atlas::ground(shop));
		const float nameHeight = Min(height * .96f, width * .98f / kNameAspect), nameWidth = nameHeight * kNameAspect;
		const float taglineHeight = Min(height * .52f, (width - nameWidth) * .92f / kTaglineAspect);
		// 余白が狭いときは店名だけを中央に置く。
		const bool both = taglineHeight > .22f;
		const float gap = both ? Min(.5f, (width - nameWidth - taglineHeight * kTaglineAspect) / 3) : 0;
		const float side = nameFirst ? -1.0f : 1.0f;
		const float nameX = both ? side * (width * .5f - gap - nameWidth * .5f) : 0;
		builder.face(centre + Float3{ nameX, 0, -kLift * 1.6f }, { 0, 0, -1 }, nameWidth, nameHeight, Atlas::name(shop));
		if (both)
		{
			const float taglineWidth = taglineHeight * kTaglineAspect;
			builder.face(centre + Float3{ -side * (width * .5f - gap - taglineWidth * .5f), 0, -kLift * 1.6f }, { 0, 0, -1 }, taglineWidth, taglineHeight, Atlas::tagline(shop));
		}
	}

	/// @brief 壁から道路側へ張り出す袖看板。上階の店が並ぶ雑居ビル型と、1店だけの縦長・四角の3通り。
	inline void sleeve(Builder& builder, const Site& site, const std::array<float, 4>& mount, uint32 shop)
	{
		const float x = -mount[0] * site.scale.x, wall = mount[3] * site.scale.z;
		const float low = Max(kMinClearance, mount[1] * site.scale.y), room = mount[2] * site.scale.y - low;
		constexpr float kGap = .14f, kThickness = .24f;
		if (room < .8f) { return; }
		const RectF steel = Atlas::paint(Atlas::Steel);
		const auto bracket = [&](float y, float depth) { builder.box({ x, y, wall + .12f - depth * .5f }, { .07f, .07f, depth }, steel); };
		const bool tenants = room >= 5.5f && chance(site.hash, 3, 62);
		if (tenants)
		{
			// 階ごとに1枚。空き階はテナント募集か無地になる。
			const float plate = static_cast<float>(.86 + pick(site.hash, 4) % 3 * .07);
			const int storeys = static_cast<int>(room / (plate + .04f)), wanted = 3 + static_cast<int>(pick(site.hash, 5) % 5);
			const int count = Min(storeys, wanted);
			const float height = count * (plate + .04f) + .06f, z = wall - kGap - plate * .5f, base = low + Min(room - height, .6f);
			builder.box({ x, base + height * .5f, z }, { kThickness, height, plate + .08f }, Atlas::paint(pick(site.hash, 6) % 2 ? Atlas::White : Atlas::Steel));
			for (int floor = 0; floor < count; ++floor)
			{
				const uint32 tenant = floor == 0 ? shop : (shop + 7 + pick(site.hash, 20 + floor) % 37) % kShops;
				const uint32 state = pick(site.hash, 40 + floor) % 100;
				const RectF picture = floor > 0 && state < 9 ? Atlas::plate(Atlas::TenantWanted) : floor > 0 && state < 17 ? Atlas::paint(Atlas::White) : Atlas::square(tenant);
				const float y = base + .05f + plate * .5f + floor * (plate + .04f);
				for (const float side : { -1.0f, 1.0f }) { builder.face({ x + side * (kThickness * .5f + .012f), y, z }, { side, 0, 0 }, plate, plate, picture); }
			}
			for (float y = base + .5f; y < base + height; y += 2.6f) { bracket(y, kGap + .2f); }
			return;
		}
		if (room >= 2.4f)
		{
			// 画像は 1:4。壁の高さに合わせて幅も変え、文字をつぶさない。
			const float height = Min({ room, 4.2f, 2.6f + pick(site.hash, 7) % 5 * .5f }), depth = height * .25f;
			const float y = low + Min(room - height, .8f) + height * .5f;
			builder.sidePanel({ x, y, wall - kGap - depth * .5f }, depth, height, kThickness, Atlas::sleeve(shop), Atlas::ground(shop));
			bracket(y - height * .32f, kGap + .2f); bracket(y + height * .32f, kGap + .2f);
			return;
		}
		const float size = Min(.9f, room);
		builder.sidePanel({ x, low + size * .5f, wall - kGap - size * .5f }, size, size, .18f, Atlas::square(shop), Atlas::ground(shop));
		bracket(low + size * .5f, kGap + .2f);
	}

	/// @brief 屋上の広告板。表は道路側、裏は骨組みと無地の板。
	inline void rooftop(Builder& builder, const Site& site, const std::array<float, 3>& mount)
	{
		const float roof = mount[0] * site.scale.y, z = mount[1] * site.scale.z;
		const float height = Clamp(Min(roof * .24f, mount[2] * site.scale.x * .5f), 2.2f, 4.6f), width = height * 2;
		const float bottom = roof + 1.2f, centre = bottom + height * .5f;
		const RectF steel = Atlas::paint(Atlas::Steel);
		builder.box({ 0, centre, z }, { width, height, .16f }, Atlas::paint(Atlas::LightGrey));
		builder.face({ 0, centre, z - .10f }, { 0, 0, -1 }, width, height, Atlas::advert(pick(site.hash, 9) % kAds));
		const int posts = Max(2, static_cast<int>(width / 2.4f));
		for (int post = 0; post <= posts; ++post)
		{
			const float x = (post / static_cast<float>(posts) - .5f) * (width - .4f);
			builder.box({ x, roof + (height + 1.2f) * .5f, z + .18f }, { .11f, height + 1.2f, .11f }, steel);
			builder.box({ x, roof + (height * .6f) * .5f, z + 1.3f }, { .09f, height * .6f, .09f }, steel);
			builder.box({ x, roof + height * .6f, z + .74f }, { .07f, .07f, 1.1f }, steel);
		}
		builder.box({ 0, roof + .7f, z + .18f }, { width - .3f, .09f, .09f }, steel);
	}

	/// @brief 駐車場のある沿道店のポール看板。走る車から読めるよう、板を道路と直角に向ける。
	inline void pole(Builder& builder, const Site& site, uint32 shop)
	{
		const float size = 2.0f + pick(site.hash, 10) % 3 * .3f, height = 7.0f + pick(site.hash, 11) % 4 * .7f;
		const float x = site.width * .5f + .75f, z = site.front + .35f;
		builder.box({ x, (height - .2f) * .5f, z }, { .30f, height - .2f, .30f }, Atlas::paint(Atlas::Steel));
		builder.sidePanel({ x, height - size * .5f, z }, size, size, .42f, Atlas::square(shop), Atlas::ground(shop));
		builder.sidePanel({ x, height - size - .08f - size * .5f * .5f, z }, size, size * .5f, .36f, Atlas::name(shop), Atlas::ground(shop));
		builder.sidePanel({ x, height - size * 1.5f - .7f, z }, 1.0f, 1.0f, .34f, Atlas::plate(Atlas::CustomerParking), Atlas::paint(Atlas::Blue));
	}

	/// @brief のぼり旗。竿の片側に布を垂らし、両面に同じ文字を出す。
	inline void flags(Builder& builder, const Site& site, uint32 shop, int count)
	{
		const RectF steel = Atlas::paint(Atlas::White);
		for (int index = 0; index < count; ++index)
		{
			const float x = site.width * .5f - .5f - index * 1.15f, z = site.front - 1.15f;
			builder.box({ x, 1.3f, z }, { .035f, 2.6f, .035f }, steel);
			builder.box({ x - .28f, 2.52f, z }, { .56f, .025f, .025f }, steel);
			for (const float side : { -1.0f, 1.0f }) { builder.face({ x - .31f, 1.65f, z + side * .006f }, { 0, 0, side }, .56f, 1.70f, Atlas::flag(shop)); }
		}
	}

	/// @brief 店先に置く立て看板。歩く人に向ける。
	inline void stand(Builder& builder, const Site& site, uint32 shop)
	{
		const float x = site.width * (pick(site.hash, 12) % 2 ? .30f : -.30f), z = site.front - 1.0f;
		builder.sidePanel({ x, .58f, z }, .54f, .92f, .10f, Atlas::stand(shop), Atlas::paint(Atlas::Dark));
		for (const float side : { -1.0f, 1.0f }) { builder.box({ x, .07f, z + side * .24f }, { .34f, .10f, .05f }, Atlas::paint(Atlas::Dark)); }
	}

	/// @brief 1棟分の看板を置く。
	/// @param fixed 建物に付くものと自立看板  @param street 近くだけで見せる小物
	inline void append(MeshData& fixed, MeshData& street, const Mount& mount, const Site& site, const Float3& position, float angle)
	{
		const bool commercial = site.type == BuildingType::Shop || site.type == BuildingType::Office;
		if (!commercial && !mount.sign) { return; }
		const uint32 shop = groundShop(site);
		Builder building{ fixed }, props{ street };
		if (mount.sign) { fascia(building, *mount.sign, site.scale, shop, chance(site.hash, 13, 60)); }
		// 袖看板は店の多い棟ほど出す。1階が店でない事務所ビルでは控えめにする。
		const uint32 sleeveChance = site.roadside ? 25u : site.type == BuildingType::Shop ? 78u : mount.sign ? 60u : 34u;
		if (mount.sleeve && chance(site.hash, 14, sleeveChance)) { sleeve(building, site, *mount.sleeve, shop); }
		if (mount.roof && commercial && !site.roadside && (*mount.roof)[0] * site.scale.y > 11 && chance(site.hash, 15, 16)) { rooftop(building, site, *mount.roof); }
		if (site.roadside && site.type == BuildingType::Shop)
		{
			pole(building, site, shop);
			if (chance(site.hash, 16, 60)) { flags(props, site, shop, 3 + pick(site.hash, 17) % 3); }
		}
		else if (site.type == BuildingType::Shop)
		{
			// のぼり旗は飲食・物販の一部、立て看板は歩く人の多い通りの店に出す。
			if (shop < 26 && chance(site.hash, 16, 14)) { flags(props, site, shop, 2); }
			else if (chance(site.hash, 18, 38)) { stand(props, site, shop); }
		}
		building.place(position, angle);
		props.place(position, angle);
	}

	/// @brief 時間貸し駐車場の自立看板。
	inline void parking(MeshData& fixed, uint32 hash, const Float3& position, float angle)
	{
		Builder builder{ fixed };
		const uint32 plate = Atlas::ParkingYellow + pick(hash, 1) % 4;
		builder.box({ 0, 1.75f, 0 }, { .14f, 3.5f, .14f }, Atlas::paint(Atlas::Steel));
		builder.sidePanel({ 0, 3.6f, 0 }, 1.4f, 1.4f, .22f, Atlas::plate(plate), Atlas::paint(Atlas::White));
		builder.place(position, angle);
	}
}
