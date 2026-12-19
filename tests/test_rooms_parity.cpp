#include <catch2/catch_test_macros.hpp>

#include "btk/core/json_util.hpp"
#include "btk/core/obj.hpp"
#include "btk/rooms/board.hpp"
#include "btk/rooms/catalog.hpp"
#include "btk/rooms/compile.hpp"
#include "btk/rooms/solve.hpp"
#include "btk/rooms/layer.hpp"
#include "btk/rooms/primitives.hpp"
#include "btk/route/layout.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

struct TempDirGuard {
    std::filesystem::path path;
    explicit TempDirGuard(std::string_view suffix)
        : path(std::filesystem::temp_directory_path() / ("btk_test_rooms_" + std::string(suffix))) {
        std::filesystem::remove_all(path);
        std::filesystem::create_directories(path);
    }
    ~TempDirGuard() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
};

std::string read_text(const std::filesystem::path& p) {
    std::ifstream in(p, std::ios::binary);
    REQUIRE(in.good());
    std::ostringstream oss;
    oss << in.rdbuf();
    return oss.str();
}

void write_text(const std::filesystem::path& p, const std::string& content) {
    std::filesystem::create_directories(p.parent_path());
    std::ofstream out(p, std::ios::binary | std::ios::trunc);
    REQUIRE(out.good());
    out << content;
}

yyjson_val* find_manifest_object(yyjson_val* root, std::string_view name) {
    yyjson_val* scenes = yyjson_obj_get(root, "scenes");
    if (!scenes || !yyjson_is_arr(scenes)) return nullptr;
    std::size_t si = 0, sm = 0;
    yyjson_val* scene = nullptr;
    yyjson_arr_foreach(scenes, si, sm, scene) {
        yyjson_val* objs = yyjson_obj_get(scene, "objects");
        if (!objs || !yyjson_is_arr(objs)) continue;
        std::size_t oi = 0, om = 0;
        yyjson_val* obj = nullptr;
        yyjson_arr_foreach(objs, oi, om, obj) {
            if (btk::core::json_str(obj, "name") == name) return obj;
        }
    }
    return nullptr;
}

std::vector<yyjson_val*> collect_manifest_objects(yyjson_val* root) {
    std::vector<yyjson_val*> out;
    yyjson_val* scenes = yyjson_obj_get(root, "scenes");
    if (!scenes || !yyjson_is_arr(scenes)) return out;
    std::size_t si = 0, sm = 0;
    yyjson_val* scene = nullptr;
    yyjson_arr_foreach(scenes, si, sm, scene) {
        yyjson_val* objs = yyjson_obj_get(scene, "objects");
        if (!objs || !yyjson_is_arr(objs)) continue;
        std::size_t oi = 0, om = 0;
        yyjson_val* obj = nullptr;
        yyjson_arr_foreach(objs, oi, om, obj) {
            out.push_back(obj);
        }
    }
    return out;
}

void write_synthetic_pad_obj(const std::filesystem::path& dir, const std::string& stem) {
    // Minimal 1-box OBJ centered around origin with pad_mtl material
    const std::string mtl_name = stem + ".mtl";
    write_text(dir / mtl_name, "newmtl Pad_Surface\nKd 0.8 0.8 0.8\n");
    std::ostringstream obj;
    obj << "mtllib " << mtl_name << "\n"
        << "v -4.92 -0.4 -4.92\n"
        << "v 4.92 -0.4 -4.92\n"
        << "v 4.92 0.0 -4.92\n"
        << "v -4.92 0.0 -4.92\n"
        << "v -4.92 -0.4 4.92\n"
        << "v 4.92 -0.4 4.92\n"
        << "v 4.92 0.0 4.92\n"
        << "v -4.92 0.0 4.92\n"
        << "vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\n"
        << "vn 0 1 0\n"
        << "usemtl Pad_Surface\n"
        << "f 4/1/1 8/2/1 7/3/1 3/4/1\n"
        << "f 1/1/1 2/2/1 6/3/1 5/4/1\n";
    write_text(dir / (stem + ".obj"), obj.str());
}

btk::rooms::BoardSpec make_minimal_valid_board(bool with_checkpoint = true) {
    btk::rooms::BoardSpec b;
    b.name = "SyntheticBoard";
    b.start_tile = "t_start";
    b.start_dir = "+x";
    b.goal_tile = "t_goal";
    b.goal_dir = "+x";
    if (!with_checkpoint) b.waive_checkpoint = true;

    btk::rooms::TileNode s;
    s.id = "t_start";
    s.cx = 0.0;
    s.cy = 0.0;
    s.cz = 0.0;
    s.size = 9.84;
    s.sector = 1;
    s.native_pad = "Floor_Start";
    b.add_tile(s);

    // Adjacent tile center = 4.92 + 3.75 = 8.67
    btk::rooms::TileNode t1;
    t1.id = "t1";
    t1.cx = 8.67;
    t1.cy = 0.0;
    t1.cz = 0.0;
    t1.size = 7.5;
    t1.sector = 1;
    b.add_tile(t1);

    if (with_checkpoint) {
        b.add_checkpoint("cp1", 17.34, 0.0, 0.0, "+x", 1, 2);

        btk::rooms::TileNode t2;
        t2.id = "t2";
        t2.cx = 26.01;
        t2.cy = 0.0;
        t2.cz = 0.0;
        t2.size = 7.5;
        t2.sector = 2;
        b.add_tile(t2);

        btk::rooms::TileNode goal;
        goal.id = "t_goal";
        goal.cx = 33.51;
        goal.cy = 0.0;
        goal.cz = 0.0;
        goal.size = 7.5;
        goal.sector = 2;
        b.add_tile(goal);

        b.connect({"t_start", "t1", "+x", "open", std::nullopt, std::nullopt, 2, 3, std::nullopt, "right", std::nullopt, {"Wood", "Stone"}, 1, ""});
        b.connect({"t1", "cp1", "+x", "open", std::nullopt, std::nullopt, 2, 3, std::nullopt, "right", std::nullopt, {"Wood", "Stone"}, 1, ""});
        b.connect({"cp1", "t2", "+x", "open", std::nullopt, std::nullopt, 2, 3, std::nullopt, "right", std::nullopt, {"Wood", "Stone"}, 2, ""});
        b.connect({"t2", "t_goal", "+x", "open", std::nullopt, std::nullopt, 2, 3, std::nullopt, "right", std::nullopt, {"Wood", "Stone"}, 2, ""});
    } else {
        btk::rooms::TileNode goal;
        goal.id = "t_goal";
        goal.cx = 16.17;
        goal.cy = 0.0;
        goal.cz = 0.0;
        goal.size = 7.5;
        goal.sector = 1;
        b.add_tile(goal);

        b.connect({"t_start", "t1", "+x", "open", std::nullopt, std::nullopt, 2, 3, std::nullopt, "right", std::nullopt, {"Wood", "Stone"}, 1, ""});
        b.connect({"t1", "t_goal", "+x", "open", std::nullopt, std::nullopt, 2, 3, std::nullopt, "right", std::nullopt, {"Wood", "Stone"}, 1, ""});
    }
    return b;
}

} // namespace

TEST_CASE("rooms: duplicate tile validation and RoomBoard to_board_spec/compile", "[rooms]") {
    btk::rooms::BoardSpec spec;
    btk::rooms::TileNode t;
    t.id = "dup_t";
    spec.add_tile(t);
    REQUIRE_THROWS_AS(spec.add_tile(t), std::invalid_argument);

    btk::rooms::RoomBoard rb("SynthGridBoard");
    rb.add_tile({{0, 0, 0}, 1, "start", "", "start"});
    REQUIRE_THROWS_AS(rb.add_tile({{0, 0, 0}, 1, "floor", "", "dup"}), std::invalid_argument);
    rb.add_tile({{1, 0, 0}, 1, "checkpoint", "", "cp1"});
    rb.add_tile({{2, 0, 0}, 2, "finish", "", "goal"});
    rb.add_link({{0, 0, 0}, {1, 0, 0}, "open", "l1", std::nullopt});
    rb.add_link({{1, 0, 0}, {2, 0, 0}, "open", "l2", std::nullopt});
    rb.add_box({"box_a", {1, 0, 0}, 1});

    const auto converted = rb.to_board_spec();
    CHECK(converted.tiles.size() == 3);
    CHECK(converted.checkpoints.size() == 1);
    CHECK(converted.box_starts.size() == 1);

    TempDirGuard tmp("rb_compile");
    const auto res = rb.compile(tmp.path);
    CHECK(std::filesystem::exists(res.manifest_path));
    CHECK(std::filesystem::exists(res.semantics_path));
    CHECK(res.object_count > 0);
}

TEST_CASE("rooms: native pads, checkpoint seal checks, balloon heading, SkyLayer, and material pruning", "[rooms]") {
    SECTION("zero checkpoints throws unless waive_checkpoint=true") {
        TempDirGuard tmp("no_cp");
        auto b = make_minimal_valid_board(false);
        b.waive_checkpoint = false;
        REQUIRE_THROWS_AS(btk::rooms::compile_board(b, tmp.path), std::invalid_argument);

        b.waive_checkpoint = true;
        const auto res = btk::rooms::compile_board(b, tmp.path);
        CHECK(std::filesystem::exists(res.manifest_path));
        CHECK(!res.warnings.empty());
    }

    SECTION("unsealed checkpoint throws") {
        TempDirGuard tmp("unsealed_cp");
        auto b = make_minimal_valid_board(true);
        // Replace cp1 -> t2 link kind with lintel instead of open
        for (auto& lk : b.links) {
            if (lk.u == "cp1" && lk.v == "t2") lk.kind = "lintel";
        }
        REQUIRE_THROWS_AS(btk::rooms::compile_board(b, tmp.path), std::invalid_argument);
    }

    SECTION("native markers, SkyLayer, balloon +180 deg heading, elements_dir clone, and material pruning") {
        TempDirGuard tmp("pads_and_elements");
        const auto elems = tmp.path / "elements";
        write_synthetic_pad_obj(elems, "Floor_Start");
        write_synthetic_pad_obj(elems, "Floor_Checkpoint");

        const auto out_dir = tmp.path / "out";
        auto b = make_minimal_valid_board(true);
        const auto res = btk::rooms::compile_board(b, out_dir, elems);
        REQUIRE(std::filesystem::exists(res.manifest_path));
        CHECK(std::filesystem::exists(out_dir / "Floor_Start.obj"));
        CHECK(std::filesystem::exists(out_dir / "Floor_Checkpoint.obj"));

        const auto mtext = read_text(res.manifest_path);
        auto doc = btk::core::JsonDoc::parse(mtext);
        auto* root = doc.root();

        // Hidden SkyLayer
        yyjson_val* sky = find_manifest_object(root, "SkyLayer");
        REQUIRE(sky != nullptr);
        CHECK(btk::core::json_bool(sky, "visible") == false);

        // Start & checkpoint markers
        CHECK(find_manifest_object(root, "PS_FourFlames_01") != nullptr);
        CHECK(find_manifest_object(root, "PC_TwoFlames_01") != nullptr);
        CHECK(find_manifest_object(root, "PR_Resetpoint_01") != nullptr);
        CHECK(find_manifest_object(root, "PR_Resetpoint_02") != nullptr);

        // Floor_Start & Floor_Checkpoint floor meshes exist as A01_Floor_01 / A02_Floor_01
        yyjson_val* fstart = find_manifest_object(root, "A01_Floor_01");
        yyjson_val* fcp = find_manifest_object(root, "A02_Floor_01");
        REQUIRE(fstart != nullptr);
        REQUIRE(fcp != nullptr);
        CHECK(find_manifest_object(root, "A01_Floor_01_Under") == nullptr);
        CHECK(find_manifest_object(root, "A02_Floor_01_Under") == nullptr);
        const auto fall = read_text(out_dir / "Quader01.obj");
        CHECK(fall.find("usemtl") == std::string::npos);
        CHECK(fall.find("f 3 4 8 7") != std::string::npos);
        CHECK(btk::core::json_str(yyjson_obj_get(fstart, "mesh"), "obj") == "Floor_Start.obj");
        CHECK(btk::core::json_str(yyjson_obj_get(fcp, "mesh"), "obj") == "Floor_Checkpoint.obj");

        // PE_Balloon_01 heading rotated by +180 deg relative to Floor_Start (+x => 0 deg, +180 => 180 deg)
        yyjson_val* ps_tr = yyjson_obj_get(fstart, "transform");
        yyjson_val* ps_rot = yyjson_obj_get(ps_tr, "rotation_euler_deg");
        const double start_yaw = (ps_rot && yyjson_arr_size(ps_rot) == 3)
            ? yyjson_get_num(yyjson_arr_get(ps_rot, 1))
            : 0.0;

        yyjson_val* balloon = find_manifest_object(root, "PE_Balloon_01");
        REQUIRE(balloon != nullptr);
        yyjson_val* btr = yyjson_obj_get(balloon, "transform");
        REQUIRE(btr != nullptr);
        yyjson_val* brot = yyjson_obj_get(btr, "rotation_euler_deg");
        REQUIRE(brot != nullptr);
        REQUIRE(yyjson_arr_size(brot) == 3);
        const double yaw = yyjson_get_num(yyjson_arr_get(brot, 1));
        CHECK(std::abs(std::fmod(yaw - start_yaw + 360.0, 360.0) - 180.0) < 1e-3);

        // Unused Floor_* materials pruned and FLAMES_TEXTURE omitted when no FireTexture meshes exist
        yyjson_val* mats = yyjson_obj_get(root, "materials");
        REQUIRE(mats != nullptr);
        std::set<std::string> mat_names;
        std::size_t mi = 0, mm = 0;
        yyjson_val* mv = nullptr;
        yyjson_arr_foreach(mats, mi, mm, mv) {
            if (auto mn = btk::core::json_str(mv, "name")) mat_names.insert(std::string(*mn));
        }
        CHECK(!mat_names.contains("FLAMES_TEXTURE"));
        CHECK(!mat_names.contains("Floor_Trafo_Paper"));
        CHECK(mat_names.contains("Floor_Top_Boderless"));
    }
}

TEST_CASE("rooms: trafo lifts, geometry features (bevel, lintel, drawbridge, switch_bridge, box_pit, paper_lift, chutes)", "[rooms]") {
    TempDirGuard tmp("features");
    btk::rooms::BoardSpec b;
    b.name = "FeatureBoard";
    b.start_tile = "s";
    b.start_dir = "+x";
    b.goal_tile = "upper";
    b.goal_dir = "+x";

    auto add_t = [&](const std::string& id, double cx, double cy, double cz, int deck, int sec) {
        btk::rooms::TileNode t;
        t.id = id;
        t.cx = cx;
        t.cy = cy;
        t.cz = cz;
        t.deck = deck;
        t.sector = sec;
        return t;
    };

    // Start + Paper trafo + Wood trafo + Stone trafo + bevel_entrances
    auto s = add_t("s", 0.0, 0.0, 0.0, 0, 1);
    s.size = 9.84;
    s.native_pad = "Floor_Start";
    b.add_tile(s);

    auto tw = add_t("tw", 8.67, 0.0, 0.0, 0, 1);
    tw.trafo = "Wood";
    tw.bevel_entrances = true;
    b.add_tile(tw);

    auto ts = add_t("ts", 16.17, 0.0, 0.0, 0, 1);
    ts.trafo = "Stone";
    b.add_tile(ts);

    auto tp = add_t("tp", 23.67, 0.0, 0.0, 0, 1);
    tp.trafo = "Paper";
    b.add_tile(tp);

    // Lintel into pit runway
    auto pit_u = add_t("pit_u", 31.17, 0.0, 0.0, 0, 1);
    pit_u.stopper_sides.insert("-z");
    b.add_tile(pit_u);

    // box_pit gap ~ 9.6 -> 3.75 + 9.6 + 3.75 = 17.1
    auto pit_v = add_t("pit_v", 48.27, 0.0, 0.0, 0, 1);
    b.add_tile(pit_v);

    // drawbridge gap = 20.0 -> 3.75 + 20.0 + 3.75 = 27.5
    auto db_v = add_t("db_v", 75.77, 0.0, 0.0, 0, 1);
    b.add_tile(db_v);

    // switch_bridge gap = 20.0 -> 3.75 + 20.0 + 3.75 = 27.5
    auto sb_v = add_t("sb_v", 103.27, 0.0, 0.0, 0, 1);
    b.add_tile(sb_v);

    // Switch room to the right (-z for +x travel because right(1,0) = (0,-1) = -z)
    auto sw_r = add_t("sw_r", 89.52, 0.0, -30.0, 0, 1);
    b.add_tile(sw_r);

    // Checkpoint before upper sector
    b.add_checkpoint("cp1", 111.94, 0.0, 0.0, "+x", 1, 2);

    // Lower paper_lift pad in sector 2
    auto lift = add_t("lift", 120.61, 0.0, 0.0, 0, 2);
    b.add_tile(lift);

    // Upper tile (deck=1, y=12) + landing tile for chute
    auto upper = add_t("upper", 130.61, btk::rooms::kRoomDeckH, 0.0, 1, 2);
    b.add_tile(upper);

    auto chute_src = add_t("chute_src", 130.61, btk::rooms::kRoomDeckH, 20.0, 1, 2);
    b.add_tile(chute_src);

    auto chute_dst = add_t("chute_dst", 130.61, 0.0, 35.0, 0, 2);
    b.add_tile(chute_dst);

    b.connect({"s", "tw", "+x", "open", std::nullopt, std::nullopt, 2, 3, std::nullopt, "right", std::nullopt, {"Wood", "Stone"}, 1, ""});
    b.connect({"tw", "ts", "+x", "open", std::nullopt, std::nullopt, 2, 3, std::nullopt, "right", std::nullopt, {"Wood", "Stone"}, 1, ""});
    b.connect({"ts", "tp", "+x", "open", std::nullopt, std::nullopt, 2, 3, std::nullopt, "right", std::nullopt, {"Wood", "Stone"}, 1, ""});
    b.connect({"tp", "pit_u", "+x", "lintel", std::nullopt, std::nullopt, 2, 3, std::nullopt, "right", std::nullopt, {"Wood", "Stone"}, 1, ""});
    b.connect({"pit_u", "pit_v", "+x", "box_pit", std::nullopt, "p1", 1, 3, std::nullopt, "right", std::nullopt, {"Wood", "Stone"}, 1, ""});
    b.connect({"pit_v", "db_v", "+x", "drawbridge", "latch_db", std::nullopt, 2, 3, std::nullopt, "right", std::nullopt, {"Wood", "Stone"}, 1, ""});
    b.connect({"db_v", "sb_v", "+x", "switch_bridge", "latch_sb", std::nullopt, 2, 3, std::nullopt, "right", "sw_r", {"Wood", "Stone"}, 1, ""});
    b.connect({"sb_v", "cp1", "+x", "open", std::nullopt, std::nullopt, 2, 3, std::nullopt, "right", std::nullopt, {"Wood", "Stone"}, 1, ""});
    b.connect({"cp1", "lift", "+x", "open", std::nullopt, std::nullopt, 2, 3, std::nullopt, "right", std::nullopt, {"Wood", "Stone"}, 2, ""});
    b.connect({"lift", "upper", "+x", "paper_lift", std::nullopt, std::nullopt, 2, 3, std::nullopt, "right", std::nullopt, {"Wood", "Stone"}, 2, ""});

    b.add_chute({"chute_src", "chute_src", "chute_dst", "+z", "ball", 2});
    b.box_starts.push_back("tw");
    b.free_balls.push_back({"fb1", "Stone", "sw_r"});
    b.extra_points.push_back("tw");
    b.extra_lives.push_back("ts");

    // Verify switch_room auto-opened facing side ("+z" when sw_r is at -z from bridge)
    CHECK(b.tiles.at("sw_r").open_sides.contains("+z"));
    CHECK(b.tiles.at("lift").has_fan_hole == true);
    CHECK(b.switches.size() == 1);

    TempDirGuard tmp_out("features_out");
    const auto res = btk::rooms::compile_board(b, tmp_out.path);
    REQUIRE(std::filesystem::exists(res.manifest_path));

    auto mdoc = btk::core::JsonDoc::parse(read_text(res.manifest_path));
    auto* mroot = mdoc.root();
    const auto objs = collect_manifest_objects(mroot);

    // Trafo lifts read from resource_catalog TRAFO_LIFTS (0.1 for Wood/Stone/Paper)
    yyjson_val* tw_obj = find_manifest_object(mroot, "P_Trafo_Wood_01");
    yyjson_val* ts_obj = find_manifest_object(mroot, "P_Trafo_Stone_01");
    yyjson_val* tp_obj = find_manifest_object(mroot, "P_Trafo_Paper_01");
    REQUIRE(tw_obj != nullptr);
    REQUIRE(ts_obj != nullptr);
    REQUIRE(tp_obj != nullptr);
    auto pos_y = [](yyjson_val* obj) {
        yyjson_val* tr = yyjson_obj_get(obj, "transform");
        REQUIRE(tr != nullptr);
        yyjson_val* pos = yyjson_obj_get(tr, "position");
        REQUIRE(pos != nullptr);
        REQUIRE(yyjson_arr_size(pos) == 3);
        return yyjson_get_num(yyjson_arr_get(pos, 1));
    };
    const double y_wood = pos_y(tw_obj);
    const double y_stone = pos_y(ts_obj);
    const double y_paper = pos_y(tp_obj);
    CHECK(std::abs(y_wood - 0.1) < 1e-3);
    CHECK(std::abs(y_stone - 0.1) < 1e-3);
    CHECK(std::abs(y_paper - 0.1) < 1e-3);

    // FanHousing + module_floors + latches
    bool has_fan_housing = false;
    bool has_modul_25 = false;
    bool has_modul_37 = false;
    bool has_free_ball = false;
    bool has_extra_point = false;
    bool has_extra_life = false;
    for (auto* o : objs) {
        const auto name = btk::core::json_str(o, "name").value_or("");
        if (name.find("Floor_Modul_18_") != std::string_view::npos) has_fan_housing = true;
        if (name.rfind("P_Modul_25_", 0) == 0) has_modul_25 = true;
        if (name.rfind("P_Modul_37_", 0) == 0) has_modul_37 = true;
        if (name.rfind("P_Ball_Stone_", 0) == 0) has_free_ball = true;
        if (name.rfind("P_Extra_Point_", 0) == 0) has_extra_point = true;
        if (name.rfind("P_Extra_Life_", 0) == 0) has_extra_life = true;
    }
    CHECK(has_fan_housing);
    CHECK(has_modul_25);
    CHECK(has_modul_37);
    CHECK(has_free_ball);
    CHECK(has_extra_point);
    CHECK(has_extra_life);

    // Verify P_Modul_25 / P_Modul_37 also present in module_floors semantics or sector metadata
    const auto sem_str = btk::rooms::derive_board_semantics_json(b);
    auto sdoc = btk::core::JsonDoc::parse(sem_str);
    auto* sroot = sdoc.root();
    CHECK(yyjson_arr_size(yyjson_obj_get(sroot, "pits")) == 1);
    CHECK(yyjson_arr_size(yyjson_obj_get(sroot, "switches")) == 1);
    CHECK(yyjson_arr_size(yyjson_obj_get(sroot, "free_balls")) == 1);
    CHECK(yyjson_arr_size(yyjson_obj_get(sroot, "chutes")) == 1);
    CHECK(yyjson_arr_size(yyjson_obj_get(sroot, "extra_points")) == 1);
    CHECK(yyjson_arr_size(yyjson_obj_get(sroot, "extra_lives")) == 1);
}

TEST_CASE("rooms: anti-Z-fighting overlap and upward shadow bleed throw", "[rooms]") {
    SECTION("overlapping floor solids fail compilation") {
        TempDirGuard tmp("overlap");
        auto b = make_minimal_valid_board(true);
        // Move t2 directly on top of t1 at same Y -> solid overlap
        b.tiles["t2"].cx = b.tiles["t1"].cx;
        b.tiles["t2"].cz = b.tiles["t1"].cz;
        REQUIRE_THROWS_AS(btk::rooms::compile_board(b, tmp.path), std::runtime_error);
    }

    SECTION("upward shadow bleed across chunks fails compilation") {
        TempDirGuard tmp("shadow_bleed");
        auto b = make_minimal_valid_board(true);
        // Place t2 vertically above t1 (y=3.0 > 0+2.5) in deck 1: distinct chunk but ba.y0 <= sb.y1 + 4.0 -> upward shadow bleed
        b.tiles["t2"].cx = b.tiles["t1"].cx;
        b.tiles["t2"].cz = b.tiles["t1"].cz;
        b.tiles["t2"].cy = 3.0;
        b.tiles["t2"].deck = 1;
        REQUIRE_THROWS_AS(btk::rooms::compile_board(b, tmp.path), std::runtime_error);
    }
}

TEST_CASE("rooms: parse_board_spec round-trip and derive_board_semantics_json parity", "[rooms]") {
    const std::string json_in = R"json({
        "name": "ParsedBoard",
        "start_ball": "Wood",
        "start_tile": "t0",
        "start_dir": "+x",
        "goal_tile": "t3",
        "goal_dir": "+x",
        "waive_checkpoint": true,
        "tiles": [
            {"id": "t0", "cx": 0.0, "cy": 0.0, "cz": 0.0, "trafo": "Stone"},
            {"id": "t1", "cx": 7.5, "cy": 0.0, "cz": 0.0, "stopper_sides": ["+z"]},
            {"id": "t2", "cx": 15.0, "cy": 0.0, "cz": 0.0},
            {"id": "t3", "cx": 7.5, "cy": 0.0, "cz": 7.5},
            {"id": "t4", "cx": 7.5, "cy": 0.0, "cz": -7.5},
            {"id": "t_land", "cx": 15.0, "cy": -12.0, "cz": 0.0, "deck": -1}
        ],
        "links": [
            {"u": "t0", "v": "t1", "direction": "+x", "kind": "open"},
            {"u": "t1", "v": "t2", "direction": "+x", "kind": "open"},
            {"u": "t4", "v": "t1", "direction": "+z", "kind": "open"},
            {"u": "t1", "v": "t3", "direction": "+z", "kind": "open", "latch_id": "L1", "blocked_by_box_at": "t1"}
        ],
        "chutes": [
            {"pusher_tile": "t1", "box_tile": "t2", "landing_tile": "t_land", "direction": "+x", "kind": "box", "sector": 1}
        ],
        "box_starts": ["t4"],
        "free_balls": [{"id": "fb_stone", "kind": "Stone", "start_room": "t4"}],
        "switches": [{"id": "sw1", "latch_id": "L1", "room": "t0", "player_balls": ["Wood"], "needs_free_ball_kind": "Stone", "free_ball_room": "t4"}],
        "extra_points": ["t0"],
        "extra_lives": ["t2"]
    })json";

    auto doc = btk::core::JsonDoc::parse(json_in);
    const auto spec = btk::rooms::parse_board_spec(doc.root());
    CHECK(spec.waive_checkpoint == true);
    CHECK(spec.tiles.at("t0").trafo == "Stone");
    CHECK(spec.chutes.size() == 1);
    CHECK(spec.free_balls.size() == 1);
    CHECK(spec.switches.size() == 1);
    CHECK(spec.extra_points == std::vector<std::string>{"t0"});
    CHECK(spec.extra_lives == std::vector<std::string>{"t2"});

    const auto sem_json = btk::rooms::derive_board_semantics_json(spec, true);
    auto sdoc = btk::core::JsonDoc::parse(sem_json);
    auto* sroot = sdoc.root();
    CHECK(btk::core::json_str(sroot, "kind") == "room_board");

    // Stopper on (t1, +z) blocks pushing t4 -> t1 -> t3 into blocked_box_pushes
    yyjson_val* blk = yyjson_obj_get(sroot, "blocked_box_pushes");
    REQUIRE(blk != nullptr);
    bool found_blocked = false;
    std::size_t i = 0, n = 0;
    yyjson_val* r = nullptr;
    yyjson_arr_foreach(blk, i, n, r) {
        if (btk::core::json_str(r, "from_room") == "t1" && btk::core::json_str(r, "to_room") == "t3") {
            found_blocked = true;
            CHECK(yyjson_arr_size(yyjson_obj_get(r, "blocked_by")) == 1);
            CHECK(yyjson_arr_size(yyjson_obj_get(r, "push_balls")) >= 1);
        }
    }
    CHECK(found_blocked);

    // Edges preserve raw_kind, latch_id, blocked_by_box_at, native_objects
    yyjson_val* edges = yyjson_obj_get(sroot, "edges");
    REQUIRE(edges != nullptr);
    bool checked_edge = false;
    yyjson_arr_foreach(edges, i, n, r) {
        if (btk::core::json_str(r, "u") == "t1" && btk::core::json_str(r, "v") == "t3") {
            checked_edge = true;
            CHECK(btk::core::json_str(r, "raw_kind") == "open");
            CHECK(btk::core::json_str(r, "latch_id") == "L1");
            CHECK(btk::core::json_str(r, "blocked_by_box_at") == "t1");
            CHECK(yyjson_obj_get(r, "native_objects") != nullptr);
        }
    }
    CHECK(checked_edge);
}

TEST_CASE("route::room_slice validation, stopper push filtering, waypoints, and stopper chunk ownership", "[route][rooms]") {
    SECTION("valid room classifies blocked_box_pushes vs legal_box_pushes and records full waypoints") {
        const std::string route_json = R"json({
            "schema_version": 1,
            "start": {"x": 0, "z": 0, "heading": "+x"},
            "sectors": [[
                {"road": 10},
                {
                    "id": "puzzle_room",
                    "room": {
                        "tile_size": 7.5,
                        "entry_tile": "t0",
                        "exit_tile": "t2",
                        "tiles": [
                            {"id": "t0", "gx": 0, "gz": 0},
                            {"id": "t1", "gx": 1, "gz": 0},
                            {"id": "t2", "gx": 2, "gz": 0},
                            {"id": "t3", "gx": 1, "gz": 1},
                            {"id": "t4", "gx": 1, "gz": -1},
                            {"id": "t5", "gx": 1, "gz": -2}
                        ],
                        "links": [
                            {"u": "t0", "v": "t1", "dir": "+x", "kind": "open"},
                            {"u": "t1", "v": "t2", "dir": "+x", "kind": "open"},
                            {"u": "t4", "v": "t1", "dir": "+z", "kind": "open"},
                            {"u": "t1", "v": "t3", "dir": "+z", "kind": "push_opening"},
                            {"u": "t5", "v": "t4", "dir": "+z", "kind": "open"}
                        ],
                        "stoppers": [
                            {"id": "stop_n", "tile": "t1", "side": "+z"}
                        ],
                        "boxes": [
                            {"id": "box_01", "tile": "t4"}
                        ]
                    }
                },
                {"road": 10}
            ], [
                {"road": 25, "railings": "both"}
            ]]
        })json";

        auto doc = btk::core::JsonDoc::parse(route_json);
        const auto layout = btk::route::layout_route(doc.root());
        REQUIRE(layout.room_semantics.size() == 1);
        REQUIRE(!layout.sectors[0].tagged_stopper_meshes.empty());
        CHECK(layout.sectors[0].stopper_mesh.face_count() > 0);
        // Entry road points + entry_face + 3 tile centers (t0,t1,t2) + exit_face + exit_p + exit road + sec2
        CHECK(layout.points.size() >= 8);

        auto sem_doc = btk::core::JsonDoc::parse(layout.room_semantics[0]);
        auto* sroot = sem_doc.root();

        bool has_legal_push_t4 = false;
        bool has_blocked_push_t1_to_t3 = false;
        std::size_t i = 0, n = 0;
        yyjson_val* item = nullptr;
        yyjson_arr_foreach(yyjson_obj_get(sroot, "legal_box_pushes"), i, n, item) {
            if (btk::core::json_str(item, "stand_tile") == "t5" &&
                btk::core::json_str(item, "from_tile") == "t4" &&
                btk::core::json_str(item, "to_tile") == "t1") {
                has_legal_push_t4 = true;
            }
            // Stopper stop_n on (t1,+z) must prevent t4->t1->t3 from appearing in legal_box_pushes
            CHECK(!(btk::core::json_str(item, "from_tile") == "t1" &&
                    btk::core::json_str(item, "to_tile") == "t3"));
        }
        yyjson_arr_foreach(yyjson_obj_get(sroot, "blocked_box_pushes"), i, n, item) {
            if (btk::core::json_str(item, "stand_tile") == "t4" &&
                btk::core::json_str(item, "from_tile") == "t1" &&
                btk::core::json_str(item, "to_tile") == "t3") {
                has_blocked_push_t1_to_t3 = true;
                yyjson_val* bb = yyjson_obj_get(item, "blocked_by");
                REQUIRE(yyjson_arr_size(bb) == 1);
                CHECK(std::string_view(yyjson_get_str(yyjson_arr_get(bb, 0))) == "puzzle_room/stopper/stop_n");
            }
        }
        CHECK(has_legal_push_t4);
        CHECK(has_blocked_push_t1_to_t3);

        // End-to-end build_route_doc binds tagged stopper chunks cleanly
        TempDirGuard tmp("route_room_build");
        const auto res = btk::route::build_route_doc(doc.root(), tmp.path);
        CHECK(res.exit_code == 0);
        CHECK(res.warnings.empty());
        CHECK(std::filesystem::exists(tmp.path / "gameplay_semantics.json"));
        CHECK(std::filesystem::exists(tmp.path / "route_points.json"));
    }

    SECTION("rejects unknown fields, duplicate tiles, and unreachable exit_tile") {
        auto expect_throws = [](const std::string& rjson) {
            auto doc = btk::core::JsonDoc::parse(rjson);
            REQUIRE_THROWS_AS(btk::route::layout_route(doc.root()), std::invalid_argument);
        };

        // Unknown room field
        expect_throws(R"json({
            "schema_version": 1, "start": {"x":0,"z":0,"heading":"+x"},
            "sectors": [[ {"road":10}, {"room": {"bogus": 1, "entry_tile":"a", "exit_tile":"a", "tiles":[{"id":"a","gx":0,"gz":0}]}} ]]
        })json");

        // Unknown tiles[i] field
        expect_throws(R"json({
            "schema_version": 1, "start": {"x":0,"z":0,"heading":"+x"},
            "sectors": [[ {"road":10}, {"room": {"entry_tile":"a", "exit_tile":"a", "tiles":[{"id":"a","gx":0,"gz":0,"bad_tile":true}]}} ]]
        })json");

        // Unknown links[i] field
        expect_throws(R"json({
            "schema_version": 1, "start": {"x":0,"z":0,"heading":"+x"},
            "sectors": [[ {"road":10}, {"room": {"entry_tile":"a", "exit_tile":"b",
                "tiles":[{"id":"a","gx":0,"gz":0},{"id":"b","gx":1,"gz":0}],
                "links":[{"u":"a","v":"b","dir":"+x","extra":1}]}} ]]
        })json");

        // Unknown boxes[i] field
        expect_throws(R"json({
            "schema_version": 1, "start": {"x":0,"z":0,"heading":"+x"},
            "sectors": [[ {"road":10}, {"room": {"entry_tile":"a", "exit_tile":"a",
                "tiles":[{"id":"a","gx":0,"gz":0}],
                "boxes":[{"id":"b1","tile":"a","nope":2}]}} ]]
        })json");

        // Unknown stoppers[i] field
        expect_throws(R"json({
            "schema_version": 1, "start": {"x":0,"z":0,"heading":"+x"},
            "sectors": [[ {"road":10}, {"room": {"entry_tile":"a", "exit_tile":"a",
                "tiles":[{"id":"a","gx":0,"gz":0}],
                "stoppers":[{"id":"s1","tile":"a","side":"+z","nope":2}]}} ]]
        })json");

        // Duplicate tile id
        expect_throws(R"json({
            "schema_version": 1, "start": {"x":0,"z":0,"heading":"+x"},
            "sectors": [[ {"road":10}, {"room": {"entry_tile":"a", "exit_tile":"a",
                "tiles":[{"id":"a","gx":0,"gz":0},{"id":"a","gx":1,"gz":0}]}} ]]
        })json");

        // Duplicate tile coordinates (gx, gz)
        expect_throws(R"json({
            "schema_version": 1, "start": {"x":0,"z":0,"heading":"+x"},
            "sectors": [[ {"road":10}, {"room": {"entry_tile":"a", "exit_tile":"b",
                "tiles":[{"id":"a","gx":0,"gz":0},{"id":"b","gx":0,"gz":0}]}} ]]
        })json");

        // Unreachable exit_tile
        expect_throws(R"json({
            "schema_version": 1, "start": {"x":0,"z":0,"heading":"+x"},
            "sectors": [[ {"road":10}, {"room": {"entry_tile":"a", "exit_tile":"b",
                "tiles":[{"id":"a","gx":0,"gz":0},{"id":"b","gx":1,"gz":0}], "links":[]}} ]]
        })json");
    }
}

TEST_CASE("GridBoard searches material choices across checkpoint resets", "[rooms][puzzle]") {
    auto doc = btk::core::JsonDoc::parse(R"({
        "start_tile":"A","goal_tile":"G",
        "tiles":[{"id":"A","trafo":"Paper"},{"id":"CP"},{"id":"G","sector":2}],
        "links":[{"u":"A","v":"CP","sector":1},{"u":"CP","v":"G","kind":"paper_lift","sector":2}],
        "checkpoints":[{"tile":"CP","sector_before":1,"sector_after":2}]
    })");
    auto b = btk::rooms::parse_board_spec(doc.root());
    auto r = solve_board(b);
    REQUIRE(r.status == "solved");
    REQUIRE(r.actions.size() == 3);
    CHECK(r.exit_ball == "Paper");
    CHECK(solve_board(b, 1).status == "inconclusive");
    b.tiles.at("A").trafo.reset();
    CHECK(solve_board(b).status == "unreachable");
}

TEST_CASE("GridBoard consumes the requested cargo and honors push clearance", "[rooms][puzzle]") {
    auto doc = btk::core::JsonDoc::parse(R"({
        "start_tile":"A","goal_tile":"G",
        "tiles":[{"id":"A"},{"id":"B"},{"id":"C"},{"id":"D"},{"id":"G"}],
        "links":[{"u":"A","v":"G","kind":"switch_bridge","latch_id":"L","switch_room":"A"}],
        "switches":[{"room":"A","id":"pad","latch_id":"L","needs_free_ball_kind":"Stone","free_ball_room":"C"}],
        "free_balls":[{"id":"F","kind":"Stone","start_room":"B"}],
        "free_ball_pushes":[{"pusher_room":"A","from_room":"B","to_room":"C","player_follows":false,
                             "clear_rooms":["D"]}]
    })");
    auto b = btk::rooms::parse_board_spec(doc.root());
    auto r = solve_board(b);
    REQUIRE(r.status == "solved");
    REQUIRE(r.actions.size() == 3);
    CHECK(r.actions[1] == "SWITCH pad with F");
    b.box_starts.push_back("D");
    CHECK(solve_board(b).status == "unreachable");
    b.box_starts.clear();
    b.free_balls[0].kind = "Paper";
    CHECK(solve_board(b).status == "unreachable");
}
