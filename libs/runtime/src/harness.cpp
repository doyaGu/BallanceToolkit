#include "btk/runtime/harness.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/libnmo_locator.hpp"
#include "btk/core/process.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <variant>
#include <vector>

namespace btk::runtime {
namespace {

constexpr const char* kGuidString = "6BD010E2-115617EA";
constexpr const char* kGuidInteger = "5A5716FD-44E276D7";
constexpr const char* kGuidBoolean = "1AD52A8E-5E741920";
constexpr const char* kGuidScript = "7EA4176D-1B405D30";
constexpr const char* kGuidBeObject = "71D80779-402F42F3";
constexpr const char* kGuidArray = "024D52F1-678223B2";
constexpr const char* kGuidColor = "57D42FEE-7CBB3B91";
constexpr const char* kGuidVector2D = "4EFCB34A-6079E42F";

constexpr const char* kBbObjectLoad = "7BD977D7-26396C0C";
constexpr const char* kBbExecuteScript = "706C5A40-5BB31A0B";
constexpr const char* kBbActivateScript = "4C7E7BC3-0B693155";
constexpr const char* kBbSendMessage = "A20E8D5B-DF002150";
constexpr const char* kBbGetRow = "33B77F41-07B95C45";
constexpr const char* kBbIterator = "198F0AF9-0268249F";
constexpr const char* kBbBinarySwitch = "EB506901-984AFCCC";
constexpr const char* kBbGetSubstring = "10B16051-26173B39";
constexpr const char* kBbDelayer = "15D472A5-3BEA409F";
constexpr const char* kBbSetRow = "62E87901-2DF007DD";
constexpr const char* kBbSetActiveCamera = "368F0AB1-2D8957E4";

constexpr const char* kOpAddition = "33CC6B49-3589282B";
constexpr const char* kOpSubtraction = "67641171-6499077A";
constexpr const char* kOpGetLength = "556A69AF-076E3F09";
constexpr const char* kOpGetObjectByName = "599203F6-23B06096";

struct OpRef {
    int op_idx = -1; // 0-based index into Plan::ops; if >= 0 use op_idx+1 & handle
    std::string handle;
    int obj_id = -1; // if op_idx < 0, use direct id
};

OpRef ref_op(int idx, std::string handle) {
    return OpRef{idx, std::move(handle), -1};
}
OpRef ref_id(int id) {
    return OpRef{-1, {}, id};
}

class HarnessPlan {
public:
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* ops = nullptr;
    int count = 0;

    HarnessPlan() {
        ops = yyjson_mut_arr(doc.get());
    }

    int add_op(yyjson_mut_val* op) {
        yyjson_mut_arr_append(ops, op);
        return count++;
    }

    void add_ref(yyjson_mut_val* obj, const char* key, const OpRef& r) {
        if (r.op_idx < 0) {
            std::string k = std::string(key) + "_id";
            yyjson_mut_obj_add(obj, yyjson_mut_strcpy(doc.get(), k.c_str()),
                               yyjson_mut_sint(doc.get(), r.obj_id));
        } else {
            std::string ko = std::string(key) + "_operation";
            std::string kh = std::string(key) + "_handle";
            yyjson_mut_obj_add(obj, yyjson_mut_strcpy(doc.get(), ko.c_str()),
                               yyjson_mut_sint(doc.get(), r.op_idx + 1));
            yyjson_mut_obj_add(obj, yyjson_mut_strcpy(doc.get(), kh.c_str()),
                               yyjson_mut_strcpy(doc.get(), r.handle.c_str()));
        }
    }

    void add_manager_message(yyjson_mut_val* obj) {
        yyjson_mut_val* me = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), me, "policy", "create_missing");
        yyjson_mut_obj_add_str(doc.get(), me, "schema", "message");
        yyjson_mut_obj_add_val(doc.get(), obj, "manager_entry", me);
    }

    void set_value(const OpRef& param, const std::string& val, bool is_message = false) {
        yyjson_mut_val* op = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), op, "op", "set_parameter_value");
        add_ref(op, "parameter", param);
        yyjson_mut_obj_add_strcpy(doc.get(), op, "value", val.c_str());
        if (is_message) add_manager_message(op);
        add_op(op);
    }

    struct PinVal {
        std::string pin;
        std::string value;
        bool is_message = false;
    };

    int node(int parent, const char* guid, const std::string& name, const std::vector<PinVal>& vals = {}) {
        yyjson_mut_val* op = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), op, "op", "add_node");
        yyjson_mut_obj_add_int(doc.get(), op, "behavior_id", parent);
        yyjson_mut_obj_add_str(doc.get(), op, "guid", guid);
        yyjson_mut_obj_add_strcpy(doc.get(), op, "name", name.c_str());
        if (std::string_view(guid) == kBbSendMessage) add_manager_message(op);
        const int n = add_op(op);
        for (const auto& pv : vals) {
            set_value(ref_op(n, "input_param:" + pv.pin), pv.value, pv.is_message);
        }
        return n;
    }

    void link(int parent, const OpRef& source, const OpRef& target, int delay = 0) {
        yyjson_mut_val* op = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), op, "op", "add_behavior_link");
        yyjson_mut_obj_add_int(doc.get(), op, "parent_id", parent);
        if (source.op_idx < 0) {
            yyjson_mut_obj_add_int(doc.get(), op, "from_io_id", source.obj_id);
        } else {
            add_ref(op, "from", source);
        }
        add_ref(op, "to", target);
        if (delay != 0) yyjson_mut_obj_add_int(doc.get(), op, "activation_delay", delay);
        add_op(op);
    }

    void wire(const OpRef& source, const OpRef& target) {
        yyjson_mut_val* op = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), op, "op", "connect_parameter");
        add_ref(op, "source", source);
        add_ref(op, "target", target);
        add_op(op);
    }

    OpRef local(int owner, const char* type_guid, const std::string& name,
                const std::optional<std::string>& val = std::nullopt) {
        yyjson_mut_val* op = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), op, "op", "add_parameter");
        yyjson_mut_obj_add_int(doc.get(), op, "owner_id", owner);
        yyjson_mut_obj_add_str(doc.get(), op, "kind", "local");
        yyjson_mut_obj_add_str(doc.get(), op, "type_guid", type_guid);
        yyjson_mut_obj_add_strcpy(doc.get(), op, "name", name.c_str());
        const int p = add_op(op);
        if (val.has_value()) set_value(ref_op(p, "parameter"), *val);
        return ref_op(p, "parameter");
    }

    OpRef output(const OpRef& node_ref, const char* type_guid, const std::string& name,
                 const char* kind = "out") {
        yyjson_mut_val* op = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), op, "op", "add_parameter");
        add_ref(op, "owner", node_ref);
        yyjson_mut_obj_add_str(doc.get(), op, "kind", kind);
        yyjson_mut_obj_add_str(doc.get(), op, "type_guid", type_guid);
        yyjson_mut_obj_add_strcpy(doc.get(), op, "name", name.c_str());
        const int p = add_op(op);
        return ref_op(p, "parameter");
    }

    OpRef operation(int parent, const char* guid, const char* result_type, const std::string& name,
                    const OpRef& in1, const std::optional<OpRef>& in2 = std::nullopt) {
        OpRef result = local(parent, result_type, name);
        yyjson_mut_val* op = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), op, "op", "add_operation");
        yyjson_mut_obj_add_int(doc.get(), op, "parent_id", parent);
        yyjson_mut_obj_add_str(doc.get(), op, "operation_guid", guid);
        add_ref(op, "in1", in1);
        add_ref(op, "out", result);
        if (in2.has_value()) add_ref(op, "in2", *in2);
        return ref_op(add_op(op), "out");
    }

    OpRef by_name(int parent, const std::string& name, const char* type_guid) {
        OpRef txt = local(parent, kGuidString, name + " Name", name);
        return operation(parent, kOpGetObjectByName, type_guid, name, txt);
    }

    int send(int script, int level_id, const std::string& message, const std::string& to,
             const std::string& name) {
        const int n = node(script, kBbSendMessage, name, {{"Message", message, true}});
        set_value(ref_op(n, "target"), "object:" + std::to_string(level_id));
        wire(by_name(script, to, kGuidBeObject), ref_op(n, "input_param:Dest"));
        return n;
    }

    OpRef script_entry(int script, std::optional<int> entry) {
        if (entry.has_value()) return ref_id(*entry);
        yyjson_mut_val* op = yyjson_mut_obj(doc.get());
        yyjson_mut_obj_add_str(doc.get(), op, "op", "add_io");
        yyjson_mut_obj_add_int(doc.get(), op, "behavior_id", script);
        yyjson_mut_obj_add_str(doc.get(), op, "kind", "input");
        yyjson_mut_obj_add_str(doc.get(), op, "name", "Start");
        return ref_op(add_op(op), "io");
    }
};

void write_text_file(const std::filesystem::path& p, const std::string& content) {
    std::ofstream out(p, std::ios::binary);
    if (!out) throw std::runtime_error("Cannot write file: " + p.string());
    out.write(content.data(), static_cast<std::streamsize>(content.size()));
}

uint64_t fnv1a_update(uint64_t h, std::string_view data) noexcept {
    for (unsigned char c : data) {
        h ^= static_cast<uint64_t>(c);
        h *= 1099511628211ULL;
    }
    return h;
}

std::string cache_fingerprint(
    const btk::core::Nmo& nmo, const std::filesystem::path& data_dir) {
    uint64_t h1 = 14695981039346656037ULL;
    uint64_t h2 = 0xcbf29ce484222325ULL ^ 0x9e3779b97f4a7c15ULL;
    auto feed = [&](std::string_view sv) {
        h1 = fnv1a_update(h1, sv);
        h2 = fnv1a_update(h2 ^ 0x55aa55aaULL, sv);
    };
    feed("btk-cpp-harness-v1:");
    feed(data_dir.string());
    if (std::filesystem::is_directory(data_dir)) {
        std::vector<std::filesystem::path> tbls;
        for (const auto& entry : std::filesystem::directory_iterator(data_dir)) {
            if (entry.is_regular_file() && entry.path().extension() == ".json") {
                tbls.push_back(entry.path());
            }
        }
        std::sort(tbls.begin(), tbls.end());
        for (const auto& t : tbls) {
            feed(t.filename().string());
            std::error_code ec;
            auto sz = std::filesystem::file_size(t, ec);
            auto mt = std::filesystem::last_write_time(t, ec);
            feed(std::to_string(sz));
            feed(std::to_string(static_cast<int64_t>(mt.time_since_epoch().count())));
        }
    }
    const std::filesystem::path exe(nmo.executable());
    std::error_code ec;
    if (std::filesystem::is_regular_file(exe, ec)) {
        feed(std::filesystem::weakly_canonical(exe, ec).string());
        feed(std::to_string(std::filesystem::file_size(exe, ec)));
        feed(std::to_string(static_cast<int64_t>(
            std::filesystem::last_write_time(exe, ec).time_since_epoch().count())));
    } else {
        feed(nmo.executable());
    }
    std::ostringstream oss;
    oss << std::hex << std::setfill('0') << std::setw(12) << (h1 ^ h2);
    return oss.str().substr(0, 12);
}

std::filesystem::path make_temp_dir(std::string_view prefix) {
    static std::atomic<uint64_t> counter{0};
    const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto dir = std::filesystem::temp_directory_path() /
                     (std::string(prefix) + std::to_string(now) + "_" +
                      std::to_string(++counter));
    std::filesystem::create_directories(dir);
    return dir;
}

} // namespace

std::map<std::string, std::string> harness_run_env(const btk::core::Nmo& nmo) {
    std::map<std::string, std::string> env;
    if (auto dd = btk::core::data_dir(std::filesystem::path(nmo.executable()))) {
        env["NMO_DATA_DIR"] = dd->string();
    }
    return env;
}

void write_harness(
    const std::filesystem::path& out,
    const btk::core::Nmo& nmo,
    int sector,
    std::string_view ball,
    const std::optional<std::filesystem::path>& data_dir_opt,
    const std::optional<ProbePlacement>& probe) {
    std::filesystem::path resolved_data;
    if (data_dir_opt.has_value()) {
        resolved_data = std::filesystem::weakly_canonical(*data_dir_opt);
    } else {
        auto dd = btk::core::data_dir(std::filesystem::path(nmo.executable()));
        if (!dd.has_value()) {
            throw std::runtime_error("Could not locate libnmo data dir (set NMO_DATA_DIR)");
        }
        resolved_data = std::filesystem::weakly_canonical(*dd);
    }

    btk::core::ProcessOptions popts;
    popts.env_overrides["NMO_DATA_DIR"] = resolved_data.string();

    auto run_nmo = [&](const std::vector<std::string>& args) -> std::string {
        std::vector<std::string> argv;
        argv.reserve(args.size() + 1);
        argv.push_back(nmo.executable());
        argv.insert(argv.end(), args.begin(), args.end());
        auto res = btk::core::run_process(argv, popts);
        if (res.exit_code != 0) {
            throw std::runtime_error(
                "nmo harness build failed: " +
                (res.stderr_text.empty() ? res.stdout_text : res.stderr_text));
        }
        return res.stdout_text;
    };

    const auto work = make_temp_dir("btk-harness-work-");
    struct Cleanup {
        std::filesystem::path d;
        ~Cleanup() { std::error_code ec; std::filesystem::remove_all(d, ec); }
    } cleanup{work};

    // 1) Manifest JSON
    std::string manifest = R"({
"version":1,
"document":{"name":"Test Base"},
"scenes":[{
  "name":"Test Base",
  "environment":{"background_color":[0,0,0,1]},
  "objects":[
    {"name":"Test Camera","class":"CKCamera","transform":{"position":[0,1000000,0]}},
    {"name":"Level","class":"CKBeObject","scripts":[
      {"name":"Test Start"},
      {"name":"Loading_Manager","active":false}
    ]},
    {"name":"GameSettings","class":"CKDataArray"},
    {"name":"DB_Options","class":"CKDataArray"},
    {"name":"Version","class":"CKDataArray"},
    {"name":"MainLoading","class":"CKDataArray"},
    {"name":"Loading_Parameter","class":"CKDataArray"},
    {"name":"RegisterNMO","class":"CKDataArray"}
  ]
}]
})";
    if (probe) {
        std::string entries = R"(,{"name":"Probe Spawn"})";
        if (probe->rehearsal) entries += R"(,{"name":"Probe Rehearsal"})";
        for (size_t i = 0; i < probe->steps.size(); ++i)
            entries += ",{\"name\":\"Probe Step " + std::to_string(i) + "\"}";
        manifest.insert(manifest.find(']', manifest.find("\"scripts\"")), entries);
    }
    write_text_file(work / "manifest.json", manifest);
    std::filesystem::path current = work / "objects.cmo";
    run_nmo({"patch", "apply", "--project", (work / "manifest.json").string(), "-o", current.string()});

    // 2) Fill static data arrays
    const std::vector<std::pair<std::string, std::string>> tables = {
        {"GameSettings", R"({"columns":[
          {"name":"Display Driver","type":"int"},{"name":"ScreenMode","type":"int"},
          {"name":"Registry Path","type":"string"},{"name":"relative File Path","type":"string"},
          {"name":"Database Name","type":"string"},
          {"name":"Player Active?","type":"parameter","parameter":"1AD52A8E-5E741920"},
          {"name":"Godmode?","type":"parameter","parameter":"1AD52A8E-5E741920"},
          {"name":"Debug?","type":"parameter","parameter":"1AD52A8E-5E741920"},
          {"name":"Fullversion?","type":"int"},{"name":"Language","type":"int"},
          {"name":"Volume","type":"float"},{"name":"Debug Font","type":"int"},
          {"name":"Tutorial?","type":"parameter","parameter":"1AD52A8E-5E741920"},
          {"name":"LowMemory","type":"parameter","parameter":"1AD52A8E-5E741920"},
          {"name":"Evaluation","type":"parameter","parameter":"1AD52A8E-5E741920"}
        ],"rows":[[0,0,"Software\\Ballance\\","","Database.tdb",false,true,false,0,1,0.0,0,false,false,false]]})"},
        {"DB_Options", R"({"columns":[
          {"name":"Volume","type":"float"},{"name":"Synch to Screen?","type":"int"},
          {"name":"Key Forward","type":"int"},{"name":"Key Backward","type":"int"},
          {"name":"Key Left","type":"int"},{"name":"Key Right","type":"int"},
          {"name":"Key Rotate Cam","type":"int"},{"name":"Key Lift Cam","type":"int"},
          {"name":"Invert Cam Rotation?","type":"int"},{"name":"LastPlayer","type":"string"},
          {"name":"CloudLayer?","type":"int"}
        ],"rows":[[1.0,0,68,69,70,71,39,53,0,"name",1]]})"},
        {"Version", R"({"columns":[{"name":"Version String","type":"string"}],"rows":[["v1.1"]]})"},
        {"MainLoading", R"({"columns":[
          {"name":"rel.Path","type":"string"},{"name":"NMO-Name","type":"string"},
          {"name":"Start init_Script?","type":"parameter","parameter":"1AD52A8E-5E741920"}
        ],"rows":[
          ["3D Entities\\","Language.nmo",false],
          ["3D Entities\\","Sound.nmo",true],
          ["3D Entities\\","Menu.nmo",false],
          ["3D Entities\\","Gameplay.nmo",true],
          ["3D Entities\\","AnimTrafo.nmo",true],
          ["3D Entities\\","Camera.nmo",false],
          ["3D Entities\\","Levelinit.nmo",true],
          ["3D Entities\\","Balls.nmo",true]
        ]})"},
        {"RegisterNMO", R"({"columns":[
          {"name":"All_Group","type":"parameter","parameter":"5C0F151B-6F0547FD"},
          {"name":"Load ID","type":"int"}
        ],"rows":[]})"},
    };

    for (const auto& [tname, tjson] : tables) {
        write_text_file(work / "table.json", tjson);
        const auto filled = work / (tname + ".cmo");
        run_nmo({"data", "fill", "--name", tname, "--table", (work / "table.json").string(),
                 current.string(), "-o", filled.string()});
        current = filled;
    }

    // Read object IDs
    const std::string list_out = run_nmo({"-f", "json", "object", "list", current.string()});
    auto list_doc = btk::core::JsonDoc::parse(list_out);
    std::map<std::string, int> ids;
    yyjson_val* data_obj = yyjson_obj_get(list_doc.root(), "data");
    yyjson_val* objs = data_obj ? yyjson_obj_get(data_obj, "objects") : nullptr;
    if (objs && yyjson_is_arr(objs)) {
        std::size_t i, m;
        yyjson_val* v;
        yyjson_arr_foreach(objs, i, m, v) {
            auto nm = btk::core::json_str(v, "name");
            auto id = btk::core::json_int(v, "id");
            if (nm && id) ids[std::string(*nm)] = static_cast<int>(*id);
        }
    }

    // Fill Loading_Parameter referencing MainLoading
    const std::string lp_json =
        R"({"columns":[)"
        R"({"name":"ParameterArray","type":"parameter","parameter":"024D52F1-678223B2"},)"
        R"({"name":"Start","type":"int"},{"name":"End","type":"int"},{"name":"Loading ID","type":"int"}],)"
        R"("rows":[["object:)" + std::to_string(ids.at("MainLoading")) + R"(",0,-1,0]]})";
    write_text_file(work / "table.json", lp_json);
    {
        const auto filled = work / "Loading_Parameter.cmo";
        run_nmo({"data", "fill", "--name", "Loading_Parameter", "--table", (work / "table.json").string(),
                 current.string(), "-o", filled.string()});
        current = filled;
    }

    auto first_input = [&](int script_id) -> std::optional<int> {
        const std::string out_s = run_nmo({"-f", "json", "behavior", "show", std::to_string(script_id), current.string()});
        auto d = btk::core::JsonDoc::parse(out_s);
        yyjson_val* dobj = yyjson_obj_get(d.root(), "data");
        yyjson_val* ins = dobj ? yyjson_obj_get(dobj, "inputs") : nullptr;
        if (ins && yyjson_is_arr(ins) && yyjson_arr_size(ins) > 0) {
            if (auto id = btk::core::json_int(yyjson_arr_get(ins, 0), "id")) {
                return static_cast<int>(*id);
            }
        }
        return std::nullopt;
    };

    // 3) Build Test Start & Loading_Manager scripts
    HarnessPlan plan;
    {
        const int script = ids.at("Test Start");
        const int level_id = ids.at("Level");
        const int cam_id = ids.at("Test Camera");
        const int lm_id = ids.at("Loading_Manager");

        OpRef start = plan.script_entry(script, first_input(script));
        int load = plan.node(script, kBbExecuteScript, "Load Main Files",
            {{"Reset ?", "TRUE"}, {"Script", "object:" + std::to_string(lm_id)}});
        int build = plan.node(script, kBbExecuteScript, "Build Level", {{"Reset ?", "TRUE"}});
        plan.wire(plan.by_name(script, "Levelinit_build", kGuidScript), ref_op(build, "input_param:Script"));
        int ingame = plan.node(script, kBbActivateScript, "Start Gameplay", {{"Reset ?", "TRUE"}});
        plan.wire(plan.by_name(script, "Gameplay_Ingame", kGuidScript), ref_op(ingame, "input_param:Script"));
        int sound = plan.send(script, level_id, "Start Level", "All_Sound", "Start Level Sound");
        int view = plan.node(script, kBbSetActiveCamera, "Black View");
        plan.set_value(ref_op(view, "target"), "object:" + std::to_string(cam_id));

        plan.link(script, start, ref_op(view, "input:In"));
        plan.link(script, ref_op(view, "output:Out"), ref_op(load, "input:In"));
        OpRef last = ref_op(load, "output:Out");

        if (sector > 1 || ball != "Wood") {
            const std::vector<std::pair<std::string, const char*>> all_level = {
                {"Levelfile", kGuidString}, {"StartBall", kGuidString},
                {"StartResetpoint", kGuidInteger}, {"Sky", kGuidString},
                {"Light", kGuidColor}, {"Skytranslation", kGuidVector2D},
                {"LevelBonus", kGuidInteger}, {"Music", kGuidInteger},
            };
            OpRef levels = plan.by_name(script, "AllLevel", kGuidArray);
            int row = plan.node(script, kBbGetRow, "Get Level 1", {{"Row Index", "0"}});
            plan.wire(levels, ref_op(row, "target"));
            std::vector<OpRef> cells;
            for (const auto& [cname, cguid] : all_level) {
                cells.push_back(plan.output(ref_op(row, "node"), cguid, cname));
            }
            int start_at = plan.node(script, kBbSetRow, "Start At Sector " + std::to_string(sector), {{"Row Index", "0"}});
            plan.wire(levels, ref_op(start_at, "target"));
            OpRef given_ball = plan.local(script, kGuidString, "Start Ball", "Ball_" + std::string(ball));
            OpRef given_rp = plan.local(script, kGuidInteger, "Start Resetpoint", std::to_string(sector - 1));
            for (std::size_t ci = 0; ci < all_level.size(); ++ci) {
                const auto& [cname, cguid] = all_level[ci];
                OpRef src = cells[ci];
                if (cname == "StartBall") src = given_ball;
                else if (cname == "StartResetpoint") src = given_rp;
                plan.wire(src, plan.output(ref_op(start_at, "node"), cguid, cname, "in"));
            }
            plan.link(script, last, ref_op(row, "input:In"));
            plan.link(script, ref_op(row, "output:Found"), ref_op(start_at, "input:In"));
            last = ref_op(start_at, "output:Out");
        }

        plan.link(script, last, ref_op(build, "input:In"));
        plan.link(script, ref_op(build, "output:Out"), ref_op(ingame, "input:In"));
        plan.link(script, ref_op(ingame, "output:Out"), ref_op(sound, "input:In"));
        last = ref_op(sound, "output:Out");

        if (sector > 2) {
            auto then = [&](int n) {
                plan.link(script, last, ref_op(n, "input:In"));
                last = ref_op(n, "output:Out");
            };
            then(plan.node(script, kBbDelayer, "Sectors Up",
                {{"Time to Wait", std::to_string(kFirstCheckpointMs)}}));
            for (int n = 1; n < sector - 1; ++n) {
                then(plan.send(script, level_id, "Checkpoint reached", "All_Gameplay",
                               "Checkpoint " + std::to_string(n) + " Reached"));
                then(plan.node(script, kBbDelayer, "Sector " + std::to_string(n + 1) + " Activated",
                               {{"Time to Wait", std::to_string(kSectorSettleMs)}}));
            }
        }
    }

    // Loading_Manager
    {
        const int script = ids.at("Loading_Manager");
        const int lp_id = ids.at("Loading_Parameter");
        OpRef start = plan.script_entry(script, first_input(script));
        int row = plan.node(script, kBbGetRow, "Get Loading Parameter", {{"Row Index", "0"}});
        plan.set_value(ref_op(row, "target"), "object:" + std::to_string(lp_id));
        OpRef out_arr = plan.output(ref_op(row, "node"), kGuidArray, "ParameterArray");
        OpRef out_start = plan.output(ref_op(row, "node"), kGuidInteger, "Start");
        OpRef out_end = plan.output(ref_op(row, "node"), kGuidInteger, "End");
        (void)plan.output(ref_op(row, "node"), kGuidInteger, "Loading ID");

        int files = plan.node(script, kBbIterator, "Each File", {{"Backward", "FALSE"}});
        plan.wire(out_arr, ref_op(files, "target"));
        plan.wire(out_start, ref_op(files, "input_param:Starting Row"));
        plan.wire(out_end, ref_op(files, "input_param:Ending Row"));
        OpRef col_path = plan.output(ref_op(files, "node"), kGuidString, "rel.Path");
        OpRef col_name = plan.output(ref_op(files, "node"), kGuidString, "NMO-Name");
        OpRef col_init = plan.output(ref_op(files, "node"), kGuidBoolean, "Start init_Script?");

        int load = plan.node(script, kBbObjectLoad, "Load File",
            {{"Add To Current Scene", "TRUE"}, {"Reuse Meshes", "TRUE"}, {"Reuse Materials/Textures", "TRUE"}});
        OpRef fpath = plan.operation(script, kOpAddition, kGuidString, "File Path", col_path, col_name);
        plan.wire(fpath, ref_op(load, "input_param:File"));

        int init = plan.node(script, kBbBinarySwitch, "Has Init Script?");
        plan.wire(col_init, ref_op(init, "input_param:Condition"));

        int stem = plan.node(script, kBbGetSubstring, "File Stem", {{"Start", "0"}});
        plan.wire(col_name, ref_op(stem, "input_param:String"));
        OpRef nlen = plan.operation(script, kOpGetLength, kGuidInteger, "Name Length", col_name);
        OpRef four = plan.local(script, kGuidInteger, "Extension Length", "4");
        OpRef slen = plan.operation(script, kOpSubtraction, kGuidInteger, "Stem Length", nlen, four);
        plan.wire(slen, ref_op(stem, "input_param:Length"));
        OpRef suffix = plan.local(script, kGuidString, "Init Suffix", "_Init");
        OpRef init_name = plan.operation(
            script, kOpAddition, kGuidString, "Init Name", ref_op(stem, "output_param:SubString"), suffix);
        int activate = plan.node(script, kBbActivateScript, "Start Init Script", {{"Reset ?", "TRUE"}});
        plan.wire(
            plan.operation(script, kOpGetObjectByName, kGuidScript, "Init Script", init_name),
            ref_op(activate, "input_param:Script"));

        plan.link(script, start, ref_op(row, "input:In"));
        plan.link(script, ref_op(row, "output:Found"), ref_op(files, "input:In"));
        plan.link(script, ref_op(files, "output:Loop Out"), ref_op(load, "input:Load"));
        plan.link(script, ref_op(load, "output:Loaded"), ref_op(init, "input:In"));
        plan.link(script, ref_op(load, "output:Failed"), ref_op(files, "input:Loop In"));
        plan.link(script, ref_op(init, "output:True"), ref_op(stem, "input:In"));
        plan.link(script, ref_op(init, "output:False"), ref_op(files, "input:Loop In"));
        plan.link(script, ref_op(stem, "output:Out"), ref_op(activate, "input:In"));
        plan.link(script, ref_op(activate, "output:Out"), ref_op(files, "input:Loop In"));
    }

    std::vector<std::string> physicalizers;
    if (probe) {
        const auto table = btk::core::JsonDoc::parse(run_nmo({"-f", "json", "data", "dump", "--name",
            "Physicalize_GameBall", (probe->game / "3D Entities/Balls.nmo").string()}));
        auto* rows = yyjson_obj_get(yyjson_obj_get(table.root(), "data"), "rows");
        const auto name = "Ball_" + std::string(ball);
        yyjson_val* row = nullptr;
        for (std::size_t i = 0; i < yyjson_arr_size(rows); ++i) {
            auto* candidate = yyjson_arr_get(rows, i);
            auto* label = yyjson_get_str(yyjson_arr_get(candidate, 0));
            if (label && name == label) { row = candidate; break; }
        }
        if (yyjson_arr_size(row) < 7 || !yyjson_is_str(yyjson_arr_get(row, 4)))
            throw std::runtime_error("missing retail physics for " + name);
        auto number = [](double v) { std::ostringstream o; o << std::setprecision(17) << v; return o.str(); };
        auto xyz = [&](auto p) { return number(p.x) + "," + number(p.y) + "," + number(p.z); };
        auto param = [&](int i) { return number(yyjson_get_num(yyjson_arr_get(row, i))); };
        auto place = [&](const char* script_name, const char* phys_name, btk::core::Vec3d pos,
                         int frames, btk::core::Vec3d velocity) {
            physicalizers.emplace_back(phys_name);
            const int script = ids.at(script_name);
            auto entry = plan.script_entry(script, first_input(script));
            int delay = plan.node(script, kBbDelayer, "Wait For Native Sector",
                                  {{"Time to Wait", number(6000 + harness_setup_ms(sector) + frames * 16.667)}});
            int position = plan.node(script, "E456E78A-456789AA", "Place Probe Ball", {{"Position", xyz(pos)}});
            auto target = plan.local(script, kGuidString, "Probe Ball Name", name);
            auto entity = plan.operation(script, "428009B4-1CAA5C78", "5B8A05D5-31EA28D4", "Probe Ball", target);
            plan.wire(entity, ref_op(position, "target"));
            plan.link(script, entry, ref_op(delay, "input:In"));
            int physics = plan.node(script, "7522370E-37EC15EC", phys_name, {
                {"Friction", param(1)}, {"Elasticity", param(2)}, {"Mass", param(3)},
                {"Collision Group", yyjson_get_str(yyjson_arr_get(row, 4))}, {"Linear Speed Dampening", param(5)},
                {"Rot Speed Dampening", param(6)}, {"Automatic Calculate Mass Center", "FALSE"}, {"Collision Surface", name}});
            plan.wire(entity, ref_op(physics, "target"));
            plan.set_value(ref_op(physics, "local_param:Convex Count"), "0");
            plan.set_value(ref_op(physics, "local_param:Ball Count"), "1");
            plan.link(script, ref_op(delay, "output:Out"), ref_op(physics, "input:Unphysicalize"));
            plan.link(script, ref_op(physics, "output:Out2"), ref_op(position, "input:In"));
            plan.link(script, ref_op(position, "output:Out"), ref_op(physics, "input:Physicalize"));
            const double speed = std::hypot(velocity.x, velocity.y, velocity.z);
            if (speed > 0) {
                int impulse = plan.node(script, "0C7E39BB-16DB20D5", "Launch Probe Ball",
                    {{"Position", "0,0,0"}, {"Direction", xyz(velocity)},
                     {"Impulse", number(speed * yyjson_get_num(yyjson_arr_get(row, 3)))}});
                plan.wire(entity, ref_op(impulse, "target"));
                plan.wire(entity, ref_op(impulse, "input_param:Referential"));
                plan.link(script, ref_op(physics, "output:Out1"), ref_op(impulse, "input:In"));
            }
        };
        place("Probe Spawn", "Probe Ball Physics", probe->position, probe->delay_frames, probe->velocity);
        for (size_t i = 0; i < probe->steps.size(); ++i) {
            const auto& step = probe->steps[i];
            auto name = "Probe Step " + std::to_string(i);
            place(name.c_str(), (name + " Physics").c_str(), step.position, step.delay_frames, step.velocity);
        }
        if (probe->rehearsal) place("Probe Rehearsal", "Rehearsal Ball Physics", *probe->rehearsal, 0, {});
    }
    auto scripted = work / "scripted.cmo";
    yyjson_mut_val* root = yyjson_mut_obj(plan.doc.get());
    yyjson_mut_doc_set_root(plan.doc.get(), root);
    yyjson_mut_obj_add_int(plan.doc.get(), root, "version", 2);
    yyjson_mut_obj_add_strcpy(plan.doc.get(), root, "input", current.string().c_str());
    yyjson_mut_obj_add_strcpy(plan.doc.get(), root, "output", scripted.string().c_str());
    yyjson_mut_obj_add_val(plan.doc.get(), root, "operations", plan.ops);
    write_text_file(work / "plan.json", plan.doc.dump());
    run_nmo({"patch", "apply", (work / "plan.json").string()});

    if (probe) {
        HarnessPlan shape;
        auto* doc = shape.doc.get();
        for (const auto& name : physicalizers) {
            const auto found = btk::core::JsonDoc::parse(run_nmo({"-f","json","behavior","find","--name",name,scripted.string()}));
            auto* results = yyjson_obj_get(yyjson_obj_get(found.root(),"data"),"results");
            const int block = static_cast<int>(btk::core::json_int(yyjson_arr_get(results,0),"id").value());
            const auto detail = btk::core::JsonDoc::parse(run_nmo({"-f","json","behavior","show",std::to_string(block),scripted.string()}));
            auto* params = yyjson_obj_get(yyjson_obj_get(detail.root(),"data"),"input_parameters");
            bool removed = false;
            for (std::size_t i = 0; i < yyjson_arr_size(params); ++i) {
                auto* param = yyjson_arr_get(params,i);
                if (btk::core::json_str(param,"name").value_or("") != "Convex") continue;
                auto* remove = yyjson_mut_obj(doc);
                yyjson_mut_obj_add_str(doc, remove, "op", "remove_parameter");
                yyjson_mut_obj_add_int(doc, remove, "parameter_id", btk::core::json_int(param,"id").value());
                yyjson_mut_obj_add_bool(doc, remove, "detach", true);
                shape.add_op(remove);
                removed = true;
                break;
            }
            if (!removed) throw std::runtime_error("probe physicalizer lacks Convex input");
            shape.set_value(shape.output(ref_id(block), "48824EAE-2FE47960", "ball position 1", "in"), "0,0,0");
            shape.set_value(shape.output(ref_id(block), "47884C3F-432C2C20", "ball radius 1", "in"), "2");
        }
        auto* patch = yyjson_mut_obj(doc);
        yyjson_mut_doc_set_root(doc, patch);
        yyjson_mut_obj_add_int(doc,patch,"version",2);
        yyjson_mut_obj_add_strcpy(doc,patch,"input",scripted.string().c_str());
        scripted = work / "shaped.cmo";
        yyjson_mut_obj_add_strcpy(doc,patch,"output",scripted.string().c_str());
        yyjson_mut_obj_add_val(doc,patch,"operations",shape.ops);
        write_text_file(work / "shape.json",shape.doc.dump());
        run_nmo({"patch","apply",(work / "shape.json").string()});
    }

    // Atomic publish with collision-free temp name and Windows-safe overwrite
    std::filesystem::create_directories(out.parent_path());
    static std::atomic<uint64_t> s_seq{0};
    const auto tmp_out = out.parent_path() / (".harness-" + std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count()) + "-" +
        std::to_string(++s_seq) + ".cmo");
    std::filesystem::copy_file(scripted, tmp_out, std::filesystem::copy_options::overwrite_existing);
    std::error_code ren_ec;
    std::filesystem::rename(tmp_out, out, ren_ec);
    if (ren_ec) {
        std::error_code rm_ec;
        std::filesystem::remove(out, rm_ec);
        std::filesystem::rename(tmp_out, out);
    }
}

std::filesystem::path ensure_harness(
    const btk::core::Nmo& nmo, int sector, std::string_view ball) {
    auto dd = btk::core::data_dir(std::filesystem::path(nmo.executable()));
    if (!dd.has_value()) {
        throw std::runtime_error("Could not locate libnmo data dir (set NMO_DATA_DIR)");
    }
    const auto resolved_data = std::filesystem::weakly_canonical(*dd);
    const std::string fp = cache_fingerprint(nmo, resolved_data);
    const auto cache_dir = std::filesystem::temp_directory_path() / "ballance-harness-cpp";
    const auto out = cache_dir /
        ("harness_" + fp + "_s" + std::to_string(sector) + "_" + std::string(ball) + ".cmo");
    if (!std::filesystem::is_regular_file(out)) {
        write_harness(out, nmo, sector, ball, resolved_data);
    }
    return out;
}

} // namespace btk::runtime
