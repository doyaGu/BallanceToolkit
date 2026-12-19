#include "cli_common.hpp"
#include "btk/autoplay/session.hpp"
#include "btk/core/project.hpp"
#include "btk/verify/playback.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace btk::cli {
namespace {
template <class... Args> void fields(std::istream& in, Args&... args) {
    if (!(in >> ... >> args) || (in >> std::ws && !in.eof()))
        throw std::invalid_argument("invalid TAS command arguments");
}
} // namespace
int cmd_tas_session(const std::vector<std::string>& raw) {
    auto args = parse_args(raw, {}, {{"-w", "--workers"}});
    auto game = require_game(args, "tas session");
    auto level = resolve_level(args.require_positional(0, "level"), game).path;
    auto digest = core::sha256_file(level);
    auto workers = args.get_int("--workers", 1);
    if (workers < 1 || workers > 32) throw std::invalid_argument("expected 1 to 32 workers");
    struct Work {
        std::filesystem::path dir;
        ~Work() {
            std::error_code ec;
            std::filesystem::remove_all(dir, ec);
        }
    } work{resolve_work_dir({}, "tas")};
    auto opening = autoplay::PoolSim::start(resolve_nmo(args), game, level, work.dir, 1, "Wood", workers);
    autoplay::TasSession session(opening);
    std::ifstream script;
    if (auto file = args.get("--script")) {
        script.open(*file);
        if (!script) throw std::invalid_argument("cannot read TAS script");
    }
    auto report = [&] {
        auto& s = session.state();
        std::cout << std::setprecision(12) << "{\"backend\":\"ivp-region\",\"frame\":" << s.frame
                  << ",\"slots\":" << session.slots() << ",\"deaths\":" << s.deaths
                  << ",\"checkpoints\":" << s.checkpoints
                  << ",\"finished\":" << (s.finished ? "true" : "false") << ",\"position\":[" << s.at.x
                  << "," << s.at.y << "," << s.at.z << "]}" << std::endl;
    };
    report();
    std::string line;
    while (std::getline(script.is_open() ? script : std::cin, line)) {
        std::istringstream in(line);
        std::string op, name;
        if (!(in >> op) || op.starts_with("#")) continue;
        if (op == "quit") break;
        try {
            if (op == "step") {
                int frames, mask;
                fields(in, frames, mask);
                session.step(frames, mask);
            } else if (op == "search") {
                core::Vec3d target{};
                int hold, depth, width;
                fields(in, target.x, target.y, target.z, hold, depth, width);
                session.search(target, hold, depth, width);
            } else if (op == "save" || op == "load" || op == "drop") {
                fields(in, name);
                if (op == "save")
                    session.save(name);
                else if (op == "load")
                    session.load(name);
                else
                    session.drop(name);
            } else if (op == "export") {
                auto path = std::quoted(name);
                fields(in, path);
                if (std::filesystem::exists(name)) throw std::invalid_argument("output already exists");
                verify::ClientPlayback tape;
                tape.map_digest = digest;
                tape.first = session.first();
                tape.last = session.state().frame;
                core::write_text_atomic(name, verify::input_movie(tape, session.keys()));
            } else
                throw std::invalid_argument("unknown TAS command");
            report();
        } catch (const std::invalid_argument& e) {
            if (script.is_open()) throw;
            std::cerr << e.what() << std::endl;
        }
    }
    return 0;
}
} // namespace btk::cli
