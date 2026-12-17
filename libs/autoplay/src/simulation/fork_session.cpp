#include "fork_session.hpp"
#include "btk/core/json_util.hpp"

#include <stdexcept>
#ifndef _WIN32
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <fcntl.h>
#include <poll.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace btk::autoplay {
namespace {

struct Pipes {
    char dir[32] = "/tmp/btk-fork-XXXXXX";
    std::string input, output;
    ~Pipes() {
        if (!input.empty()) ::unlink(input.c_str());
        if (!output.empty()) ::unlink(output.c_str());
        if (!input.empty()) ::rmdir(dir);
    }
    void create() {
        if (!::mkdtemp(dir)) throw std::runtime_error("cannot create fork directory");
        input = std::string(dir) + "/in";
        output = std::string(dir) + "/out";
        if (::mkfifo(input.c_str(), 0600) || ::mkfifo(output.c_str(), 0600))
            throw std::runtime_error("cannot create fork pipes");
    }
};

struct Child {
    int in = -1, out = -1;
    std::string buffer;
    ~Child() {
        if (in >= 0) ::close(in);
        if (out >= 0) ::close(out);
    }

    void connect(const Pipes& pipes) {
        out = ::open(pipes.output.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (out < 0) throw std::runtime_error("cannot open fork output");
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while ((in = ::open(pipes.input.c_str(), O_WRONLY | O_NONBLOCK | O_CLOEXEC)) < 0) {
            if ((errno != ENXIO && errno != EINTR) || std::chrono::steady_clock::now() >= deadline)
                throw std::runtime_error("cannot connect to forked nmo");
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
        if (::fcntl(in, F_SETFL, 0) < 0) throw std::runtime_error("cannot configure fork input");
    }

    void write_line(std::string line) {
        line += '\n';
        std::string_view bytes(line);
        while (!bytes.empty()) {
            auto n = ::write(in, bytes.data(), bytes.size());
            if (n < 0 && errno == EINTR) continue;
            if (n <= 0) throw std::runtime_error("forked nmo stopped reading");
            bytes.remove_prefix(n);
        }
    }

    std::string receive() {
        for (;;) {
            auto end = buffer.find('\n');
            if (end != std::string::npos) {
                auto line = buffer.substr(0, end);
                buffer.erase(0, end + 1);
                return line;
            }
            pollfd fd{out, POLLIN, 0};
            int ready = ::poll(&fd, 1, 60000);
            if (ready < 0 && errno == EINTR) continue;
            if (ready <= 0) throw std::runtime_error("forked nmo did not respond");
            char block[16384];
            auto n = ::read(out, block, sizeof(block));
            if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
            if (n <= 0) throw std::runtime_error("forked nmo closed output");
            buffer.append(block, n);
        }
    }
};

std::string receive_root(btk::core::PipeProcess& root) {
    std::string state;
    if (!root.read_line(state)) throw std::runtime_error("nmo control process exited");
    return state;
}

}  // namespace

struct ForkSession::Node {
    std::shared_ptr<Node> parent;
    std::vector<std::string> commands;
    std::unique_ptr<Child> child;
    int64_t last_used = 0;
};

std::string ForkSession::exchange(btk::core::PipeProcess& root, std::string_view payload,
                                  std::string_view op, int64_t id) {
    auto doc = btk::core::JsonDoc::parse(payload);
    auto* req = doc.root();
    const auto node = yyjson_get_sint(yyjson_obj_get(req, "node"));
    auto reply = std::string(R"({"ok":true,"id":)") + std::to_string(id);
    if (op == "setup") {
        if (auto* cmd = yyjson_get_str(yyjson_obj_get(req, "command"))) root.write_line(cmd);
        initial_ = receive_root(root);
        return reply + R"(,"state":)" + initial_ + "}";
    }
    auto release = [&](int64_t handle) {
        auto it = nodes_.find(handle);
        if (it != nodes_.end()) {
            it->second->child.reset();
            nodes_.erase(it);
        }
    };
    if (op == "release") release(node);
    else if (op == "release_batch") {
        size_t i, count;
        yyjson_val* value;
        yyjson_arr_foreach(yyjson_obj_get(req, "nodes"), i, count, value)
            release(yyjson_get_sint(value));
    } else if (op == "close") {
        nodes_.clear();
        root.write_line("quit");
    } else if (op == "root") {
        nodes_[id] = std::make_shared<Node>();
        return reply + R"(,"node":)" + std::to_string(id) + R"(,"state":)" + initial_ + "}";
    } else if (op == "advance" || op == "probe") {
        // Keep a bounded set of live children. Recreate evicted prefixes from
        // the nearest live ancestor without mutating the ancestor's game.
        auto next = std::make_shared<Node>();
        next->parent = nodes_.at(node);
        auto source = next->parent;
        std::vector<Node*> replay;
        while (source->parent && !source->child) {
            replay.push_back(source.get());
            source = source->parent;
        }
        source->last_used = id;
        auto send = [&](const std::string& line) {
            if (source->child) source->child->write_line(line);
            else root.write_line(line);
        };
        auto receive = [&] { return source->child ? source->child->receive() : receive_root(root); };
        Child* active = nullptr;
        std::string state;
        auto* commands = yyjson_obj_get(req, "commands");
        auto* first = yyjson_get_str(yyjson_arr_get_first(commands));
        const bool lookahead = first && std::string_view(first).rfind("lookahead ", 0) == 0;
        if (!lookahead || !replay.empty()) {
            Pipes pipes;
            pipes.create();
            send("fork " + pipes.input + " " + pipes.output);
            next->child = std::make_unique<Child>();
            active = next->child.get();
            active->connect(pipes);
            state = active->receive();
            receive();
            for (auto it = replay.rbegin(); it != replay.rend(); ++it)
                for (const auto& command : (*it)->commands) {
                    active->write_line(command);
                    state = active->receive();
                }
        }
        size_t i, count;
        yyjson_val* value;
        yyjson_arr_foreach(commands, i, count, value) {
            std::string cmd(yyjson_get_str(value));
            if (cmd.rfind("lookahead ", 0) == 0) {
                cmd.replace(0, 10, "probe ");
                if (active) active->write_line(cmd);
                else send(cmd);
                auto sample = active ? active->receive() : receive();
                if (!yyjson_obj_get(btk::core::JsonDoc::parse(sample).root(), "probe"))
                    throw std::runtime_error("missing nmo probe sample");
                if (active) active->receive();
                else receive();
                return reply + R"(,"sample":)" + sample + "}";
            }
            if (!active) throw std::logic_error("unexpected fork probe command");
            active->write_line(cmd);
            state = active->receive();
            next->commands.push_back(std::move(cmd));
        }
        if (op == "probe") return reply + R"(,"state":)" + state + "}";
        next->last_used = id;
        nodes_[id] = next;
        Node* oldest = next.get();
        size_t live = 0;
        for (auto& item : nodes_) {
            auto* candidate = item.second.get();
            if (!candidate->child) continue;
            ++live;
            if (candidate->last_used < oldest->last_used) oldest = candidate;
        }
        if (live > 12) oldest->child.reset();
        return reply + R"(,"node":)" + std::to_string(id) + R"(,"state":)" + state + "}";
    } else throw std::logic_error("unsupported fork operation: " + std::string(op));
    return reply + "}";
}
}  // namespace btk::autoplay
#else
std::string btk::autoplay::ForkSession::exchange(btk::core::PipeProcess&, std::string_view,
                                                std::string_view, int64_t) {
    throw std::runtime_error("fork requires POSIX");
}
#endif
