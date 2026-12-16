#include "btk/autoplay/pool.hpp"
#include "fork_session.hpp"
#include "btk/autoplay/objectives.hpp"

#include <algorithm>
#include <unordered_map>

namespace btk::autoplay {
namespace {

bool is_fatal_pool_error(std::string_view err) noexcept {
    return err == "worker_retired" || err == "pool_unavailable" || err == "rollback_failed";
}

bool op_uses_bodies(std::string_view op) noexcept {
    return op == "wait_any" || op == "setup" || op == "root" ||
           op == "advance" || op == "advance_tree" || op == "probe" || op == "wait";
}

/// Extracts `"bodies":[...]` substrings before yyjson parsing so large body arrays stay
/// raw strings for zero-copy `non_ball_bodies_key()` hashing and lazy decoding.
SimPool::Reply decode_reply_defer_bodies(const std::string& line, bool defer) {
    SimPool::Reply out;
    if (!defer) {
        out.doc = btk::core::JsonDoc::parse(line);
        return out;
    }
    constexpr std::string_view kMarker = "\"bodies\":[";
    std::size_t idx = line.find(kMarker);
    if (idx == std::string::npos) {
        out.doc = btk::core::JsonDoc::parse(line);
        return out;
    }

    std::string patched;
    patched.reserve(line.size());
    std::vector<std::string> raws;
    std::size_t pos = 0;
    const std::size_t n = line.size();
    bool ok = true;

    while (idx != std::string::npos) {
        const std::size_t start = idx + 9; // points at '['
        if (start + 1 >= n) { ok = false; break; }
        const char nxt = line[start + 1];
        std::size_t end = 0;
        std::string raw;
        if (nxt == ']') {
            end = start + 2;
            raw = "[]";
        } else if (nxt == '[') {
            const std::size_t close = line.find("]]", start + 1);
            if (close == std::string::npos) { ok = false; break; }
            end = close + 2;
            if (end >= n || (line[end] != ',' && line[end] != '}')) { ok = false; break; }
            raw.assign(line, start, end - start);
            if (raw.find('\\') != std::string::npos) { ok = false; break; }
            std::size_t quotes = 0;
            for (char c : raw) if (c == '"') ++quotes;
            if (quotes & 1u) { ok = false; break; }
        } else {
            ok = false;
            break;
        }
        patched.append(line, pos, start - pos);
        patched.append(std::to_string(raws.size()));
        raws.push_back(std::move(raw));
        pos = end;
        idx = line.find(kMarker, pos);
    }

    if (!ok) {
        out.doc = btk::core::JsonDoc::parse(line);
        return out;
    }
    patched.append(line, pos, n - pos);
    try {
        out.doc = btk::core::JsonDoc::parse(patched);
        out.raw_bodies_pool = std::move(raws);
        return out;
    } catch (...) {
        out.raw_bodies_pool.clear();
        out.doc = btk::core::JsonDoc::parse(line);
        return out;
    }
}

void add_string_array(yyjson_mut_doc* doc, yyjson_mut_val* parent, const char* key,
                      const std::vector<std::string>& vals) {
    yyjson_mut_val* arr = yyjson_mut_arr(doc);
    for (const auto& s : vals) {
        yyjson_mut_arr_add_strn(doc, arr, s.data(), s.size());
    }
    yyjson_mut_obj_add_val(doc, parent, key, arr);
}

void add_i64_array(yyjson_mut_doc* doc, yyjson_mut_val* parent, const char* key,
                   const std::vector<int64_t>& vals) {
    yyjson_mut_val* arr = yyjson_mut_arr(doc);
    for (int64_t v : vals) yyjson_mut_arr_add_sint(doc, arr, v);
    yyjson_mut_obj_add_val(doc, parent, key, arr);
}

} // namespace

// ---------------------------------------------------------------------------
// SimPool
// ---------------------------------------------------------------------------

void select_backend(btk::core::Nmo& nmo, std::string_view backend, int& workers) {
    if (backend != "pool" && backend != "fork" && backend != "auto")
        throw std::invalid_argument("expected auto, fork or pool backend");
    nmo.fork_control = backend == "fork" ||
        (backend == "auto" && !btk::runtime::supports_checkpoint_pool(nmo));
    if (nmo.fork_control) {
#ifdef _WIN32
        throw std::runtime_error("fork requires POSIX, select a pool-capable nmo");
#else
        workers = 1;
#endif
    }
}

SimPool::SimPool(btk::core::PipeProcess proc, int workers)
    : proc_(std::move(proc)), workers_(workers) {}

SimPool::~SimPool() {
    try {
        close();
    } catch (...) {
    }
}

btk::runtime::State SimPool::parse_state_val(yyjson_val* state_obj, const Reply& reply) const {
    if (!state_obj || !yyjson_is_obj(state_obj)) {
        throw std::runtime_error("pool reply missing state object");
    }
    // Check if bodies was spliced to an integer index into reply.raw_bodies_pool
    yyjson_val* bval = yyjson_obj_get(state_obj, "bodies");
    if (bval && yyjson_is_int(bval)) {
        const int64_t bidx = yyjson_get_sint(bval);
        btk::runtime::State st = btk::runtime::read_state(state_obj);
        if (bidx >= 0 && static_cast<std::size_t>(bidx) < reply.raw_bodies_pool.size()) {
            st.raw_bodies = reply.raw_bodies_pool[static_cast<std::size_t>(bidx)];
            st.bodies_decoded = false;
            st.turns_decoded = false;
            st.non_ball_raw_cache.reset();
        }
        return st;
    }
    return btk::runtime::read_state(state_obj);
}

SimPool::Reply SimPool::exchange(
    const std::string& json_payload, std::string_view op_name, int64_t seq) {
    try {
        if (fork_) return decode_reply_defer_bodies(
            fork_->exchange(proc_, json_payload, op_name, seq), op_uses_bodies(op_name));
        proc_.write_line(json_payload);
    } catch (...) {
        broken_ = true;
        throw;
    }
    std::string line;
    if (!proc_.read_line(line)) {
        broken_ = true;
        throw std::runtime_error(
            "native pool exited before answering " + std::string(op_name) + " #" + std::to_string(seq));
    }
    Reply reply = decode_reply_defer_bodies(line, op_uses_bodies(op_name));
    auto rid = btk::core::json_int(reply.root(), "id");
    if (!rid.has_value() || *rid != seq) {
        broken_ = true;
        throw std::runtime_error(
            std::string(op_name) + ": expected reply #" + std::to_string(seq));
    }
    return reply;
}

void SimPool::ensure_ok(const Reply& reply, std::string_view op_name) {
    if (!btk::core::json_bool(reply.root(), "ok").value_or(false)) {
        auto err = btk::core::json_str(reply.root(), "error").value_or("unknown");
        if (is_fatal_pool_error(err)) broken_ = true;
        throw std::runtime_error(std::string(op_name) + ": " + std::string(err));
    }
}

SimPool::Reply SimPool::request_simple(std::string_view op_name) {
    if ((op_name == "status" || op_name == "stats") && !pending_releases_.empty()) flush_releases();
    const int64_t seq = next_seq();
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_sint(doc.get(), root, "id", seq);
    yyjson_mut_obj_add_strn(doc.get(), root, "op", op_name.data(), op_name.size());
    auto reply = exchange(doc.dump(), op_name, seq);
    ensure_ok(reply, op_name);
    return reply;
}

SimPool::Reply SimPool::request_setup(const std::optional<std::string>& command) {
    const int64_t seq = next_seq();
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_sint(doc.get(), root, "id", seq);
    yyjson_mut_obj_add_str(doc.get(), root, "op", "setup");
    if (command.has_value()) {
        yyjson_mut_obj_add_strn(doc.get(), root, "command", command->data(), command->size());
    }
    auto reply = exchange(doc.dump(), "setup", seq);
    ensure_ok(reply, "setup");
    return reply;
}

SimPool::Reply SimPool::request_root(const std::optional<int64_t>& node) {
    const int64_t seq = next_seq();
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_sint(doc.get(), root, "id", seq);
    yyjson_mut_obj_add_str(doc.get(), root, "op", "root");
    if (node.has_value()) yyjson_mut_obj_add_sint(doc.get(), root, "node", *node);
    auto reply = exchange(doc.dump(), "root", seq);
    ensure_ok(reply, "root");
    return reply;
}

SimPool::Reply SimPool::request_advance(
    int64_t node, const std::vector<std::string>& commands, bool bodies) {
    const int64_t seq = next_seq();
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_sint(doc.get(), root, "id", seq);
    yyjson_mut_obj_add_str(doc.get(), root, "op", "advance");
    yyjson_mut_obj_add_sint(doc.get(), root, "node", node);
    add_string_array(doc.get(), root, "commands", commands);
    if (!bodies && supports_bodies_flag_) yyjson_mut_obj_add_bool(doc.get(), root, "bodies", false);
    auto reply = exchange(doc.dump(), "advance", seq);
    ensure_ok(reply, "advance");
    return reply;
}

SimPool::Reply SimPool::request_probe_cmd(
    int64_t node, const std::vector<std::string>& commands, bool bodies) {
    const bool omit = !bodies && supports_bodies_flag_;
    const int64_t seq = next_seq();
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_sint(doc.get(), root, "id", seq);
    yyjson_mut_obj_add_str(doc.get(), root, "op", "probe");
    yyjson_mut_obj_add_sint(doc.get(), root, "node", node);
    add_string_array(doc.get(), root, "commands", commands);
    if (omit) yyjson_mut_obj_add_bool(doc.get(), root, "bodies", false);
    auto reply = exchange(doc.dump(), "probe", seq);
    if (!btk::core::json_bool(reply.root(), "ok").value_or(false)) {
        auto err = btk::core::json_str(reply.root(), "error").value_or("");
        if (omit && !broken_ && err == "invalid_request") {
            supports_bodies_flag_ = false;
            return request_probe_cmd(node, commands, true);
        }
    }
    ensure_ok(reply, "probe");
    return reply;
}

SimPool::Reply SimPool::request_submit_advance(
    int64_t node, const std::vector<std::string>& commands, bool bodies, int worker) {
    const int64_t seq = next_seq();
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_sint(doc.get(), root, "id", seq);
    yyjson_mut_obj_add_str(doc.get(), root, "op", "submit");
    if (worker >= 0) yyjson_mut_obj_add_int(doc.get(), root, "worker", worker);
    yyjson_mut_obj_add_str(doc.get(), root, "action", "advance");
    yyjson_mut_obj_add_sint(doc.get(), root, "node", node);
    add_string_array(doc.get(), root, "commands", commands);
    if (!bodies && supports_bodies_flag_) yyjson_mut_obj_add_bool(doc.get(), root, "bodies", false);
    auto reply = exchange(doc.dump(), "submit", seq);
    ensure_ok(reply, "submit");
    return reply;
}

SimPool::Reply SimPool::request_wait(int64_t job) {
    const int64_t seq = next_seq();
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_sint(doc.get(), root, "id", seq);
    yyjson_mut_obj_add_str(doc.get(), root, "op", "wait");
    yyjson_mut_obj_add_sint(doc.get(), root, "job", job);
    auto reply = exchange(doc.dump(), "wait", seq);
    ensure_ok(reply, "wait");
    return reply;
}

SimPool::Reply SimPool::request_cancel(int64_t job) {
    const int64_t seq = next_seq();
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_sint(doc.get(), root, "id", seq);
    yyjson_mut_obj_add_str(doc.get(), root, "op", "cancel");
    yyjson_mut_obj_add_sint(doc.get(), root, "job", job);
    auto reply = exchange(doc.dump(), "cancel", seq);
    ensure_ok(reply, "cancel");
    return reply;
}

std::vector<int64_t> SimPool::submit_batch(const std::vector<BatchItem>& items) {
    if (items.empty()) return {};
    bool want_omit = false;
    for (const auto& it : items) if (!it.bodies) { want_omit = true; break; }
    const bool send_bodies_false = want_omit && supports_bodies_flag_;

    auto send_once = [&](bool include_bodies_flag) -> Reply {
        const int64_t seq = next_seq();
        btk::core::JsonMutDoc doc;
        yyjson_mut_val* root = yyjson_mut_obj(doc.get());
        yyjson_mut_doc_set_root(doc.get(), root);
        yyjson_mut_obj_add_sint(doc.get(), root, "id", seq);
        yyjson_mut_obj_add_str(doc.get(), root, "op", "submit_batch");
        yyjson_mut_val* arr = yyjson_mut_arr(doc.get());
        for (const auto& it : items) {
            yyjson_mut_val* obj = yyjson_mut_obj(doc.get());
            yyjson_mut_obj_add_strn(doc.get(), obj, "action", it.action.data(), it.action.size());
            yyjson_mut_obj_add_sint(doc.get(), obj, "node", it.node);
            add_string_array(doc.get(), obj, "commands", it.commands);
            if (include_bodies_flag && !it.bodies) {
                yyjson_mut_obj_add_bool(doc.get(), obj, "bodies", false);
            }
            yyjson_mut_arr_append(arr, obj);
        }
        yyjson_mut_obj_add_val(doc.get(), root, "items", arr);
        return exchange(doc.dump(), "submit_batch", seq);
    };

    auto reply = send_once(send_bodies_false);
    if (!btk::core::json_bool(reply.root(), "ok").value_or(false)) {
        auto err = btk::core::json_str(reply.root(), "error").value_or("");
        if (send_bodies_false && !broken_ && err == "invalid_request") {
            supports_bodies_flag_ = false;
            reply = send_once(false);
        }
    }
    ensure_ok(reply, "submit_batch");

    std::vector<int64_t> job_ids;
    yyjson_val* jobs = yyjson_obj_get(reply.root(), "jobs");
    if (jobs && yyjson_is_arr(jobs)) {
        job_ids.reserve(yyjson_arr_size(jobs));
        std::size_t idx, max;
        yyjson_val* v;
        yyjson_arr_foreach(jobs, idx, max, v) {
            job_ids.push_back(btk::core::json_int(v, "job").value_or(-1));
        }
    }
    return job_ids;
}

SimPool::Reply SimPool::wait_any(const std::vector<int64_t>& jobs) {
    const int64_t seq = next_seq();
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_sint(doc.get(), root, "id", seq);
    yyjson_mut_obj_add_str(doc.get(), root, "op", "wait_any");
    add_i64_array(doc.get(), root, "jobs", jobs);
    auto reply = exchange(doc.dump(), "wait_any", seq);
    ensure_ok(reply, "wait_any");

    yyjson_val* results = yyjson_obj_get(reply.root(), "results");
    if (results && yyjson_is_arr(results)) {
        std::size_t idx, max;
        yyjson_val* item;
        yyjson_arr_foreach(results, idx, max, item) {
            if (!btk::core::json_bool(item, "ok").value_or(false)) {
                auto err = btk::core::json_str(item, "error").value_or("");
                if (is_fatal_pool_error(err)) broken_ = true;
            }
        }
    }
    return reply;
}

std::vector<double> SimPool::benchmark_restores(PoolSim& root, int frames) {
    if (root.pool().get() != this || frames < 1 || frames > btk::runtime::kMostFrames)
        throw std::invalid_argument("invalid benchmark source or step length");
    auto parent = root.ensure_source()->node;
    std::vector<double> times;
    std::vector<int64_t> nodes;
    auto command = [&](std::size_t key) {
        return "step " + std::to_string(frames) + " " + std::to_string(kActionKeys.at(key));
    };
    auto collect = [&](yyjson_val* reply, bool advance) {
        times.push_back(static_cast<double>(btk::core::json_int(reply, "restore_ns").value_or(0)) / 1000.0);
        if (!advance) return;
        auto node = btk::core::json_int(reply, "node").value_or(-1);
        if (node < 0) throw std::runtime_error("benchmark advance missing node");
        nodes.push_back(node);
    };
    for (int batch = 0; batch < 3; ++batch) {
        auto first = nodes.size();
        if (workers() == 1) {
            for (std::size_t i = 1; i < kActionKeys.size(); ++i)
                collect(request_advance(parent, {command(i)}).root(), true);
        } else {
            std::vector<BatchItem> items;
            for (std::size_t i = 1; i < kActionKeys.size(); ++i)
                items.push_back({"advance", parent, {command(i)}, true});
            auto pending = submit_batch(items);
            while (!pending.empty()) {
                auto reply = wait_any(pending);
                auto results = yyjson_obj_get(reply.root(), "results");
                if (!yyjson_arr_size(results)) throw std::runtime_error("empty benchmark response");
                std::size_t i, n;
                yyjson_val* item;
                yyjson_arr_foreach(results, i, n, item) {
                    if (std::erase(pending, btk::core::json_int(item, "job").value_or(-1)) != 1)
                        throw std::runtime_error("unexpected benchmark completion");
                    collect(item, true);
                }
            }
        }
        if (nodes.size() - first != 8) throw std::runtime_error("incomplete benchmark batch");
        parent = nodes.back();
        for (std::size_t i = 1; i <= 4; ++i)
            collect(request_probe_cmd(nodes[first], {command(i)}).root(), false);
    }
    flush_releases(nodes);
    return times;
}

void SimPool::flush_releases(const std::vector<int64_t>& extra_nodes) {
    std::vector<int64_t> nodes = std::move(pending_releases_);
    pending_releases_.clear();
    nodes.insert(nodes.end(), extra_nodes.begin(), extra_nodes.end());
    if (nodes.empty() || broken_) return;

    const int64_t seq = next_seq();
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_sint(doc.get(), root, "id", seq);
    if (nodes.size() == 1) {
        yyjson_mut_obj_add_str(doc.get(), root, "op", "release");
        yyjson_mut_obj_add_sint(doc.get(), root, "node", nodes[0]);
        auto reply = exchange(doc.dump(), "release", seq);
        ensure_ok(reply, "release");
    } else {
        yyjson_mut_obj_add_str(doc.get(), root, "op", "release_batch");
        add_i64_array(doc.get(), root, "nodes", nodes);
        auto reply = exchange(doc.dump(), "release_batch", seq);
        ensure_ok(reply, "release_batch");
    }
}

void SimPool::release_handle(std::shared_ptr<PoolHandle>& handle) {
    if (!handle) return;
    handle->references -= 1;
    const bool drop = (handle->references <= 0);
    const int64_t nid = handle->node;
    handle.reset();
    if (drop && !broken_) {
        flush_releases({nid});
    }
}

void SimPool::release_many(std::vector<std::shared_ptr<PoolHandle>>& handles, bool defer) {
    std::vector<int64_t> nodes;
    for (auto& h : handles) {
        if (!h) continue;
        h->references -= 1;
        if (h->references <= 0) nodes.push_back(h->node);
        h.reset();
    }
    if (nodes.empty() || broken_) return;
    if (defer) {
        pending_releases_.insert(pending_releases_.end(), nodes.begin(), nodes.end());
        if (pending_releases_.size() >= kReleaseFlushThreshold) flush_releases();
        return;
    }
    flush_releases(nodes);
}

void SimPool::submit_sims(
    const std::vector<std::pair<std::shared_ptr<PoolSim>, std::string>>& pairs,
    bool bodies) {
    if (pairs.empty()) return;
    if (workers_ <= 1) {
        for (const auto& [sim, cmd] : pairs) sim->send(cmd);
        return;
    }
    std::vector<std::pair<std::shared_ptr<PoolSim>, std::string>> batch;
    std::vector<std::pair<std::shared_ptr<PoolSim>, std::string>> deferred;
    std::unordered_map<const PoolSim*, bool> seen;
    for (const auto& [sim, cmd] : pairs) {
        if (sim->closed_) throw std::runtime_error("pool branch is closed");
        if (sim->handle_ && !sim->job_.has_value() && !seen[sim.get()]) {
            seen[sim.get()] = true;
            batch.emplace_back(sim, cmd);
        } else if (seen[sim.get()]) {
            deferred.emplace_back(sim, cmd);
        } else {
            sim->send(cmd);
        }
    }
    if (!batch.empty()) {
        std::vector<BatchItem> items;
        items.reserve(batch.size());
        for (const auto& [sim, cmd] : batch) {
            items.push_back(BatchItem{"advance", sim->handle_->node, {cmd}, bodies});
        }
        auto jobs = submit_batch(items);
        for (std::size_t i = 0; i < batch.size() && i < jobs.size(); ++i) {
            batch[i].first->job_ = jobs[i];
        }
    }
    for (const auto& [sim, cmd] : deferred) {
        sim->queued_.push_back(cmd);
    }
}

std::vector<SimPool::WaitSimResult> SimPool::wait_sims(
    const std::vector<std::shared_ptr<PoolSim>>& sims) {
    std::unordered_map<int64_t, std::shared_ptr<PoolSim>> by_job;
    std::vector<int64_t> job_ids;
    for (const auto& sim : sims) {
        if (sim->closed_) throw std::runtime_error("pool branch is closed");
        if (sim->job_.has_value()) {
            by_job[*sim->job_] = sim;
            job_ids.push_back(*sim->job_);
        }
    }
    if (job_ids.empty()) return {};

    auto reply = wait_any(job_ids);
    std::vector<WaitSimResult> completed;
    yyjson_val* results = yyjson_obj_get(reply.root(), "results");
    if (results && yyjson_is_arr(results)) {
        std::size_t idx, max;
        yyjson_val* item;
        yyjson_arr_foreach(results, idx, max, item) {
            const int64_t jid = btk::core::json_int(item, "job").value_or(-1);
            auto it = by_job.find(jid);
            if (it == by_job.end()) continue;
            auto sim = it->second;
            sim->job_.reset();
            if (!btk::core::json_bool(item, "ok").value_or(false)) {
                auto err = std::string(btk::core::json_str(item, "error").value_or("job_failed"));
                completed.push_back(WaitSimResult{sim, std::move(err)});
                continue;
            }
            const int64_t new_node = btk::core::json_int(item, "node").value_or(-1);
            auto st = parse_state_val(yyjson_obj_get(item, "state"), reply);
            auto prev = sim->handle_;
            sim->handle_ = std::make_shared<PoolHandle>(PoolHandle{new_node, 1});
            sim->latest_ = st;
            sim->replies_.push_back(std::move(st));
            if (prev) {
                prev->references -= 1;
                if (prev->references <= 0) pending_releases_.push_back(prev->node);
            }
            completed.push_back(WaitSimResult{sim, std::nullopt});
        }
    }
    if (pending_releases_.size() >= kReleaseFlushThreshold) flush_releases();
    return completed;
}

void SimPool::close_many(const std::vector<std::shared_ptr<PoolSim>>& sims, bool defer) {
    std::vector<std::pair<std::optional<int64_t>, std::shared_ptr<PoolHandle>>> closing;
    for (const auto& sim : sims) {
        if (!sim || sim->closed_) continue;
        sim->closed_ = true;
        auto job = sim->job_;
        auto handle = std::move(sim->handle_);
        sim->job_.reset();
        sim->replies_.clear();
        sim->queued_.clear();
        closing.emplace_back(job, std::move(handle));
    }
    if (closing.empty()) return;

    const bool defer_rel = defer && (branches_ > static_cast<int>(closing.size()));
    std::vector<std::shared_ptr<PoolHandle>> handles;
    handles.reserve(closing.size());
    for (auto& [job, handle] : closing) {
        if (job.has_value() && !broken_) {
            try { request_cancel(*job); } catch (...) { broken_ = true; }
        }
        handles.push_back(std::move(handle));
    }
    try { release_many(handles, defer_rel); } catch (...) { broken_ = true; }
    branches_ -= static_cast<int>(closing.size());
    if (branches_ <= 0 && !retain_for_stats_) {
        try { close(); } catch (...) {}
    }
}

std::vector<std::vector<btk::runtime::Probe>> SimPool::probe_many(
    const std::vector<ProbeRequest>& requests) {
    std::vector<std::vector<btk::runtime::Probe>> results(requests.size());
    if (requests.empty()) return results;

    std::vector<int64_t> nodes(requests.size());
    std::unordered_map<const PoolSim*, int64_t> src_cache;
    for (std::size_t i = 0; i < requests.size(); ++i) {
        auto* sp = requests[i].sim.get();
        auto it = src_cache.find(sp);
        if (it == src_cache.end()) {
            const int64_t nd = sp->ensure_source()->node;
            src_cache[sp] = nd;
            nodes[i] = nd;
        } else {
            nodes[i] = it->second;
        }
    }

    if (workers_ <= 1) {
        for (std::size_t ri = 0; ri < requests.size(); ++ri) {
            const auto& req = requests[ri];
            results[ri].reserve(req.keys.size());
            for (int mask : req.keys) {
                const std::string cmd = "lookahead " + std::to_string(req.hold) + " " +
                    std::to_string(req.after) + " " + std::to_string(mask) + " " + req.points;
                auto reply = request_probe_cmd(nodes[ri], {cmd}, true);
                results[ri].push_back(
                    btk::runtime::Probe::from_json(mask, yyjson_obj_get(reply.root(), "sample")));
            }
        }
        return results;
    }

    std::vector<BatchItem> items;
    struct Meta { std::size_t req_idx; std::size_t key_idx; int mask; };
    std::vector<Meta> meta;
    for (std::size_t ri = 0; ri < requests.size(); ++ri) {
        const auto& req = requests[ri];
        results[ri].resize(req.keys.size());
        for (std::size_t ki = 0; ki < req.keys.size(); ++ki) {
            const int mask = req.keys[ki];
            const std::string cmd = "lookahead " + std::to_string(req.hold) + " " +
                std::to_string(req.after) + " " + std::to_string(mask) + " " + req.points;
            items.push_back(BatchItem{"probe", nodes[ri], {cmd}, true});
            meta.push_back(Meta{ri, ki, mask});
        }
    }
    if (items.empty()) return results;

    auto job_ids = submit_batch(items);
    std::unordered_map<int64_t, Meta> pending;
    for (std::size_t i = 0; i < job_ids.size(); ++i) pending[job_ids[i]] = meta[i];

    auto cancel_pending = [&]() noexcept {
        for (const auto& [jid, _] : pending) {
            try { (void)request_cancel(jid); } catch (...) {}
        }
        pending.clear();
    };
    while (!pending.empty()) {
        std::vector<int64_t> active;
        active.reserve(pending.size());
        for (const auto& [jid, _] : pending) active.push_back(jid);
        auto reply = wait_any(active);
        std::size_t completed = 0;
        yyjson_val* res_arr = yyjson_obj_get(reply.root(), "results");
        if (res_arr && yyjson_is_arr(res_arr)) {
            std::size_t idx, max;
            yyjson_val* item;
            yyjson_arr_foreach(res_arr, idx, max, item) {
                const int64_t jid = btk::core::json_int(item, "job").value_or(-1);
                auto pit = pending.find(jid);
                if (pit == pending.end()) continue;
                const Meta m = pit->second;
                pending.erase(pit);
                ++completed;
                if (!btk::core::json_bool(item, "ok").value_or(false)) {
                    cancel_pending();
                    throw std::runtime_error("probe_many job failed");
                }
                results[m.req_idx][m.key_idx] =
                    btk::runtime::Probe::from_json(m.mask, yyjson_obj_get(item, "sample"));
            }
        }
        if (completed == 0) {
            cancel_pending();
            throw std::runtime_error("probe_many wait_any returned no matching pending jobs");
        }
    }
    return results;
}

std::vector<btk::runtime::State> SimPool::probe_commands_many(
    const std::vector<ProbeCommandsRequest>& requests, bool bodies) {
    std::vector<btk::runtime::State> results(requests.size());
    if (requests.empty()) return results;

    std::vector<int64_t> nodes(requests.size());
    std::unordered_map<const PoolSim*, int64_t> src_cache;
    for (std::size_t i = 0; i < requests.size(); ++i) {
        auto* sp = requests[i].sim.get();
        auto it = src_cache.find(sp);
        if (it == src_cache.end()) {
            const int64_t nd = sp->ensure_source()->node;
            src_cache[sp] = nd;
            nodes[i] = nd;
        } else {
            nodes[i] = it->second;
        }
    }

    if (workers_ <= 1) {
        for (std::size_t ri = 0; ri < requests.size(); ++ri) {
            auto reply = request_probe_cmd(nodes[ri], requests[ri].commands, bodies);
            results[ri] = parse_state_val(yyjson_obj_get(reply.root(), "state"), reply);
        }
        return results;
    }

    std::vector<BatchItem> items;
    items.reserve(requests.size());
    for (std::size_t ri = 0; ri < requests.size(); ++ri) {
        items.push_back(BatchItem{"probe", nodes[ri], requests[ri].commands, bodies});
    }
    auto job_ids = submit_batch(items);
    std::unordered_map<int64_t, std::size_t> pending;
    for (std::size_t i = 0; i < job_ids.size(); ++i) pending[job_ids[i]] = i;

    auto cancel_pending = [&]() noexcept {
        for (const auto& [jid, _] : pending) {
            try { (void)request_cancel(jid); } catch (...) {}
        }
        pending.clear();
    };
    while (!pending.empty()) {
        std::vector<int64_t> active;
        active.reserve(pending.size());
        for (const auto& [jid, _] : pending) active.push_back(jid);
        auto reply = wait_any(active);
        std::size_t completed = 0;
        yyjson_val* res_arr = yyjson_obj_get(reply.root(), "results");
        if (res_arr && yyjson_is_arr(res_arr)) {
            std::size_t idx, max;
            yyjson_val* item;
            yyjson_arr_foreach(res_arr, idx, max, item) {
                const int64_t jid = btk::core::json_int(item, "job").value_or(-1);
                auto pit = pending.find(jid);
                if (pit == pending.end()) continue;
                const std::size_t ri = pit->second;
                pending.erase(pit);
                ++completed;
                if (!btk::core::json_bool(item, "ok").value_or(false)) {
                    cancel_pending();
                    throw std::runtime_error("probe_commands_many job failed");
                }
                results[ri] = parse_state_val(yyjson_obj_get(item, "state"), reply);
            }
        }
        if (completed == 0) {
            cancel_pending();
            throw std::runtime_error("probe_commands_many wait_any returned no matching pending jobs");
        }
    }
    return results;
}

void SimPool::close() {
    if (closed_) return;
    if (!broken_ && !pending_releases_.empty()) {
        try { flush_releases(); } catch (...) {}
    }
    closed_ = true;
    if (!broken_) {
        try {
            (void)request_simple("close");
            proc_.close_stdin();
            (void)proc_.read_remaining();
            (void)proc_.wait();
            return;
        } catch (...) {
            broken_ = true;
        }
    }
    proc_.kill();
    (void)proc_.wait();
}

// ---------------------------------------------------------------------------
// PoolSim
// ---------------------------------------------------------------------------

std::shared_ptr<PoolSim> PoolSim::open(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game,
    const std::filesystem::path& level_nmo,
    const std::filesystem::path& work_dir,
    int sector,
    std::string_view ball,
    int workers,
    std::optional<int> pool_cache,
    std::optional<std::filesystem::path> trace) {
    btk::runtime::LaunchControlOptions lopts;
    lopts.sector = sector;
    lopts.ball = std::string(ball);
    if (!nmo.fork_control) {
        lopts.pool = workers;
        lopts.pool_cache = pool_cache;
    } else workers = 1;
    lopts.trace = std::move(trace);
    auto proc = btk::runtime::launch_control(nmo, game, level_nmo, work_dir, lopts);
    auto pool = std::make_shared<SimPool>(std::move(proc), workers);
    if (nmo.fork_control) {
        pool->fork_ = std::make_unique<ForkSession>();
        pool->supports_tree_ = false;
    }
    auto setup_reply = pool->request_setup();
    auto st = pool->parse_state_val(yyjson_obj_get(setup_reply.root(), "state"), setup_reply);
    return std::make_shared<PoolSim>(std::move(pool), std::move(st));
}

std::shared_ptr<PoolSim> PoolSim::start(
    const btk::core::Nmo& nmo,
    const std::filesystem::path& game,
    const std::filesystem::path& level_nmo,
    const std::filesystem::path& work_dir,
    int sector,
    std::string_view ball,
    int workers,
    std::optional<int> pool_cache,
    std::optional<std::filesystem::path> trace) {
    auto sim = open(nmo, game, level_nmo, work_dir, sector, ball, workers, pool_cache, std::move(trace));
    sim->opening_.push_back("bodies 2");
    const int target = btk::runtime::steer_from(sector);
    while (sim->state_.frame < target) {
        const int before = sim->state_.frame;
        const std::string cmd = "step " + std::to_string(target - sim->state_.frame) + " 0";
        sim->opening_.push_back(cmd);
        const auto& st = sim->run(cmd);
        if (st.frame <= before) {
            sim->close();
            throw std::runtime_error("PoolSim::start opening made no frame progress");
        }
    }
    sim->run(sim->opening_[0]);
    return sim;
}

PoolSim::PoolSim(
    std::shared_ptr<SimPool> pool,
    btk::runtime::State initial_state,
    std::shared_ptr<PoolHandle> handle)
    : pool_(std::move(pool)),
      handle_(std::move(handle)),
      latest_(initial_state),
      state_(std::move(initial_state)) {
    pool_->branches_ += 1;
}

PoolSim::~PoolSim() noexcept {
    try {
        close();
    } catch (...) {
    }
}

void PoolSim::accept(int64_t node, btk::runtime::State st) {
    auto prev = std::move(handle_);
    handle_ = std::make_shared<PoolHandle>(PoolHandle{node, 1});
    latest_ = std::move(st);
    pool_->release_handle(prev);
}

void PoolSim::finish_job() {
    if (closed_) throw std::runtime_error("pool branch is closed");
    if (job_.has_value()) {
        const int64_t j = *job_;
        job_.reset();
        auto reply = pool_->request_wait(j);
        last_worker_ = static_cast<int>(btk::core::json_int(reply.root(), "worker").value_or(-1));
        if (requested_worker_ >= 0 && last_worker_ != requested_worker_)
            throw std::runtime_error("search job ran on a different worker");
        requested_worker_ = -1;
        const int64_t nd = btk::core::json_int(reply.root(), "node").value_or(-1);
        auto st = pool_->parse_state_val(yyjson_obj_get(reply.root(), "state"), reply);
        accept(nd, st);
        replies_.push_back(latest_);
    }
}

void PoolSim::submit_next() {
    if (!job_.has_value() && !queued_.empty()) {
        std::string cmd = std::move(queued_.front());
        queued_.pop_front();
        if (!handle_) {
            auto reply = pool_->request_setup(cmd);
            latest_ = pool_->parse_state_val(yyjson_obj_get(reply.root(), "state"), reply);
            replies_.push_back(latest_);
        } else if (pool_->workers_ > 1) {
            auto reply = pool_->request_submit_advance(handle_->node, {cmd});
            job_ = btk::core::json_int(reply.root(), "job").value_or(-1);
        } else {
            auto reply = pool_->request_advance(handle_->node, {cmd});
            const int64_t nd = btk::core::json_int(reply.root(), "node").value_or(-1);
            accept(nd, pool_->parse_state_val(yyjson_obj_get(reply.root(), "state"), reply));
            replies_.push_back(latest_);
        }
    }
}

void PoolSim::drain() {
    finish_job();
    while (!queued_.empty()) {
        submit_next();
        finish_job();
    }
}

std::shared_ptr<PoolHandle> PoolSim::ensure_source() {
    drain();
    if (!handle_) {
        auto reply = pool_->request_root();
        const int64_t nd = btk::core::json_int(reply.root(), "node").value_or(-1);
        accept(nd, pool_->parse_state_val(yyjson_obj_get(reply.root(), "state"), reply));
    }
    return handle_;
}

void PoolSim::rebase() {
    if (pool_->workers_ <= 1) return;
    pool_->flush_releases();
    const int64_t nd = ensure_source()->node;
    const int64_t seq = pool_->next_seq();
    btk::core::JsonMutDoc doc;
    yyjson_mut_val* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    yyjson_mut_obj_add_sint(doc.get(), root, "id", seq);
    yyjson_mut_obj_add_str(doc.get(), root, "op", "root");
    yyjson_mut_obj_add_sint(doc.get(), root, "node", nd);
    auto reply = pool_->exchange(doc.dump(), "root", seq);
    if (!btk::core::json_bool(reply.root(), "ok").value_or(false)) {
        auto err = btk::core::json_str(reply.root(), "error").value_or("");
        if (err == "root_limit") return;
        pool_->ensure_ok(reply, "root");
    }
}

std::shared_ptr<PoolSim> PoolSim::fork() {
    auto src = ensure_source();
    src->references += 1;
    return std::make_shared<PoolSim>(pool_, latest_, src);
}

std::vector<std::shared_ptr<PoolSim>> PoolSim::fork_and_submit_many_seqs(
    const std::vector<std::vector<std::string>>& command_seqs, bool bodies) {
    if (command_seqs.empty()) return {};
    auto src = ensure_source();
    if (pool_->workers_ <= 1) {
        std::vector<std::shared_ptr<PoolSim>> children;
        children.reserve(command_seqs.size());
        for (const auto& seq : command_seqs) {
            auto child = fork();
            if (!seq.empty()) {
                for (std::size_t i = 0; i + 1 < seq.size(); ++i) child->run(seq[i]);
                child->send(seq.back());
            }
            children.push_back(std::move(child));
        }
        return children;
    }
    std::vector<SimPool::BatchItem> items;
    items.reserve(command_seqs.size());
    for (const auto& seq : command_seqs) {
        items.push_back(SimPool::BatchItem{"advance", src->node, seq, bodies});
    }
    auto job_ids = pool_->submit_batch(items);
    src->references += static_cast<int>(job_ids.size());
    std::vector<std::shared_ptr<PoolSim>> children;
    children.reserve(job_ids.size());
    for (int64_t jid : job_ids) {
        auto child = std::make_shared<PoolSim>(pool_, latest_, src);
        child->job_ = jid;
        children.push_back(std::move(child));
    }
    return children;
}

std::vector<std::shared_ptr<PoolSim>> PoolSim::fork_and_submit_many(
    const std::vector<std::string>& commands, bool bodies) {
    std::vector<std::vector<std::string>> seqs;
    seqs.reserve(commands.size());
    for (const auto& c : commands) seqs.push_back({c});
    return fork_and_submit_many_seqs(seqs, bodies);
}

std::vector<std::shared_ptr<PoolSim>> PoolSim::try_fork_tree(const std::vector<std::string>& commands) {
    if (!pool_->supports_tree_ || pool_->workers() != 1 || commands.size() < 2 || commands.size() > 512) return {};
    auto src = ensure_source();
    std::unordered_map<std::string, std::size_t> indices;
    std::vector<std::size_t> order;
    btk::core::JsonMutDoc doc;
    auto* root = yyjson_mut_obj(doc.get());
    yyjson_mut_doc_set_root(doc.get(), root);
    const auto seq = pool_->next_seq();
    yyjson_mut_obj_add_sint(doc.get(), root, "id", seq);
    yyjson_mut_obj_add_str(doc.get(), root, "op", "advance_tree");
    yyjson_mut_obj_add_sint(doc.get(), root, "node", src->node);
    auto* levels = yyjson_mut_arr(doc.get());
    auto* siblings = yyjson_mut_arr(doc.get());
    yyjson_mut_arr_append(levels, siblings);
    yyjson_mut_obj_add_val(doc.get(), root, "levels", levels);
    for (const auto& cmd : commands) {
        auto [it, inserted] = indices.emplace(cmd, indices.size());
        if (inserted) yyjson_mut_arr_add_str(doc.get(), siblings, cmd.c_str());
        order.push_back(it->second);
    }
    auto reply = pool_->exchange(doc.dump(), "advance_tree", seq);
    if (btk::core::json_str(reply.root(), "error").value_or("") == "unknown_operation") {
        pool_->supports_tree_ = false;
        return {};
    }
    pool_->ensure_ok(reply, "advance_tree");
    auto* results = yyjson_obj_get(reply.root(), "results");
    if (yyjson_arr_size(results) != indices.size()) {
        pool_->broken_ = true;
        throw std::runtime_error("advance_tree: incomplete frontier");
    }
    std::vector<std::shared_ptr<PoolHandle>> handles(indices.size());
    std::vector<btk::runtime::State> snapshots;
    for (std::size_t i = 0; i < indices.size(); ++i) {
        auto* result = yyjson_arr_get(results, i);
        const auto id = btk::core::json_int(result, "node");
        if (!id || !yyjson_is_obj(yyjson_obj_get(result, "state"))) {
            pool_->broken_ = true;
            throw std::runtime_error("advance_tree: invalid child");
        }
        handles[i] = std::make_shared<PoolHandle>(PoolHandle{*id, 0});
        snapshots.push_back(pool_->parse_state_val(yyjson_obj_get(result, "state"), reply));
    }
    std::vector<std::shared_ptr<PoolSim>> children;
    for (auto i : order) {
        ++handles[i]->references;
        auto child = std::make_shared<PoolSim>(pool_, snapshots[i], handles[i]);
        child->state_ = state_;
        child->replies_.push_back(snapshots[i]);
        children.push_back(std::move(child));
    }
    return children;
}

std::shared_ptr<PoolSim> PoolSim::fork_on_worker(const std::string& command, int worker) {
    auto child = fork();
    auto reply = pool_->request_submit_advance(child->handle_->node, {command}, true, worker);
    child->job_ = btk::core::json_int(reply.root(), "job").value_or(-1);
    child->requested_worker_ = worker;
    if (*child->job_ < 0 || btk::core::json_int(reply.root(), "worker") != worker)
        throw std::runtime_error("pool did not accept requested worker");
    return child;
}

void PoolSim::send(std::string command) {
    if (closed_) throw std::runtime_error("pool branch is closed");
    if (!handle_) {
        drain();
        auto reply = pool_->request_setup(command);
        latest_ = pool_->parse_state_val(yyjson_obj_get(reply.root(), "state"), reply);
        replies_.push_back(latest_);
    } else if (pool_->workers_ > 1) {
        if (!job_.has_value() && queued_.empty()) {
            auto reply = pool_->request_submit_advance(handle_->node, {command});
            job_ = btk::core::json_int(reply.root(), "job").value_or(-1);
        } else {
            queued_.push_back(std::move(command));
        }
    } else {
        drain();
        auto reply = pool_->request_advance(handle_->node, {command});
        const int64_t nd = btk::core::json_int(reply.root(), "node").value_or(-1);
        accept(nd, pool_->parse_state_val(yyjson_obj_get(reply.root(), "state"), reply));
        replies_.push_back(latest_);
    }
}

const btk::runtime::State& PoolSim::receive() {
    if (replies_.empty()) {
        finish_job();
        if (replies_.empty() && !queued_.empty()) {
            submit_next();
            finish_job();
        }
    }
    if (replies_.empty()) throw std::runtime_error("branch has no outstanding command");
    state_ = std::move(replies_.front());
    replies_.pop_front();
    if (!job_.has_value() && !queued_.empty()) submit_next();
    return state_;
}

void PoolSim::send_step(int frames, int keys) {
    send("step " + std::to_string(std::min(frames, btk::runtime::kMostFrames)) + " " +
         std::to_string(keys));
}

void PoolSim::send_steer(const std::vector<SteerPoint>& points, int frames, bool passing) {
    send("steer " + std::to_string(std::min(frames, btk::runtime::kMostFrames)) + " " +
         std::to_string(passing ? 1 : 0) + " " + format_steer_points(points));
}

const btk::runtime::State& PoolSim::step(int frames, int keys) {
    send_step(frames, keys);
    return receive();
}

const btk::runtime::State& PoolSim::steer(
    const std::vector<SteerPoint>& points, int frames, bool passing) {
    send_steer(points, frames, passing);
    return receive();
}

const btk::runtime::State& PoolSim::run(const std::string& command) {
    send(command);
    return receive();
}

const btk::runtime::State& PoolSim::run_many(const std::vector<std::string>& commands) {
    if (commands.empty()) return state_;
    if (closed_) throw std::runtime_error("pool branch is closed");
    auto src = ensure_source();
    if (pool_->workers_ <= 1) {
        auto reply = pool_->request_advance(src->node, commands);
        const int64_t nd = btk::core::json_int(reply.root(), "node").value_or(-1);
        accept(nd, pool_->parse_state_val(yyjson_obj_get(reply.root(), "state"), reply));
        state_ = latest_;
        return state_;
    }
    auto sub = pool_->request_submit_advance(src->node, commands);
    job_ = btk::core::json_int(sub.root(), "job").value_or(-1);
    try {
        auto reply = pool_->request_wait(*job_);
        job_.reset();
        const int64_t nd = btk::core::json_int(reply.root(), "node").value_or(-1);
        accept(nd, pool_->parse_state_val(yyjson_obj_get(reply.root(), "state"), reply));
        state_ = latest_;
        return state_;
    } catch (...) {
        job_.reset();
        throw;
    }
}

std::vector<btk::runtime::Probe> PoolSim::probe(
    int hold, int after, const std::vector<int>& keys, const std::string& points) {
    if (keys.empty()) return {};
    return pool_->probe_many({SimPool::ProbeRequest{shared_from_this(), hold, after, keys, points}})[0];
}

void PoolSim::close() {
    pool_->close_many({shared_from_this()});
}

} // namespace btk::autoplay
