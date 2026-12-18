#pragma once

#include "btk/autoplay/steer.hpp"
#include "btk/core/json_util.hpp"
#include "btk/core/nmo.hpp"
#include "btk/core/process.hpp"
#include "btk/runtime/control.hpp"

#include <cstdint>
#include <deque>
#include <filesystem>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace btk::autoplay {

class ForkSession;
void select_backend(btk::core::Nmo& nmo, std::string_view backend, int& workers);

class JobFailed : public std::runtime_error {
public:
    JobFailed(std::string error_code, const std::string& msg)
        : std::runtime_error(msg), error_(std::move(error_code)) {}
    const std::string& error() const noexcept { return error_; }

private:
    std::string error_;
};

struct PoolHandle {
    int64_t node = -1;
    int references = 1;
};

class PoolSim;

/// Shared native `--control --pool N` coordinator connection.
/// Uses zero-copy deferred-bodies yyjson decoding and batched release coalescing.
class SimPool : public std::enable_shared_from_this<SimPool> {
public:
    static constexpr std::size_t kReleaseFlushThreshold = 128;

    SimPool(btk::core::PipeProcess proc, int workers);
    ~SimPool();

    SimPool(const SimPool&) = delete;
    SimPool& operator=(const SimPool&) = delete;

    int workers() const noexcept { return workers_; }
    bool broken() const noexcept { return broken_; }
    bool closed() const noexcept { return closed_; }
    int live_branches() const noexcept { return branches_; }
    // Keep the process alive after the last branch for reclamation checks.
    void retain_for_stats() noexcept { retain_for_stats_ = true; }
    std::optional<uint64_t> peak_rss_bytes() const noexcept { return proc_.peak_rss_bytes(); }

    struct Reply {
        btk::core::JsonDoc doc;
        std::vector<std::string> raw_bodies_pool;
        yyjson_val* root() const noexcept { return doc.root(); }
    };

    btk::runtime::State parse_state_val(yyjson_val* state_obj, const Reply& reply) const;

    Reply exchange(const std::string& json_payload, std::string_view op_name, int64_t seq);
    Reply request_simple(std::string_view op_name);
    Reply request_setup(const std::optional<std::string>& command = std::nullopt);
    Reply request_root(const std::optional<int64_t>& node = std::nullopt, int prepare_frames = 0);
    Reply request_advance(int64_t node, const std::vector<std::string>& commands, bool bodies = true);
    Reply request_probe_cmd(int64_t node, const std::vector<std::string>& commands, bool bodies = true);
    Reply request_submit_advance(int64_t node, const std::vector<std::string>& commands, bool bodies = true, int worker = -1);
    Reply request_wait(int64_t job);
    Reply request_cancel(int64_t job);

    struct BatchItem {
        std::string action; // "advance" or "probe"
        int64_t node = -1;
        std::vector<std::string> commands;
        bool bodies = true;
    };
    std::vector<int64_t> submit_batch(const std::vector<BatchItem>& items);
    Reply wait_any(const std::vector<int64_t>& jobs);

    /// Three waves of eight advancing branches and four probes, matching the CLI workload.
    std::vector<double> benchmark_restores(PoolSim& root, int frames);
    void flush_releases(const std::vector<int64_t>& extra_nodes = {});
    void release_handle(std::shared_ptr<PoolHandle>& handle);
    void release_many(std::vector<std::shared_ptr<PoolHandle>>& handles, bool defer = false);

    void submit_sims(
        const std::vector<std::pair<std::shared_ptr<PoolSim>, std::string>>& pairs,
        bool bodies = true);

    struct WaitSimResult {
        std::shared_ptr<PoolSim> sim;
        std::optional<std::string> error;
    };
    std::vector<WaitSimResult> wait_sims(const std::vector<std::shared_ptr<PoolSim>>& sims);

    void close_many(const std::vector<std::shared_ptr<PoolSim>>& sims, bool defer = false);

    struct ProbeRequest {
        std::shared_ptr<PoolSim> sim;
        int hold = 0;
        int after = 0;
        std::vector<int> keys;
        std::string points;
    };
    std::vector<std::vector<btk::runtime::Probe>> probe_many(
        const std::vector<ProbeRequest>& requests);

    struct ProbeCommandsRequest {
        std::shared_ptr<PoolSim> sim;
        std::vector<std::string> commands;
    };
    std::vector<btk::runtime::State> probe_commands_many(
        const std::vector<ProbeCommandsRequest>& requests, bool bodies = true);

    void close();

private:
    friend class PoolSim;
    void retire_branches(int count) noexcept;
    int64_t next_seq() noexcept { return ++sequence_; }
    void ensure_ok(const Reply& reply, std::string_view op_name);

    bool retain_for_stats_ = false;
    std::unique_ptr<ForkSession> fork_;
    btk::core::PipeProcess proc_;
    int workers_ = 1;
    int branches_ = 0;
    int64_t sequence_ = 0;
    bool broken_ = false;
    bool closed_ = false;
    bool supports_bodies_flag_ = true;
    bool supports_tree_ = true;
    std::vector<int64_t> pending_releases_;
};

/// One independently advanceable branch on a shared SimPool.
class PoolSim : public std::enable_shared_from_this<PoolSim> {
public:
    /// Opens a fresh pool session at frame 0 (before sector activation).
    static std::shared_ptr<PoolSim> open(
        const btk::core::Nmo& nmo,
        const std::filesystem::path& game,
        const std::filesystem::path& level_nmo,
        const std::filesystem::path& work_dir,
        int sector = 1,
        std::string_view ball = "Wood",
        int workers = 4,
        std::optional<int> pool_cache = std::nullopt,
        std::optional<std::filesystem::path> trace = std::nullopt);

    /// Opens and advances to the first controllable state with `bodies 2` enabled.
    static std::shared_ptr<PoolSim> start(
        const btk::core::Nmo& nmo,
        const std::filesystem::path& game,
        const std::filesystem::path& level_nmo,
        const std::filesystem::path& work_dir,
        int sector = 1,
        std::string_view ball = "Wood",
        int workers = 4,
        std::optional<int> pool_cache = std::nullopt,
        std::optional<std::filesystem::path> trace = std::nullopt);

    PoolSim(
        std::shared_ptr<SimPool> pool,
        btk::runtime::State initial_state,
        std::shared_ptr<PoolHandle> handle = nullptr);
    ~PoolSim() noexcept;

    PoolSim(const PoolSim&) = delete;
    PoolSim& operator=(const PoolSim&) = delete;

    std::shared_ptr<SimPool> pool() const noexcept { return pool_; }
    const btk::runtime::State& state() const noexcept { return state_; }
    const std::vector<std::string>& opening() const noexcept { return opening_; }
    bool closed() const noexcept { return closed_; }
    std::size_t waiting() const noexcept {
        return replies_.size() + (job_.has_value() ? 1 : 0) + queued_.size();
    }

    void rebase();
    std::shared_ptr<PoolSim> fork();

    std::vector<std::shared_ptr<PoolSim>> fork_and_submit_many_seqs(
        const std::vector<std::vector<std::string>>& command_seqs,
        bool bodies = true);

    std::vector<std::shared_ptr<PoolSim>> fork_and_submit_many(
        const std::vector<std::string>& commands,
        bool bodies = true);

    std::vector<std::shared_ptr<PoolSim>> try_fork_tree(const std::vector<std::string>& commands);
    void await_reply() { finish_job(); }
    std::shared_ptr<PoolSim> fork_on_worker(const std::string& command, int worker);
    int last_worker() const noexcept { return last_worker_; }
    void send(std::string command);
    const btk::runtime::State& receive();

    void send_step(int frames, int keys = 0);
    void send_steer(const std::vector<SteerPoint>& points, int frames, bool passing = false);

    const btk::runtime::State& step(int frames, int keys = 0);
    const btk::runtime::State& steer(const std::vector<SteerPoint>& points, int frames, bool passing = false);
    const btk::runtime::State& run(const std::string& command);
    const btk::runtime::State& run_many(const std::vector<std::string>& commands);

    std::vector<btk::runtime::Probe> probe(
        int hold, int after, const std::vector<int>& keys, const std::string& points);

    void close();

    // Low-level pipelining hooks for Seeker::_read_many batching
    void enqueue_commands(const std::vector<std::string>& cmds, std::size_t start_idx = 0) {
        for (std::size_t i = start_idx; i < cmds.size(); ++i) queued_.push_back(cmds[i]);
    }
    bool has_job() const noexcept { return job_.has_value(); }
    bool has_queued() const noexcept { return !queued_.empty(); }
    std::string pop_queued() {
        std::string c = std::move(queued_.front());
        queued_.pop_front();
        return c;
    }
    const btk::runtime::State& pop_reply_no_submit() {
        state_ = std::move(replies_.front());
        replies_.pop_front();
        return state_;
    }

private:
    friend class SimPool;
    std::shared_ptr<PoolHandle> detach() noexcept;
    void accept(int64_t node, btk::runtime::State st);
    void finish_job();
    void submit_next();
    void drain();
    std::shared_ptr<PoolHandle> ensure_source();

    std::shared_ptr<SimPool> pool_;
    std::shared_ptr<PoolHandle> handle_;
    btk::runtime::State latest_;
    btk::runtime::State state_;
    std::vector<std::string> opening_;
    std::deque<btk::runtime::State> replies_;
    std::deque<std::string> queued_;
    int last_worker_ = 0;
    int requested_worker_ = -1;
    std::optional<int64_t> job_;
    bool closed_ = false;
};

} // namespace btk::autoplay
