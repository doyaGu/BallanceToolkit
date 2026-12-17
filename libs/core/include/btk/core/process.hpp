#pragma once

#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace btk::core {

struct ProcessResult {
    int exit_code = -1;
    std::string stdout_text;
    std::string stderr_text;
};

struct ProcessOptions {
    std::optional<std::filesystem::path> cwd;
    std::string stdin_data;
    std::map<std::string, std::string> env_overrides;
    bool discard_stderr = false;
    // PipeProcess only. Prevent long-running players from blocking on a full pipe.
    std::optional<std::filesystem::path> output_log;

};

/// Runs an external process synchronously without invoking a shell, capturing stdout and stderr.
ProcessResult run_process(
    const std::vector<std::string>& argv,
    const ProcessOptions& opts = {});

/// Persistent bidirectional line-oriented pipe subprocess (for `--control --pool N`).
class PipeProcess {
public:
    PipeProcess() = default;
    ~PipeProcess();

    PipeProcess(const PipeProcess&) = delete;
    PipeProcess& operator=(const PipeProcess&) = delete;
    PipeProcess(PipeProcess&& other) noexcept;
    PipeProcess& operator=(PipeProcess&& other) noexcept;

    static PipeProcess spawn(
        const std::vector<std::string>& argv,
        const ProcessOptions& opts = {});

    bool running() const noexcept;
    void write_line(std::string_view line);
    void write_raw(std::string_view data);
    bool read_line(std::string& out_line);
    std::string read_remaining();
    void close_stdin() noexcept;
    void kill() noexcept;
    int wait();
    std::optional<uint64_t> peak_rss_bytes() const noexcept { return peak_rss_bytes_; }

private:
    int64_t pid_ = -1;
    int in_fd_ = -1;
    int out_fd_ = -1;
#if defined(_WIN32)
    void* win_proc_ = nullptr;
    void* win_in_ = nullptr;
    void* win_out_ = nullptr;
#endif
    std::string read_buf_;
    std::size_t read_pos_ = 0;
    mutable bool exited_ = false;
    mutable int exit_code_ = -1;
    mutable std::optional<uint64_t> peak_rss_bytes_;
};

} // namespace btk::core
