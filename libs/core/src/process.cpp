#include "btk/core/process.hpp"
#include "btk/core/libnmo_locator.hpp"

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <cstring>
#include <mutex>
#include <stdexcept>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <psapi.h>
#include <cwctype>
#include <thread>
#else
#include <fcntl.h>
#include <poll.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>
extern char** environ;
#endif

namespace btk::core {

#if !defined(_WIN32)

namespace {

void ignore_sigpipe_once() noexcept {
    static std::once_flag once;
    std::call_once(once, []() { std::signal(SIGPIPE, SIG_IGN); });
}

void close_fd(int& fd) noexcept {
    if (fd >= 0) {
        ::close(fd);
        fd = -1;
    }
}

void set_cloexec(int fd) noexcept {
    if (fd < 0) return;
    int flags = ::fcntl(fd, F_GETFD, 0);
    if (flags >= 0) {
        ::fcntl(fd, F_SETFD, flags | FD_CLOEXEC);
    }
}

bool make_cloexec_pipe(int fds[2]) noexcept {
    if (::pipe(fds) != 0) {
        fds[0] = fds[1] = -1;
        return false;
    }
    set_cloexec(fds[0]);
    set_cloexec(fds[1]);
    return true;
}

void set_nonblocking(int fd) noexcept {
    int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags >= 0) {
        ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }
}

struct PreparedExec {
    std::string exe_path;
    std::vector<char*> cargv;
    std::vector<std::string> env_storage;
    std::vector<char*> cenvp;
    bool use_execve = false;
    std::string cwd_storage;
    const char* cwd_cstr = nullptr;
};

/// Prepares all argv/envp/cwd buffers BEFORE fork() so child only executes async-signal-safe syscalls.
PreparedExec prepare_exec(const std::vector<std::string>& argv, const ProcessOptions& opts) {
    PreparedExec p;
    p.cargv.reserve(argv.size() + 1);
    for (const auto& s : argv) {
        p.cargv.push_back(const_cast<char*>(s.c_str()));
    }
    p.cargv.push_back(nullptr);

    if (opts.cwd.has_value()) {
        p.cwd_storage = opts.cwd->string();
        p.cwd_cstr = p.cwd_storage.c_str();
    }

    if (!opts.env_overrides.empty()) {
        p.use_execve = true;
        if (auto found = find_executable_on_path(argv[0]); found.has_value()) {
            p.exe_path = found->string();
        } else {
            p.exe_path = argv[0];
        }
        std::map<std::string, std::string> merged;
        if (environ) {
            for (char** ep = environ; *ep != nullptr; ++ep) {
                std::string_view sv(*ep);
                auto eq = sv.find('=');
                if (eq != std::string_view::npos) {
                    merged.emplace(std::string(sv.substr(0, eq)), std::string(sv.substr(eq + 1)));
                }
            }
        }
        for (const auto& [k, v] : opts.env_overrides) {
            merged[k] = v;
        }
        p.env_storage.reserve(merged.size());
        p.cenvp.reserve(merged.size() + 1);
        for (const auto& [k, v] : merged) {
            p.env_storage.push_back(k + "=" + v);
            p.cenvp.push_back(p.env_storage.back().data());
        }
        p.cenvp.push_back(nullptr);
    }
    return p;
}

void record_exit_status(
    int status,
    const struct rusage& ru,
    bool& exited,
    int& exit_code,
    std::optional<uint64_t>& peak_rss_bytes) noexcept {
    exited = true;
#if defined(__APPLE__)
    peak_rss_bytes = static_cast<uint64_t>(ru.ru_maxrss);
#else
    peak_rss_bytes = static_cast<uint64_t>(ru.ru_maxrss) * 1024ULL;
#endif
    if (WIFEXITED(status)) {
        exit_code = WEXITSTATUS(status);
    } else if (WIFSIGNALED(status)) {
        exit_code = 128 + WTERMSIG(status);
    } else {
        exit_code = -1;
    }
}

} // namespace

ProcessResult run_process(const std::vector<std::string>& argv, const ProcessOptions& opts) {
    if (argv.empty()) {
        throw std::invalid_argument("run_process requires a non-empty argv");
    }
    ignore_sigpipe_once();

    // Prepare everything before fork() to stay strictly async-signal-safe in child.
    PreparedExec prep = prepare_exec(argv, opts);

    int in_pipe[2] = {-1, -1};
    int out_pipe[2] = {-1, -1};
    int err_pipe[2] = {-1, -1};
    if (!make_cloexec_pipe(in_pipe) || !make_cloexec_pipe(out_pipe) || !make_cloexec_pipe(err_pipe)) {
        close_fd(in_pipe[0]); close_fd(in_pipe[1]);
        close_fd(out_pipe[0]); close_fd(out_pipe[1]);
        close_fd(err_pipe[0]); close_fd(err_pipe[1]);
        throw std::runtime_error(std::string("pipe() failed: ") + std::strerror(errno));
    }

    pid_t pid = ::fork();
    if (pid < 0) {
        close_fd(in_pipe[0]); close_fd(in_pipe[1]);
        close_fd(out_pipe[0]); close_fd(out_pipe[1]);
        close_fd(err_pipe[0]); close_fd(err_pipe[1]);
        throw std::runtime_error(std::string("fork() failed: ") + std::strerror(errno));
    }

    if (pid == 0) {
        ::dup2(in_pipe[0], STDIN_FILENO);
        ::dup2(out_pipe[1], STDOUT_FILENO);
        ::dup2(err_pipe[1], STDERR_FILENO);
        ::close(in_pipe[0]); ::close(in_pipe[1]);
        ::close(out_pipe[0]); ::close(out_pipe[1]);
        ::close(err_pipe[0]); ::close(err_pipe[1]);

        if (prep.cwd_cstr != nullptr) {
            if (::chdir(prep.cwd_cstr) != 0) _exit(127);
        }
        if (prep.use_execve) {
            ::execve(prep.exe_path.c_str(), prep.cargv.data(), prep.cenvp.data());
        } else {
            ::execvp(prep.cargv[0], prep.cargv.data());
        }
        _exit(127);
    }

    close_fd(in_pipe[0]);
    close_fd(out_pipe[1]);
    close_fd(err_pipe[1]);

    if (opts.stdin_data.empty()) {
        close_fd(in_pipe[1]);
    } else {
        set_nonblocking(in_pipe[1]);
    }
    set_nonblocking(out_pipe[0]);
    set_nonblocking(err_pipe[0]);

    ProcessResult res;
    std::size_t in_off = 0;
    char buf[8192];

    while (in_pipe[1] >= 0 || out_pipe[0] >= 0 || err_pipe[0] >= 0) {
        struct pollfd fds[3];
        nfds_t nfds = 0;
        int idx_in = -1, idx_out = -1, idx_err = -1;
        if (in_pipe[1] >= 0) {
            idx_in = static_cast<int>(nfds);
            fds[nfds++] = {in_pipe[1], POLLOUT, 0};
        }
        if (out_pipe[0] >= 0) {
            idx_out = static_cast<int>(nfds);
            fds[nfds++] = {out_pipe[0], POLLIN, 0};
        }
        if (err_pipe[0] >= 0) {
            idx_err = static_cast<int>(nfds);
            fds[nfds++] = {err_pipe[0], POLLIN, 0};
        }

        int rc = ::poll(fds, nfds, -1);
        if (rc < 0) {
            if (errno == EINTR) continue;
            break;
        }

        if (idx_in >= 0 && (fds[idx_in].revents & (POLLOUT | POLLERR | POLLHUP))) {
            ssize_t w = ::write(
                in_pipe[1],
                opts.stdin_data.data() + in_off,
                opts.stdin_data.size() - in_off);
            if (w > 0) {
                in_off += static_cast<std::size_t>(w);
                if (in_off >= opts.stdin_data.size()) {
                    close_fd(in_pipe[1]);
                }
            } else if (w < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                close_fd(in_pipe[1]);
            }
        }
        if (idx_out >= 0 && (fds[idx_out].revents & (POLLIN | POLLHUP | POLLERR))) {
            while (true) {
                ssize_t r = ::read(out_pipe[0], buf, sizeof(buf));
                if (r > 0) {
                    res.stdout_text.append(buf, static_cast<std::size_t>(r));
                } else if (r == 0) {
                    close_fd(out_pipe[0]);
                    break;
                } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    break;
                } else if (errno == EINTR) {
                    continue;
                } else {
                    close_fd(out_pipe[0]);
                    break;
                }
            }
        }
        if (idx_err >= 0 && (fds[idx_err].revents & (POLLIN | POLLHUP | POLLERR))) {
            while (true) {
                ssize_t r = ::read(err_pipe[0], buf, sizeof(buf));
                if (r > 0) {
                    res.stderr_text.append(buf, static_cast<std::size_t>(r));
                } else if (r == 0) {
                    close_fd(err_pipe[0]);
                    break;
                } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    break;
                } else if (errno == EINTR) {
                    continue;
                } else {
                    close_fd(err_pipe[0]);
                    break;
                }
            }
        }
    }

    // Always close any remaining FDs (even if poll() exited early on error).
    close_fd(in_pipe[1]);
    close_fd(out_pipe[0]);
    close_fd(err_pipe[0]);

    int status = 0;
    while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {}
    if (WIFEXITED(status)) {
        res.exit_code = WEXITSTATUS(status);
    } else if (WIFSIGNALED(status)) {
        res.exit_code = 128 + WTERMSIG(status);
    }
    return res;
}

PipeProcess::~PipeProcess() {
    close_fd(in_fd_);
    close_fd(out_fd_);
    if (pid_ > 0 && !exited_) {
        // Check non-blocking first so we never SIGKILL an already-exited PID.
        int st = 0;
        struct rusage ru{};
        pid_t rc = ::wait4(static_cast<pid_t>(pid_), &st, WNOHANG, &ru);
        if (rc == static_cast<pid_t>(pid_)) {
            record_exit_status(st, ru, exited_, exit_code_, peak_rss_bytes_);
        } else if (rc == 0) {
            ::kill(static_cast<pid_t>(pid_), SIGKILL);
            while (::wait4(static_cast<pid_t>(pid_), &st, 0, &ru) < 0 && errno == EINTR) {}
            record_exit_status(st, ru, exited_, exit_code_, peak_rss_bytes_);
        } else {
            exited_ = true;
        }
    }
}

PipeProcess::PipeProcess(PipeProcess&& other) noexcept
    : pid_(other.pid_),
      in_fd_(other.in_fd_),
      out_fd_(other.out_fd_),
      read_buf_(std::move(other.read_buf_)),
      read_pos_(other.read_pos_),
      exited_(other.exited_),
      exit_code_(other.exit_code_),
      peak_rss_bytes_(other.peak_rss_bytes_) {
    other.pid_ = -1;
    other.in_fd_ = -1;
    other.out_fd_ = -1;
    other.read_pos_ = 0;
    other.exited_ = true;
}

PipeProcess& PipeProcess::operator=(PipeProcess&& other) noexcept {
    if (this != &other) {
        this->~PipeProcess();
        new (this) PipeProcess(std::move(other));
    }
    return *this;
}

PipeProcess PipeProcess::spawn(
    const std::vector<std::string>& argv, const ProcessOptions& opts) {
    if (argv.empty()) {
        throw std::invalid_argument("PipeProcess::spawn requires non-empty argv");
    }
    ignore_sigpipe_once();

    // Raise soft NOFILE limit when low (matching control.launch_control)
    struct rlimit rl{};
    if (::getrlimit(RLIMIT_NOFILE, &rl) == 0) {
        const rlim_t want = (rl.rlim_max == RLIM_INFINITY)
            ? static_cast<rlim_t>(4096)
            : std::min<rlim_t>(4096, rl.rlim_max);
        if (rl.rlim_cur < want) {
            rl.rlim_cur = want;
            ::setrlimit(RLIMIT_NOFILE, &rl);
        }
    }

    PreparedExec prep = prepare_exec(argv, opts);

    int in_pipe[2] = {-1, -1};
    int out_pipe[2] = {-1, -1};
    if (!make_cloexec_pipe(in_pipe) || !make_cloexec_pipe(out_pipe)) {
        close_fd(in_pipe[0]); close_fd(in_pipe[1]);
        close_fd(out_pipe[0]); close_fd(out_pipe[1]);
        throw std::runtime_error(std::string("pipe() failed: ") + std::strerror(errno));
    }

    pid_t pid = ::fork();
    if (pid < 0) {
        close_fd(in_pipe[0]); close_fd(in_pipe[1]);
        close_fd(out_pipe[0]); close_fd(out_pipe[1]);
        throw std::runtime_error(std::string("fork() failed: ") + std::strerror(errno));
    }

    if (pid == 0) {
        ::dup2(in_pipe[0], STDIN_FILENO);
        ::dup2(out_pipe[1], STDOUT_FILENO);
        if (opts.output_log) {
            const int log = ::open(opts.output_log->c_str(), O_CREAT | O_WRONLY | O_TRUNC, 0600);
            if (log < 0 || ::dup2(log, STDOUT_FILENO) < 0 || ::dup2(log, STDERR_FILENO) < 0) _exit(127);
            ::close(log);
        } else if (opts.discard_stderr) {
            int devnull = ::open("/dev/null", O_WRONLY);
            if (devnull >= 0) {
                ::dup2(devnull, STDERR_FILENO);
                ::close(devnull);
            }
        }
        ::close(in_pipe[0]); ::close(in_pipe[1]);
        ::close(out_pipe[0]); ::close(out_pipe[1]);

        if (prep.cwd_cstr != nullptr) {
            if (::chdir(prep.cwd_cstr) != 0) _exit(127);
        }
        if (prep.use_execve) {
            ::execve(prep.exe_path.c_str(), prep.cargv.data(), prep.cenvp.data());
        } else {
            ::execvp(prep.cargv[0], prep.cargv.data());
        }
        _exit(127);
    }

    close_fd(in_pipe[0]);
    close_fd(out_pipe[1]);

    PipeProcess proc;
    proc.pid_ = static_cast<int64_t>(pid);
    proc.in_fd_ = in_pipe[1];
    proc.out_fd_ = out_pipe[0];
    proc.read_buf_.reserve(65536);
    return proc;
}

bool PipeProcess::running() const noexcept {
    if (pid_ <= 0 || exited_) return false;
    int status = 0;
    struct rusage ru{};
    pid_t rc = ::wait4(static_cast<pid_t>(pid_), &status, WNOHANG, &ru);
    if (rc == 0) {
        return true;
    }
    if (rc == static_cast<pid_t>(pid_)) {
        record_exit_status(status, ru, exited_, exit_code_, peak_rss_bytes_);
        return false;
    }
    if (rc < 0 && errno == ECHILD) {
        exited_ = true;
        return false;
    }
    return false;
}

void PipeProcess::write_raw(std::string_view data) {
    if (in_fd_ < 0) throw std::runtime_error("PipeProcess stdin is closed");
    std::size_t off = 0;
    while (off < data.size()) {
        ssize_t w = ::write(in_fd_, data.data() + off, data.size() - off);
        if (w > 0) {
            off += static_cast<std::size_t>(w);
        } else if (w < 0 && errno == EINTR) {
            continue;
        } else {
            throw std::runtime_error(std::string("PipeProcess write failed: ") + std::strerror(errno));
        }
    }
}

void PipeProcess::write_line(std::string_view line) {
    std::string buf;
    buf.reserve(line.size() + 1);
    buf.append(line);
    buf.push_back('\n');
    write_raw(buf);
}

bool PipeProcess::read_line(std::string& out_line) {
    out_line.clear();
    char tmp[16384];
    while (true) {
        auto nl = read_buf_.find('\n', read_pos_);
        if (nl != std::string::npos) {
            out_line.assign(read_buf_.data() + read_pos_, nl - read_pos_);
            if (!out_line.empty() && out_line.back() == '\r') out_line.pop_back();
            read_pos_ = nl + 1;
            if (read_pos_ >= read_buf_.size()) {
                read_buf_.clear();
                read_pos_ = 0;
            } else if (read_pos_ > 32768) {
                read_buf_.erase(0, read_pos_);
                read_pos_ = 0;
            }
            return true;
        }
        if (out_fd_ < 0) {
            if (read_pos_ < read_buf_.size()) {
                out_line.assign(read_buf_.data() + read_pos_, read_buf_.size() - read_pos_);
                read_buf_.clear();
                read_pos_ = 0;
                return true;
            }
            return false;
        }
        ssize_t r = ::read(out_fd_, tmp, sizeof(tmp));
        if (r > 0) {
            read_buf_.append(tmp, static_cast<std::size_t>(r));
        } else if (r == 0) {
            close_fd(out_fd_);
            if (read_pos_ < read_buf_.size()) {
                out_line.assign(read_buf_.data() + read_pos_, read_buf_.size() - read_pos_);
                read_buf_.clear();
                read_pos_ = 0;
                return true;
            }
            return false;
        } else if (errno == EINTR) {
            continue;
        } else {
            close_fd(out_fd_);
            throw std::runtime_error(std::string("PipeProcess read failed: ") + std::strerror(errno));
        }
    }
}

std::string PipeProcess::read_remaining() {
    std::string out;
    if (read_pos_ < read_buf_.size()) {
        out.assign(read_buf_.data() + read_pos_, read_buf_.size() - read_pos_);
        read_buf_.clear();
        read_pos_ = 0;
    }
    char tmp[8192];
    while (out_fd_ >= 0) {
        ssize_t r = ::read(out_fd_, tmp, sizeof(tmp));
        if (r > 0) {
            out.append(tmp, static_cast<std::size_t>(r));
        } else if (r == 0) {
            close_fd(out_fd_);
        } else if (errno == EINTR) {
            continue;
        } else {
            close_fd(out_fd_);
        }
    }
    return out;
}

void PipeProcess::close_stdin() noexcept {
    close_fd(in_fd_);
}

void PipeProcess::kill() noexcept {
    if (pid_ > 0 && !exited_) {
        if (!running()) return;
        ::kill(static_cast<pid_t>(pid_), SIGKILL);
    }
}

int PipeProcess::wait() {
    if (pid_ <= 0) return exit_code_;
    if (exited_) return exit_code_;
    int status = 0;
    struct rusage ru{};
    pid_t rc = 0;
    while ((rc = ::wait4(static_cast<pid_t>(pid_), &status, 0, &ru)) < 0 && errno == EINTR) {}
    if (rc == static_cast<pid_t>(pid_)) {
        record_exit_status(status, ru, exited_, exit_code_, peak_rss_bytes_);
    } else {
        exited_ = true;
        exit_code_ = -1;
    }
    return exit_code_;
}

#else

namespace {

std::wstring utf8_to_wide(std::string_view s) {
    if (s.empty()) return {};
    int needed = ::MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0);
    std::wstring w(static_cast<std::size_t>(needed), L'\0');
    ::MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), w.data(), needed);
    return w;
}

std::wstring quote_win_arg(std::string_view arg) {
    std::wstring w = utf8_to_wide(arg);
    if (!w.empty() && w.find_first_of(L" \t\n\v\"") == std::wstring::npos) {
        return w;
    }
    std::wstring out = L"\"";
    for (std::size_t i = 0; i < w.size(); ++i) {
        std::size_t bs = 0;
        while (i < w.size() && w[i] == L'\\') {
            ++bs;
            ++i;
        }
        if (i == w.size()) {
            out.append(bs * 2, L'\\');
            break;
        } else if (w[i] == L'"') {
            out.append(bs * 2 + 1, L'\\');
            out.push_back(L'"');
        } else {
            out.append(bs, L'\\');
            out.push_back(w[i]);
        }
    }
    out.push_back(L'"');
    return out;
}

std::wstring build_win_cmdline(const std::vector<std::string>& argv) {
    std::wstring cmd;
    for (std::size_t i = 0; i < argv.size(); ++i) {
        if (i > 0) cmd.push_back(L' ');
        cmd += quote_win_arg(argv[i]);
    }
    return cmd;
}

void close_win_handle(void*& h) noexcept {
    if (h != nullptr) {
        ::CloseHandle(static_cast<HANDLE>(h));
        h = nullptr;
    }
}

std::wstring build_win_env_block(const std::map<std::string, std::string>& overrides) {
    if (overrides.empty()) return {};
    auto upper_key = [](const std::wstring& s) {
        std::wstring u = s;
        for (auto& ch : u) ch = static_cast<wchar_t>(::towupper(ch));
        return u;
    };
    // Case-insensitive map keyed by uppercase name, storing original name -> value.
    std::map<std::wstring, std::pair<std::wstring, std::wstring>> env;
    if (LPWCH raw = ::GetEnvironmentStringsW()) {
        const wchar_t* p = raw;
        while (*p != L'\0') {
            std::wstring entry(p);
            p += entry.size() + 1;
            const auto eq = entry.find(L'=', 1);
            if (eq != std::wstring::npos) {
                std::wstring k = entry.substr(0, eq);
                std::wstring v = entry.substr(eq + 1);
                const auto key = upper_key(k);
                env[key] = {std::move(k), std::move(v)};
            }
        }
        ::FreeEnvironmentStringsW(raw);
    }
    for (const auto& [k, v] : overrides) {
        std::wstring wk = utf8_to_wide(k);
        env[upper_key(wk)] = {wk, utf8_to_wide(v)};
    }
    std::wstring block;
    for (const auto& [_, kv] : env) {
        block += kv.first;
        block.push_back(L'=');
        block += kv.second;
        block.push_back(L'\0');
    }
    block.push_back(L'\0');
    return block;
}

} // namespace

ProcessResult run_process(const std::vector<std::string>& argv, const ProcessOptions& opts) {
    if (argv.empty()) throw std::invalid_argument("run_process requires a non-empty argv");
    SECURITY_ATTRIBUTES sa{};
    sa.nLength = sizeof(sa);
    sa.bInheritHandle = TRUE;

    HANDLE in_r = nullptr, in_w = nullptr;
    HANDLE out_r = nullptr, out_w = nullptr;
    HANDLE err_r = nullptr, err_w = nullptr;
    if (!::CreatePipe(&in_r, &in_w, &sa, 0) ||
        !::CreatePipe(&out_r, &out_w, &sa, 0) ||
        !::CreatePipe(&err_r, &err_w, &sa, 0)) {
        if (in_r) ::CloseHandle(in_r); if (in_w) ::CloseHandle(in_w);
        if (out_r) ::CloseHandle(out_r); if (out_w) ::CloseHandle(out_w);
        if (err_r) ::CloseHandle(err_r); if (err_w) ::CloseHandle(err_w);
        throw std::runtime_error("CreatePipe failed");
    }
    ::SetHandleInformation(in_w, HANDLE_FLAG_INHERIT, 0);
    ::SetHandleInformation(out_r, HANDLE_FLAG_INHERIT, 0);
    ::SetHandleInformation(err_r, HANDLE_FLAG_INHERIT, 0);

    STARTUPINFOW si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdInput = in_r;
    si.hStdOutput = out_w;
    si.hStdError = err_w;

    PROCESS_INFORMATION pi{};
    std::wstring cmd = build_win_cmdline(argv);
    std::wstring cwd_w = opts.cwd.has_value() ? opts.cwd->wstring() : std::wstring();
    std::wstring env_block = build_win_env_block(opts.env_overrides);
    DWORD flags = CREATE_NO_WINDOW | (env_block.empty() ? 0 : CREATE_UNICODE_ENVIRONMENT);
    BOOL ok = ::CreateProcessW(
        nullptr, cmd.data(), nullptr, nullptr, TRUE, flags,
        env_block.empty() ? nullptr : env_block.data(),
        cwd_w.empty() ? nullptr : cwd_w.c_str(), &si, &pi);
    ::CloseHandle(in_r);
    ::CloseHandle(out_w);
    ::CloseHandle(err_w);
    if (!ok) {
        ::CloseHandle(in_w); ::CloseHandle(out_r); ::CloseHandle(err_r);
        throw std::runtime_error("CreateProcessW failed");
    }
    ::CloseHandle(pi.hThread);

    ProcessResult res;
    std::thread err_thread([&]() {
        char ebuf[8192];
        DWORD enread = 0;
        while (::ReadFile(err_r, ebuf, sizeof(ebuf), &enread, nullptr) && enread > 0) {
            res.stderr_text.append(ebuf, enread);
        }
    });
    std::thread in_thread([&]() {
        if (!opts.stdin_data.empty()) {
            std::size_t off = 0;
            while (off < opts.stdin_data.size()) {
                DWORD written = 0;
                DWORD chunk = static_cast<DWORD>(std::min<std::size_t>(opts.stdin_data.size() - off, 65536));
                if (!::WriteFile(in_w, opts.stdin_data.data() + off, chunk, &written, nullptr) || written == 0) {
                    break;
                }
                off += written;
            }
        }
        ::CloseHandle(in_w);
    });

    char buf[8192];
    DWORD nread = 0;
    while (::ReadFile(out_r, buf, sizeof(buf), &nread, nullptr) && nread > 0) {
        res.stdout_text.append(buf, nread);
    }
    in_thread.join();
    err_thread.join();
    ::CloseHandle(out_r);
    ::CloseHandle(err_r);

    ::WaitForSingleObject(pi.hProcess, INFINITE);
    DWORD code = 0;
    ::GetExitCodeProcess(pi.hProcess, &code);
    ::CloseHandle(pi.hProcess);
    res.exit_code = static_cast<int>(code);
    return res;
}

PipeProcess::~PipeProcess() {
    close_win_handle(win_in_);
    close_win_handle(win_out_);
    if (win_proc_ != nullptr && !exited_) {
        if (running()) {
            ::TerminateProcess(static_cast<HANDLE>(win_proc_), 1);
            ::WaitForSingleObject(static_cast<HANDLE>(win_proc_), INFINITE);
        }
        exited_ = true;
    }
    close_win_handle(win_proc_);
}

PipeProcess::PipeProcess(PipeProcess&& other) noexcept
    : pid_(other.pid_),
      win_proc_(other.win_proc_),
      win_in_(other.win_in_),
      win_out_(other.win_out_),
      read_buf_(std::move(other.read_buf_)),
      read_pos_(other.read_pos_),
      exited_(other.exited_),
      exit_code_(other.exit_code_),
      peak_rss_bytes_(other.peak_rss_bytes_) {
    other.pid_ = -1;
    other.win_proc_ = nullptr;
    other.win_in_ = nullptr;
    other.win_out_ = nullptr;
    other.read_pos_ = 0;
    other.exited_ = true;
}

PipeProcess& PipeProcess::operator=(PipeProcess&& other) noexcept {
    if (this != &other) {
        this->~PipeProcess();
        new (this) PipeProcess(std::move(other));
    }
    return *this;
}

PipeProcess PipeProcess::spawn(const std::vector<std::string>& argv, const ProcessOptions& opts) {
    if (argv.empty()) throw std::invalid_argument("PipeProcess::spawn requires non-empty argv");
    SECURITY_ATTRIBUTES sa{};
    sa.nLength = sizeof(sa);
    sa.bInheritHandle = TRUE;

    HANDLE in_r = nullptr, in_w = nullptr;
    HANDLE out_r = nullptr, out_w = nullptr;
    if (!::CreatePipe(&in_r, &in_w, &sa, 0) || !::CreatePipe(&out_r, &out_w, &sa, 0)) {
        if (in_r) ::CloseHandle(in_r); if (in_w) ::CloseHandle(in_w);
        if (out_r) ::CloseHandle(out_r); if (out_w) ::CloseHandle(out_w);
        throw std::runtime_error("CreatePipe failed");
    }
    ::SetHandleInformation(in_w, HANDLE_FLAG_INHERIT, 0);
    ::SetHandleInformation(out_r, HANDLE_FLAG_INHERIT, 0);

    STARTUPINFOW si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdInput = in_r;
    si.hStdOutput = out_w;
    si.hStdError = opts.discard_stderr ? nullptr : ::GetStdHandle(STD_ERROR_HANDLE);
    HANDLE log = INVALID_HANDLE_VALUE;
    if (opts.output_log) {
        log = ::CreateFileW(opts.output_log->c_str(), GENERIC_WRITE, FILE_SHARE_READ, &sa,
                            CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (log == INVALID_HANDLE_VALUE) {
            ::CloseHandle(in_r); ::CloseHandle(in_w); ::CloseHandle(out_r); ::CloseHandle(out_w);
            throw std::runtime_error("Cannot open player log");
        }
        si.hStdOutput = si.hStdError = log;
    }

    PROCESS_INFORMATION pi{};
    std::wstring cmd = build_win_cmdline(argv);
    std::wstring cwd_w = opts.cwd.has_value() ? opts.cwd->wstring() : std::wstring();
    std::wstring env_block = build_win_env_block(opts.env_overrides);
    DWORD flags = CREATE_NO_WINDOW | (env_block.empty() ? 0 : CREATE_UNICODE_ENVIRONMENT);
    BOOL ok = ::CreateProcessW(
        nullptr, cmd.data(), nullptr, nullptr, TRUE, flags,
        env_block.empty() ? nullptr : env_block.data(),
        cwd_w.empty() ? nullptr : cwd_w.c_str(), &si, &pi);
    if (log != INVALID_HANDLE_VALUE) ::CloseHandle(log);
    ::CloseHandle(in_r);
    ::CloseHandle(out_w);
    if (!ok) {
        ::CloseHandle(in_w); ::CloseHandle(out_r);
        throw std::runtime_error("CreateProcessW failed");
    }
    ::CloseHandle(pi.hThread);

    PipeProcess proc;
    proc.pid_ = static_cast<int64_t>(pi.dwProcessId);
    proc.win_proc_ = pi.hProcess;
    proc.win_in_ = in_w;
    proc.win_out_ = out_r;
    proc.read_buf_.reserve(65536);
    return proc;
}

bool PipeProcess::running() const noexcept {
    if (win_proc_ == nullptr || exited_) return false;
    DWORD w = ::WaitForSingleObject(static_cast<HANDLE>(win_proc_), 0);
    if (w == WAIT_TIMEOUT) return true;
    DWORD code = 0;
    ::GetExitCodeProcess(static_cast<HANDLE>(win_proc_), &code);
    PROCESS_MEMORY_COUNTERS pmc{};
    if (::GetProcessMemoryInfo(static_cast<HANDLE>(win_proc_), &pmc, sizeof(pmc))) {
        peak_rss_bytes_ = static_cast<uint64_t>(pmc.PeakWorkingSetSize);
    }
    exited_ = true;
    exit_code_ = static_cast<int>(code);
    return false;
}

void PipeProcess::write_raw(std::string_view data) {
    if (win_in_ == nullptr) throw std::runtime_error("PipeProcess stdin is closed");
    std::size_t off = 0;
    while (off < data.size()) {
        DWORD w = 0;
        if (!::WriteFile(static_cast<HANDLE>(win_in_), data.data() + off,
                         static_cast<DWORD>(data.size() - off), &w, nullptr)) {
            throw std::runtime_error("PipeProcess WriteFile failed");
        }
        off += w;
    }
}

void PipeProcess::write_line(std::string_view line) {
    std::string buf;
    buf.reserve(line.size() + 1);
    buf.append(line);
    buf.push_back('\n');
    write_raw(buf);
}

bool PipeProcess::read_line(std::string& out_line) {
    out_line.clear();
    char tmp[16384];
    while (true) {
        auto nl = read_buf_.find('\n', read_pos_);
        if (nl != std::string::npos) {
            out_line.assign(read_buf_.data() + read_pos_, nl - read_pos_);
            if (!out_line.empty() && out_line.back() == '\r') out_line.pop_back();
            read_pos_ = nl + 1;
            if (read_pos_ >= read_buf_.size()) { read_buf_.clear(); read_pos_ = 0; }
            else if (read_pos_ > 32768) { read_buf_.erase(0, read_pos_); read_pos_ = 0; }
            return true;
        }
        if (win_out_ == nullptr) {
            if (read_pos_ < read_buf_.size()) {
                out_line.assign(read_buf_.data() + read_pos_, read_buf_.size() - read_pos_);
                read_buf_.clear(); read_pos_ = 0;
                return true;
            }
            return false;
        }
        DWORD r = 0;
        if (::ReadFile(static_cast<HANDLE>(win_out_), tmp, sizeof(tmp), &r, nullptr) && r > 0) {
            read_buf_.append(tmp, r);
        } else {
            close_win_handle(win_out_);
            if (read_pos_ < read_buf_.size()) {
                out_line.assign(read_buf_.data() + read_pos_, read_buf_.size() - read_pos_);
                read_buf_.clear(); read_pos_ = 0;
                return true;
            }
            return false;
        }
    }
}

std::string PipeProcess::read_remaining() {
    std::string out;
    if (read_pos_ < read_buf_.size()) {
        out.assign(read_buf_.data() + read_pos_, read_buf_.size() - read_pos_);
        read_buf_.clear(); read_pos_ = 0;
    }
    char tmp[8192];
    while (win_out_ != nullptr) {
        DWORD r = 0;
        if (::ReadFile(static_cast<HANDLE>(win_out_), tmp, sizeof(tmp), &r, nullptr) && r > 0) {
            out.append(tmp, r);
        } else {
            close_win_handle(win_out_);
        }
    }
    return out;
}

void PipeProcess::close_stdin() noexcept {
    close_win_handle(win_in_);
}

void PipeProcess::kill() noexcept {
    if (win_proc_ != nullptr && !exited_ && running()) {
        ::TerminateProcess(static_cast<HANDLE>(win_proc_), 1);
    }
}

int PipeProcess::wait() {
    if (win_proc_ == nullptr) return exit_code_;
    if (exited_) return exit_code_;
    ::WaitForSingleObject(static_cast<HANDLE>(win_proc_), INFINITE);
    PROCESS_MEMORY_COUNTERS pmc{};
    if (::GetProcessMemoryInfo(static_cast<HANDLE>(win_proc_), &pmc, sizeof(pmc))) {
        peak_rss_bytes_ = static_cast<uint64_t>(pmc.PeakWorkingSetSize);
    }
    DWORD code = 0;
    ::GetExitCodeProcess(static_cast<HANDLE>(win_proc_), &code);
    exited_ = true;
    exit_code_ = static_cast<int>(code);
    return exit_code_;
}

#endif

} // namespace btk::core
