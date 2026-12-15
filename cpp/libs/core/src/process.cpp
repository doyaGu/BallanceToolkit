#include "btk/core/process.hpp"

#include <cerrno>
#include <csignal>
#include <cstring>
#include <stdexcept>

#if defined(_WIN32)
#include <windows.h>
#else
#include <fcntl.h>
#include <poll.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace btk::core {

#if !defined(_WIN32)

namespace {

void close_fd(int& fd) noexcept {
    if (fd >= 0) {
        ::close(fd);
        fd = -1;
    }
}

void set_nonblocking(int fd) noexcept {
    int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags >= 0) {
        ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }
}

} // namespace

ProcessResult run_process(const std::vector<std::string>& argv, const ProcessOptions& opts) {
    if (argv.empty()) {
        throw std::invalid_argument("run_process requires a non-empty argv");
    }

    int in_pipe[2] = {-1, -1};
    int out_pipe[2] = {-1, -1};
    int err_pipe[2] = {-1, -1};
    if (::pipe(in_pipe) != 0 || ::pipe(out_pipe) != 0 || ::pipe(err_pipe) != 0) {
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

        if (opts.cwd.has_value()) {
            if (::chdir(opts.cwd->c_str()) != 0) {
                _exit(127);
            }
        }
        for (const auto& [k, v] : opts.env_overrides) {
            ::setenv(k.c_str(), v.c_str(), 1);
        }

        std::vector<char*> cargv;
        cargv.reserve(argv.size() + 1);
        for (const auto& s : argv) {
            cargv.push_back(const_cast<char*>(s.c_str()));
        }
        cargv.push_back(nullptr);
        ::execvp(cargv[0], cargv.data());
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
        ::kill(static_cast<pid_t>(pid_), SIGKILL);
        int st = 0;
        while (::waitpid(static_cast<pid_t>(pid_), &st, 0) < 0 && errno == EINTR) {}
        exited_ = true;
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

    int in_pipe[2] = {-1, -1};
    int out_pipe[2] = {-1, -1};
    if (::pipe(in_pipe) != 0 || ::pipe(out_pipe) != 0) {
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
        if (opts.discard_stderr) {
            int devnull = ::open("/dev/null", O_WRONLY);
            if (devnull >= 0) {
                ::dup2(devnull, STDERR_FILENO);
                ::close(devnull);
            }
        }
        ::close(in_pipe[0]); ::close(in_pipe[1]);
        ::close(out_pipe[0]); ::close(out_pipe[1]);

        if (opts.cwd.has_value()) {
            if (::chdir(opts.cwd->c_str()) != 0) _exit(127);
        }
        for (const auto& [k, v] : opts.env_overrides) {
            ::setenv(k.c_str(), v.c_str(), 1);
        }
        std::vector<char*> cargv;
        cargv.reserve(argv.size() + 1);
        for (const auto& s : argv) cargv.push_back(const_cast<char*>(s.c_str()));
        cargv.push_back(nullptr);
        ::execvp(cargv[0], cargv.data());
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
    pid_t rc = ::waitpid(static_cast<pid_t>(pid_), &status, WNOHANG);
    return rc == 0;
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
        ::kill(static_cast<pid_t>(pid_), SIGKILL);
    }
}

int PipeProcess::wait() {
    if (pid_ <= 0) return exit_code_;
    if (exited_) return exit_code_;
    int status = 0;
    struct rusage ru{};
    while (::wait4(static_cast<pid_t>(pid_), &status, 0, &ru) < 0 && errno == EINTR) {}
    exited_ = true;
#if defined(__APPLE__)
    peak_rss_bytes_ = static_cast<uint64_t>(ru.ru_maxrss);
#else
    peak_rss_bytes_ = static_cast<uint64_t>(ru.ru_maxrss) * 1024ULL;
#endif
    if (WIFEXITED(status)) {
        exit_code_ = WEXITSTATUS(status);
    } else if (WIFSIGNALED(status)) {
        exit_code_ = 128 + WTERMSIG(status);
    } else {
        exit_code_ = -1;
    }
    return exit_code_;
}

#else

ProcessResult run_process(const std::vector<std::string>& argv, const ProcessOptions& opts) {
    (void)argv;
    (void)opts;
    throw std::runtime_error("Win32 run_process not yet implemented");
}

PipeProcess::~PipeProcess() = default;
PipeProcess::PipeProcess(PipeProcess&&) noexcept = default;
PipeProcess& PipeProcess::operator=(PipeProcess&&) noexcept = default;
PipeProcess PipeProcess::spawn(const std::vector<std::string>&, const ProcessOptions&) {
    throw std::runtime_error("Win32 PipeProcess not yet implemented");
}
bool PipeProcess::running() const noexcept { return false; }
void PipeProcess::write_raw(std::string_view) {}
void PipeProcess::write_line(std::string_view) {}
bool PipeProcess::read_line(std::string&) { return false; }
std::string PipeProcess::read_remaining() { return {}; }
void PipeProcess::close_stdin() noexcept {}
void PipeProcess::kill() noexcept {}
int PipeProcess::wait() { return -1; }

#endif

} // namespace btk::core
