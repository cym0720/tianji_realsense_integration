#include "session_marker.hpp"
#include <cerrno>
#include <fcntl.h>
#include <fstream>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

namespace {
bool valid_boot(const std::string& id) {
    if (id.size() != 36 || id == "00000000-0000-0000-0000-000000000000") return false;
    for (std::size_t i = 0; i < id.size(); ++i) {
        const char c = id[i];
        if (i == 8 || i == 13 || i == 18 || i == 23) { if (c != '-') return false; }
        else if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    }
    return true;
}
bool valid_kind(const std::string& kind) { return kind == "drag" || kind == "move"; }
const std::string prefix = "tianji-session-v1\nboot_id=";
}

SessionMarker::SessionMarker(const std::string& path)
    : path_(path), versioned_(false), owns_(false) {
    const std::string::size_type slash = path.rfind('/');
    directory_ = slash == std::string::npos ? "." : (slash == 0 ? "/" : path.substr(0, slash));
}
SessionMarker::SessionMarker(const std::string& path, const std::string& boot, const std::string& kind)
    : SessionMarker(path) {
    versioned_ = true;
    boot_ = boot;
    kind_ = kind;
}
std::string SessionMarker::boot_id() {
    std::ifstream file("/proc/sys/kernel/random/boot_id");
    std::string boot;
    return std::getline(file, boot) && valid_boot(boot) ? boot : std::string();
}
MarkerState SessionMarker::inspect(const std::string& path, const std::string& boot, const std::string& kind) {
    const int fd = open(path.c_str(), O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return errno == ENOENT ? MarkerState::Missing : MarkerState::Unverified;
    struct stat st;
    char data[256];
    const ssize_t n = fstat(fd, &st) == 0 && S_ISREG(st.st_mode) ? read(fd, data, sizeof(data)) : -1;
    close(fd);
    if (n <= 0 || n == static_cast<ssize_t>(sizeof(data)) || !valid_boot(boot) || !valid_kind(kind)) return MarkerState::Unverified;
    const std::string text(data, n);
    if (text.compare(0, prefix.size(), prefix) != 0) return MarkerState::Unverified;
    const std::string recorded = text.substr(prefix.size(), 36);
    if (!valid_boot(recorded)) return MarkerState::Unverified;
    const std::string header = prefix + recorded + "\nkind=" + kind + "\nsession=";
    if (text.compare(0, header.size(), header) != 0 || text.size() <= header.size() + 1 || text.back() != '\n')
        return MarkerState::Unverified;
    const std::string session = text.substr(header.size(), text.size() - header.size() - 1);
    if (session.find_first_not_of("0123456789-") != std::string::npos || session.find_first_of("0123456789") == std::string::npos)
        return MarkerState::Unverified;
    return boot == recorded ? MarkerState::CurrentBoot : MarkerState::PreviousBoot;
}
bool SessionMarker::archive_previous(const std::string& path, const std::string& boot, const std::string& kind) {
    if (inspect(path, boot, kind) != MarkerState::PreviousBoot) return false;
    const SessionMarker location(path);
    const std::string archive = path + ".archive." + boot;
    // Preserve the original until its archive directory entry is durable.
    if (link(path.c_str(), archive.c_str()) != 0 || !location.sync_directory()) return false;
    if (unlink(path.c_str()) != 0) return false;
    if (location.sync_directory()) return true;
    // Best-effort restore of the blocking name if the final sync failed.
    if (link(archive.c_str(), path.c_str()) == 0) location.sync_directory();
    return false;
}

bool SessionMarker::sync_directory() const {
    const int fd = open(directory_.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd < 0) return false;
    const bool ok = fsync(fd) == 0;
    close(fd);
    return ok;
}

bool SessionMarker::begin() {
    if (path_.empty() || path_.back() == '/') return false;
    std::string marker = "command session incomplete\n";
    if (versioned_) {
        timespec now;
        if (!valid_boot(boot_) || !valid_kind(kind_) || clock_gettime(CLOCK_MONOTONIC, &now) != 0) return false;
        marker = prefix + boot_ + "\nkind=" + kind_ + "\nsession=" + std::to_string(getpid()) + "-" +
                 std::to_string(now.tv_sec) + "-" + std::to_string(now.tv_nsec) + "\n";
    }
    const int fd = open(path_.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd < 0) return false;
    const ssize_t written = write(fd, marker.data(), marker.size());
    const bool synced = written == static_cast<ssize_t>(marker.size()) && fsync(fd) == 0;
    const bool closed = close(fd) == 0;
    // On any failure leave the marker in place; uncertainty must fail closed.
    owns_ = synced && closed && sync_directory();
    return owns_;
}

bool SessionMarker::complete() {
    if (!owns_) return false;
    if (unlink(path_.c_str()) != 0) return false;
    owns_ = false;
    return sync_directory();
}
