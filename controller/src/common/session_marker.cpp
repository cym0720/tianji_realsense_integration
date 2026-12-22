#include "session_marker.hpp"
#include <fcntl.h>
#include <unistd.h>

SessionMarker::SessionMarker(const std::string& path) : path_(path), owns_(false) {
    const std::string::size_type slash = path.rfind('/');
    directory_ = slash == std::string::npos ? "." : (slash == 0 ? "/" : path.substr(0, slash));
}

bool SessionMarker::sync_directory() const {
    const int fd = open(directory_.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd < 0) return false;
    const bool ok = fsync(fd) == 0;
    close(fd);
    return ok;
}

bool SessionMarker::begin() {
    if (path_.empty() || path_[path_.size() - 1] == '/') return false;
    const int fd = open(path_.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd < 0) return false;
    static const char marker[] = "command session incomplete\n";
    const ssize_t written = write(fd, marker, sizeof(marker) - 1);
    const bool synced = written == static_cast<ssize_t>(sizeof(marker) - 1) && fsync(fd) == 0;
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
