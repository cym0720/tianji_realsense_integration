#include "session_marker.hpp"
#include <cassert>
#include <cstdlib>
#include <fstream>
#include <signal.h>
#include <string>
#include <sys/wait.h>
#include <unistd.h>

int main() {
    char temp[] = "/tmp/tianji-marker-XXXXXX";
    char* directory = mkdtemp(temp);
    assert(directory);
    const std::string path = std::string(directory) + "/pending";
    SessionMarker first(path);
    assert(first.begin());
    SessionMarker after_crash(path);
    assert(!after_crash.begin());
    assert(!after_crash.complete()); // cannot remove another session's marker
    assert(first.complete());
    assert(after_crash.begin());
    assert(after_crash.complete());
    assert(!after_crash.complete());
    int ready[2];
    assert(pipe(ready) == 0);
    const pid_t child = fork();
    assert(child >= 0);
    if (child == 0) {
        close(ready[0]);
        SessionMarker active(path);
        if (!active.begin() || write(ready[1], "1", 1) != 1) _exit(1);
        for (;;) pause();
    }
    close(ready[1]);
    char signal = 0;
    assert(read(ready[0], &signal, 1) == 1 && signal == '1');
    close(ready[0]);
    assert(kill(child, SIGKILL) == 0);
    int status = 0;
    assert(waitpid(child, &status, 0) == child && WIFSIGNALED(status));
    SessionMarker restarted(path);
    assert(!restarted.begin()); // killed worker's marker survives a new process
    assert(!restarted.complete());
    assert(unlink(path.c_str()) == 0); // stand in for verified manual recovery
    SessionMarker missing_parent(std::string(directory) + "/missing/pending");
    assert(!missing_parent.begin());
    const std::string a = "aaaaaaaa-aaaa-4aaa-aaaa-aaaaaaaaaaaa";
    const std::string b = "bbbbbbbb-bbbb-4bbb-bbbb-bbbbbbbbbbbb";
    assert(SessionMarker::inspect(path, b, "drag") == MarkerState::Missing);
    SessionMarker scoped(path, a, "drag");
    assert(scoped.begin());
    assert(SessionMarker::inspect(path, a, "drag") == MarkerState::CurrentBoot);
    assert(SessionMarker::inspect(path, b, "drag") == MarkerState::PreviousBoot);
    assert(SessionMarker::inspect(path, b, "move") == MarkerState::Unverified);
    assert(!SessionMarker::archive_previous(path, a, "drag"));
    assert(!SessionMarker::archive_previous(path, b, "move"));
    assert(SessionMarker::archive_previous(path, b, "drag"));
    assert(SessionMarker::inspect(path, b, "drag") == MarkerState::Missing);
    const std::string archive = path + ".archive." + b;
    assert(SessionMarker::inspect(archive, b, "drag") == MarkerState::PreviousBoot);
    assert(scoped.begin());
    assert(!SessionMarker::archive_previous(path, b, "drag")); // do not overwrite existing archive
    assert(scoped.complete());
    assert(unlink(archive.c_str()) == 0);
    assert(first.begin());
    assert(SessionMarker::inspect(path, b, "drag") == MarkerState::Unverified);
    assert(!SessionMarker::archive_previous(path, b, "drag"));
    assert(first.complete());
    assert(symlink("nonexistent", path.c_str()) == 0);
    assert(SessionMarker::inspect(path, b, "drag") == MarkerState::Unverified);
    assert(unlink(path.c_str()) == 0);
    SessionMarker invalid(path, "", "drag");
    assert(!invalid.begin());
    assert(SessionMarker::inspect(path, b, "drag") == MarkerState::Missing);
    assert(rmdir(directory) == 0);
}
