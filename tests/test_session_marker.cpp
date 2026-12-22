#include "session_marker.hpp"
#include <cassert>
#include <cstdlib>
#include <fstream>
#include <string>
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
    SessionMarker missing_parent(std::string(directory) + "/missing/pending");
    assert(!missing_parent.begin());
    assert(rmdir(directory) == 0);
}
