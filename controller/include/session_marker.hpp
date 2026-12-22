#pragma once
#include <string>

// A missing marker means no persisted session was started. A present marker,
// regardless of contents, requires manual inspection before another session.
// The caller must provide a stable, private directory on persistent storage.
class SessionMarker {
public:
    explicit SessionMarker(const std::string& path);
    // Create and durably sync a marker before any mode-changing command.
    // Returns false if one already exists or the marker cannot be persisted.
    bool begin();
    // Call only after the arm's exit and SDK release have both been confirmed.
    bool complete();
private:
    bool sync_directory() const;
    std::string path_;
    std::string directory_;
    bool owns_;
};
