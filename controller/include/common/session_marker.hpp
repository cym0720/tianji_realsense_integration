#pragma once
#include <string>

enum class MarkerState { Missing, CurrentBoot, PreviousBoot, Unverified };

// An existing marker blocks a new session until clean completion or verified recovery.
// The caller must provide a stable, private directory on persistent storage.
class SessionMarker {
public:
    explicit SessionMarker(const std::string& path);
    SessionMarker(const std::string& path, const std::string& boot, const std::string& kind);
    static std::string boot_id();
    static MarkerState inspect(const std::string& path, const std::string& boot, const std::string& kind);
    // Caller must hold exclusive service ownership and verify recovery evidence first.
    static bool archive_previous(const std::string& path, const std::string& boot, const std::string& kind);
    // Create and durably sync a marker before any mode-changing command.
    // Returns false if one already exists or the marker cannot be persisted.
    bool begin();
    // Call only after the arm's exit and SDK release have both been confirmed.
    bool complete();
private:
    bool sync_directory() const;
    std::string path_;
    std::string directory_;
    std::string boot_, kind_;
    bool versioned_;
    bool owns_;
};
