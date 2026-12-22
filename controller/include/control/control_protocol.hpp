#pragma once

#include <cstddef>
#include <string>

// Bounded line codec only. It does not impose execution or timing semantics.
namespace control_protocol {

static const std::size_t kMaxLineBytes = 512;
static const std::size_t kSessionIdMaxBytes = 32;

enum class CommandKind { BEGIN, TARGET, END };
struct Command {
    CommandKind kind;
    std::string session_id;
    unsigned long long sequence;
    double positions_rad[2][7]; // A then B; used only for TARGET
    Command();
};

enum class ResultStatus { ACCEPTED, COMPLETED, REJECTED, OUTCOME_UNKNOWN };
struct Result {
    std::string session_id;
    unsigned long long sequence;
    ResultStatus status;
    std::string reason; // optional stable machine-readable reason
};

// Wire forms: BEGIN <id>; TARGET <id> <positive-seq> <14 finite radians>;
// END <id> <positive-seq>; RESULT <id> <seq> <status> [reason] (BEGIN uses seq 0).
// Input may have one terminal LF or CRLF. No retry behavior is defined here.
bool serialize_command(const Command& command, std::string& line);
bool parse_command(const std::string& line, Command& command);
bool serialize_result(const Result& result, std::string& line);
bool parse_result(const std::string& line, Result& result);

} // namespace control_protocol
