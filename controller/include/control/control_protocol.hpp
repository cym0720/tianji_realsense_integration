#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

// Bounded line codec only. It does not impose execution or timing semantics.
namespace control_protocol {

static const std::size_t kMaxLineBytes = 512;
static const std::size_t kSessionIdMaxBytes = 32;

enum class CommandKind { BEGIN, TARGET, GRIPPER, END, CANCEL };
struct Command {
    CommandKind kind;
    std::string session_id;
    unsigned long long sequence;
    double positions_rad[2][7]; // A then B; used only for TARGET
    int gripper_arm;             // 0 = left/A, 1 = right/B
    unsigned short gripper_position; // device raw position, 0..1000
    Command();
    std::uint64_t trace_id = 0; // internal only, never part of the wire format
};

enum class ResultStatus { ACCEPTED, COMPLETED, REJECTED, OUTCOME_UNKNOWN };
struct Result {
    std::string session_id;
    unsigned long long sequence;
    ResultStatus status;
    std::string reason; // optional stable machine-readable reason
    std::uint64_t trace_id = 0; // internal only
};

// Wire forms: BEGIN <id>; TARGET <id> <positive-seq> <14 finite radians>;
// GRIPPER <id> <positive-seq> <A|B> <raw-0..1000>;
// END <id> <positive-seq>; RESULT <id> <seq> <status> [reason] (BEGIN uses seq 0).
// Input may have one terminal LF or CRLF. No retry behavior is defined here.
bool serialize_command(const Command& command, std::string& line);
bool parse_command(const std::string& line, Command& command);
bool serialize_result(const Result& result, std::string& line);
bool parse_result(const std::string& line, Result& result);

} // namespace control_protocol
