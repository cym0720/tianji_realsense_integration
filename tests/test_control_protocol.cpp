#include "control_protocol.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>

using namespace control_protocol;

int main() {
    Command c;
    c.session_id = "session_01-A";
    std::string line;
    c.kind = CommandKind::BEGIN;
    assert(serialize_command(c, line) && line == "BEGIN session_01-A\n");
    Command decoded;
    assert(parse_command(line, decoded) && decoded.kind == CommandKind::BEGIN);
    assert(!parse_command("BEGIN session extra", decoded));
    Result begin_result; begin_result.session_id = c.session_id; begin_result.sequence = 0;
    begin_result.status = ResultStatus::ACCEPTED;
    Result begin_reply;
    assert(serialize_result(begin_result, line) && parse_result(line, begin_reply));
    assert(begin_reply.sequence == 0 && begin_reply.session_id == c.session_id);

    c.kind = CommandKind::TARGET; c.sequence = 7;
    for (int a = 0; a < 2; ++a) for (int j = 0; j < 7; ++j)
        c.positions_rad[a][j] = a * 10.0 + j / 7.0;
    assert(serialize_command(c, line) && line.size() <= kMaxLineBytes);
    assert(parse_command(line, decoded) && decoded.kind == CommandKind::TARGET);
    assert(decoded.session_id == c.session_id && decoded.sequence == 7);
    for (int a = 0; a < 2; ++a) for (int j = 0; j < 7; ++j)
        assert(std::fabs(decoded.positions_rad[a][j] - c.positions_rad[a][j]) < 1e-14);
    const std::string valid = line.substr(0, line.size() - 1);
    assert(parse_command(valid + "\r\n", decoded));
    assert(!parse_command(valid + " extra", decoded));
    assert(!parse_command(valid + "\n\n", decoded));
    assert(!parse_command(std::string(kMaxLineBytes + 1, 'x'), decoded));
    assert(!parse_command("TARGET bad/id 1 0 0 0 0 0 0 0 0 0 0 0 0 0", decoded));
    assert(!parse_command("TARGET " + std::string(kSessionIdMaxBytes + 1, 'a') + " 1 0", decoded));
    assert(!parse_command("TARGET s 0 0 0 0 0 0 0 0 0 0 0 0 0 0", decoded));
    assert(!parse_command("TARGET s +1 0 0 0 0 0 0 0 0 0 0 0 0 0", decoded));
    assert(!parse_command("TARGET s 18446744073709551616 0 0 0 0 0 0 0 0 0 0 0 0 0", decoded));
    assert(!parse_command("TARGET s 1 0 0 0 0 0 0 0 0 0 0 0 0", decoded));
    assert(!parse_command("TARGET s 1 0 0 0 0 0 0 0 0 0 0 0 0 0 extra", decoded));
    assert(!parse_command("TARGET s 1 nan 0 0 0 0 0 0 0 0 0 0 0 0 0", decoded));
    assert(!parse_command("TARGET s 1 inf 0 0 0 0 0 0 0 0 0 0 0 0 0", decoded));
    assert(!parse_command("TARGET s 1 1e9999 0 0 0 0 0 0 0 0 0 0 0 0 0", decoded));
    c.positions_rad[0][0] = std::numeric_limits<double>::infinity();
    assert(!serialize_command(c, line) && line.empty());
    c.positions_rad[0][0] = 0; c.sequence = 0;
    assert(!serialize_command(c, line));

    c.kind = CommandKind::CANCEL; c.sequence = 1;
    assert(serialize_command(c,line) && line=="CANCEL session_01-A 1\n");
    assert(parse_command(line,decoded) && decoded.kind==CommandKind::CANCEL && decoded.sequence==1);
    c.sequence=2; assert(!serialize_command(c,line));
    assert(!parse_command("CANCEL s 2",decoded) && !parse_command("CANCEL s 1 extra",decoded));

    c.kind = CommandKind::END; c.sequence = 8;
    assert(serialize_command(c, line) && parse_command(line, decoded));
    assert(decoded.kind == CommandKind::END && decoded.sequence == 8);
    assert(!parse_command("END s 2 extra", decoded));

    c.kind = CommandKind::GRIPPER; c.sequence = 9; c.gripper_arm = 1; c.gripper_position = 950;
    assert(serialize_command(c, line) && line == "GRIPPER session_01-A 9 B 950\n");
    assert(parse_command(line, decoded) && decoded.kind == CommandKind::GRIPPER && decoded.gripper_arm == 1 && decoded.gripper_position == 950);
    assert(parse_command("GRIPPER s 1 A 0\n", decoded) && decoded.gripper_position == 0);
    assert(parse_command("GRIPPER s 1 B 1000\n", decoded) && decoded.gripper_position == 1000);
    assert(!parse_command("GRIPPER s 1 A 1001\n", decoded));
    assert(!parse_command("GRIPPER s 1 A -1\n", decoded));
    assert(!parse_command("GRIPPER s 1 C 500\n", decoded));
    assert(!parse_command("GRIPPER s 1 A 1.5\n", decoded));
    assert(!parse_command("GRIPPER s 1 A 500 extra\n", decoded));

    const ResultStatus statuses[] = {ResultStatus::ACCEPTED, ResultStatus::COMPLETED,
        ResultStatus::REJECTED, ResultStatus::OUTCOME_UNKNOWN};
    for (std::size_t i = 0; i < sizeof(statuses) / sizeof(statuses[0]); ++i) {
        Result r; r.session_id = "s"; r.sequence = 9; r.status = statuses[i];
        assert(serialize_result(r, line));
        Result out; assert(parse_result(line, out));
        assert(out.session_id == "s" && out.sequence == 9 && out.status == statuses[i]);
    }
    Result result; result.session_id = "s"; result.sequence = 1; result.status = ResultStatus::ACCEPTED;
    assert(!parse_result("RESULT s 1 accepted bad/reason\n", result));
    assert(parse_result("RESULT s 1 rejected unsafe_feedback\n", result) && result.reason == "unsafe_feedback");
    assert(!parse_result("RESULT bad/id 1 rejected\n", result));
    assert(!parse_result("RESULT s 1 unknown\n", result));
    std::cout << "control protocol codec boundaries passed\n";
    return 0;
}
