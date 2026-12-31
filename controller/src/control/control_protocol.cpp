#include "control_protocol.hpp"

#include <cmath>
#include <climits>
#include <iomanip>
#include <locale>
#include <sstream>
#include <vector>

namespace control_protocol
{
    namespace
    {

        bool valid_id(const std::string &id)
        {
            if (id.empty() || id.size() > kSessionIdMaxBytes)
                return false;
            for (std::size_t i = 0; i < id.size(); ++i)
            {
                const char c = id[i];
                if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                      (c >= '0' && c <= '9') || c == '_' || c == '-'))
                    return false;
            }
            return true;
        }

        bool tokenize(const std::string &input, std::vector<std::string> &tokens)
        {
            tokens.clear();
            if (input.empty() || input.size() > kMaxLineBytes)
                return false;
            std::size_t end = input.size();
            if (input[end - 1] == '\n')
            {
                --end;
                if (end && input[end - 1] == '\r')
                    --end;
            }
            if (end == 0 || input.substr(0, end).find_first_of("\r\n") != std::string::npos)
                return false;
            std::size_t i = 0;
            while (i < end)
            {
                while (i < end && (input[i] == ' ' || input[i] == '\t'))
                    ++i;
                if (i == end)
                    break;
                const std::size_t start = i;
                while (i < end && input[i] != ' ' && input[i] != '\t')
                    ++i;
                tokens.push_back(input.substr(start, i - start));
            }
            return true;
        }

        bool parse_number(const std::string &token, double &value)
        {
            std::istringstream stream(token);
            stream.imbue(std::locale::classic());
            stream >> value;
            if (!stream || !std::isfinite(value))
                return false;
            char extra;
            return !(stream >> extra);
        }

        bool parse_sequence(const std::string &token, unsigned long long &value)
        {
            if (token.empty())
                return false;
            unsigned long long n = 0;
            for (std::size_t i = 0; i < token.size(); ++i)
            {
                if (token[i] < '0' || token[i] > '9')
                    return false;
                const unsigned digit = static_cast<unsigned>(token[i] - '0');
                if (n > (ULLONG_MAX - digit) / 10)
                    return false;
                n = n * 10 + digit;
            }
            if (n == 0)
                return false;
            value = n;
            return true;
        }

        const char *status_name(ResultStatus status)
        {
            switch (status)
            {
            case ResultStatus::ACCEPTED:
                return "accepted";
            case ResultStatus::COMPLETED:
                return "completed";
            case ResultStatus::REJECTED:
                return "rejected";
            case ResultStatus::OUTCOME_UNKNOWN:
                return "outcome_unknown";
            }
            return NULL;
        }

        bool parse_status(const std::string &text, ResultStatus &status)
        {
            if (text == "accepted")
                status = ResultStatus::ACCEPTED;
            else if (text == "completed")
                status = ResultStatus::COMPLETED;
            else if (text == "rejected")
                status = ResultStatus::REJECTED;
            else if (text == "outcome_unknown")
                status = ResultStatus::OUTCOME_UNKNOWN;
            else
                return false;
            return true;
        }
    }

    Command::Command() : kind(CommandKind::BEGIN), session_id(), sequence(0), positions_rad(), gripper_arm(-1), gripper_position(0) {}

    bool serialize_command(const Command &command, std::string &line)
    {
        line.clear();
        if (!valid_id(command.session_id))
            return false;
        std::ostringstream stream;
        stream.imbue(std::locale::classic());
        if (command.kind == CommandKind::BEGIN)
            stream << "BEGIN " << command.session_id << '\n';
        else if (command.kind == CommandKind::CANCEL)
        {
            if (command.sequence != 1)
                return false;
            stream << "CANCEL " << command.session_id << " 1\n";
        }
        else if (command.kind == CommandKind::END)
        {
            if (command.sequence == 0)
                return false;
            stream << "END " << command.session_id << ' ' << command.sequence << '\n';
        }
        else if (command.kind == CommandKind::GRIPPER)
        {
            if (command.sequence == 0 || (command.gripper_arm != 0 && command.gripper_arm != 1) || command.gripper_position > 1000)
                return false;
            stream << "GRIPPER " << command.session_id << ' ' << command.sequence << ' '
                   << (command.gripper_arm == 0 ? 'A' : 'B') << ' ' << command.gripper_position << '\n';
        }
        else if (command.kind == CommandKind::TARGET)
        {
            if (command.sequence == 0)
                return false;
            stream << "TARGET " << command.session_id << ' ' << command.sequence << std::setprecision(17);
            for (int a = 0; a < 2; ++a)
                for (int j = 0; j < 7; ++j)
                {
                    const double value = command.positions_rad[a][j];
                    if (!std::isfinite(value))
                        return false;
                    stream << ' ' << value;
                }
            stream << '\n';
        }
        else
            return false;
        line = stream.str();
        if (line.size() > kMaxLineBytes)
        {
            line.clear();
            return false;
        }
        return true;
    }

    bool parse_command(const std::string &line, Command &command)
    {
        command = Command();
        std::vector<std::string> t;
        if (!tokenize(line, t) || t.size() < 2 || !valid_id(t[1]))
            return false;
        Command parsed;
        parsed.session_id = t[1];
        if (t[0] == "BEGIN")
        {
            if (t.size() != 2)
                return false;
            parsed.kind = CommandKind::BEGIN;
        }
        else if (t[0] == "CANCEL")
        {
            if (t.size() != 3 || t[2] != "1")
                return false;
            parsed.kind = CommandKind::CANCEL;
            parsed.sequence = 1;
        }
        else if (t[0] == "END")
        {
            if (t.size() != 3 || !parse_sequence(t[2], parsed.sequence))
                return false;
            parsed.kind = CommandKind::END;
        }
        else if (t[0] == "GRIPPER")
        {
            if (t.size() != 5 || !parse_sequence(t[2], parsed.sequence) || (t[3] != "A" && t[3] != "B"))
                return false;
            unsigned long long value = 0;
            if (t[4] != "0" && !parse_sequence(t[4], value))
                return false;
            if (value > 1000)
                return false;
            parsed.kind = CommandKind::GRIPPER;
            parsed.gripper_arm = t[3] == "A" ? 0 : 1;
            parsed.gripper_position = static_cast<unsigned short>(value);
        }
        else if (t[0] == "TARGET")
        {
            if (t.size() != 17 || !parse_sequence(t[2], parsed.sequence))
                return false;
            parsed.kind = CommandKind::TARGET;
            for (int a = 0; a < 2; ++a)
                for (int j = 0; j < 7; ++j)
                    if (!parse_number(t[3 + a * 7 + j], parsed.positions_rad[a][j]))
                        return false;
        }
        else
            return false;
        command = parsed;
        return true;
    }

    bool serialize_result(const Result &result, std::string &line)
    {
        line.clear();
        const char *name = status_name(result.status);
        if (!valid_id(result.session_id) || !name || (!result.reason.empty() && !valid_id(result.reason)))
            return false;
        std::ostringstream stream;
        stream.imbue(std::locale::classic());
        stream << "RESULT " << result.session_id << ' ' << result.sequence << ' ' << name;
        if (!result.reason.empty())
            stream << ' ' << result.reason;
        stream << '\n';
        line = stream.str();
        if (line.size() > kMaxLineBytes)
        {
            line.clear();
            return false;
        }
        return true;
    }

    bool parse_result(const std::string &line, Result &result)
    {
        result.session_id.clear();
        result.sequence = 0;
        result.reason.clear();
        std::vector<std::string> t;
        if (!tokenize(line, t) || (t.size() != 4 && t.size() != 5) || t[0] != "RESULT" || !valid_id(t[1]) || (t.size() == 5 && !valid_id(t[4])))
            return false;
        Result parsed;
        parsed.session_id = t[1];
        if (!(t[2] == "0" ? (parsed.sequence = 0, true) : parse_sequence(t[2], parsed.sequence)) ||
            !parse_status(t[3], parsed.status))
            return false;
        if (t.size() == 5)
            parsed.reason = t[4];
        result = parsed;
        return true;
    }

} // namespace control_protocol
