#include "MotorCommandParser.h"

#include <charconv>
#include <cctype>
#include <limits>
#include <system_error>

namespace network {

namespace {
class TokenReader {
public:
    explicit TokenReader(std::string_view input)
        : input_(input),
          position_(0)
    {
    }

    bool next(std::string_view &token)
    {
        skip_whitespace();
        if (position_ == input_.size()) {
            return false;
        }

        const size_t start = position_;
        while (position_ < input_.size() &&
               !std::isspace(static_cast<unsigned char>(input_[position_]))) {
            ++position_;
        }
        token = input_.substr(start, position_ - start);
        return true;
    }

    bool at_end()
    {
        skip_whitespace();
        return position_ == input_.size();
    }

private:
    void skip_whitespace()
    {
        while (position_ < input_.size() &&
               std::isspace(static_cast<unsigned char>(input_[position_]))) {
            ++position_;
        }
    }

    std::string_view input_;
    size_t position_;
};

bool parse_integer(std::string_view token, int64_t &value, bool &out_of_range)
{
    out_of_range = false;
    if (token.empty()) {
        return false;
    }

    if (token.front() == '+') {
        token.remove_prefix(1);
        if (token.empty()) {
            return false;
        }
    }

    const char *begin = token.data();
    const char *end = begin + token.size();
    const auto result = std::from_chars(begin, end, value);
    if (result.ptr != end) {
        return false;
    }
    if (result.ec == std::errc::result_out_of_range) {
        out_of_range = true;
        value = token.front() == '-'
                    ? std::numeric_limits<int64_t>::min()
                    : std::numeric_limits<int64_t>::max();
        return true;
    }
    return result.ec == std::errc{};
}

MotorCommandParseResult make_error(MotorCommandParseError error,
                                   int64_t requested_value = 0)
{
    MotorCommandParseResult result{};
    result.error = error;
    result.requested_value = requested_value;
    return result;
}
}

MotorCommandParseResult parse_motor_command(std::string_view input)
{
    if (!input.empty() &&
        std::isspace(static_cast<unsigned char>(input.front()))) {
        return make_error(MotorCommandParseError::InvalidSyntax);
    }

    TokenReader tokens(input);
    std::string_view command;
    if (!tokens.next(command)) {
        return make_error(MotorCommandParseError::InvalidSyntax);
    }

    if (command == "STOP") {
        if (input != "STOP") {
            return make_error(MotorCommandParseError::InvalidSyntax);
        }
        MotorCommandParseResult result{};
        result.command.type = MotorCommandType::Stop;
        result.error = MotorCommandParseError::None;
        return result;
    }

    std::string_view value_token;
    int64_t value = 0;
    bool value_out_of_range = false;
    if (!tokens.next(value_token) ||
        !parse_integer(value_token, value, value_out_of_range)) {
        return make_error(MotorCommandParseError::InvalidSyntax);
    }

    if (command == "MOVE") {
        std::string_view direction;
        if (!tokens.next(direction)) {
            return make_error(MotorCommandParseError::InvalidSyntax);
        }
        if (value_out_of_range || value < 0 || value > 255) {
            return make_error(MotorCommandParseError::SpeedOutOfRange, value);
        }
        if (direction != "FORWARD" && direction != "REVERSE") {
            return make_error(MotorCommandParseError::InvalidDirection);
        }
        if (!tokens.at_end()) {
            return make_error(MotorCommandParseError::InvalidSyntax);
        }

        MotorCommandParseResult result{};
        result.command.type = MotorCommandType::Move;
        result.command.speed = static_cast<uint8_t>(value);
        result.command.forward = direction == "FORWARD";
        result.error = MotorCommandParseError::None;
        return result;
    }

    if (command == "ROTATE") {
        if (value_out_of_range || value < -360 || value > 360) {
            return make_error(MotorCommandParseError::RotationOutOfRange, value);
        }
        if (!tokens.at_end()) {
            return make_error(MotorCommandParseError::InvalidSyntax);
        }

        MotorCommandParseResult result{};
        result.command.type = MotorCommandType::Rotate;
        result.command.degrees = static_cast<int16_t>(value);
        result.error = MotorCommandParseError::None;
        return result;
    }

    return make_error(MotorCommandParseError::InvalidSyntax);
}

}
