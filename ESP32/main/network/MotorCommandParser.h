#pragma once

#include <cstdint>
#include <string_view>

namespace network {

enum class MotorCommandType {
    Stop,
    Move,
    Rotate,
};

enum class MotorCommandParseError {
    None,
    InvalidSyntax,
    SpeedOutOfRange,
    InvalidDirection,
    RotationOutOfRange,
};

struct MotorCommand {
    MotorCommandType type = MotorCommandType::Stop;
    uint8_t speed = 0;
    bool forward = true;
    int16_t degrees = 0;
};

struct MotorCommandParseResult {
    MotorCommand command{};
    MotorCommandParseError error = MotorCommandParseError::InvalidSyntax;
    int64_t requested_value = 0;

    explicit operator bool() const
    {
        return error == MotorCommandParseError::None;
    }
};

MotorCommandParseResult parse_motor_command(std::string_view input);

}
