#include "MotorCommandParser.h"
#include "TestAssertions.h"

int main()
{
    using network::MotorCommandParseError;
    using network::MotorCommandType;

    const auto stop = network::parse_motor_command("STOP");
    expect(static_cast<bool>(stop), "STOP command is accepted");
    expect(stop.command.type == MotorCommandType::Stop, "STOP command type");
    expect(network::parse_motor_command("STOP \t").error ==
               MotorCommandParseError::InvalidSyntax,
           "STOP rejects trailing whitespace");
    expect(network::parse_motor_command("STOP now").error ==
               MotorCommandParseError::InvalidSyntax,
           "STOP rejects extra tokens");
    expect(network::parse_motor_command(" MOVE 100 FORWARD").error ==
               MotorCommandParseError::InvalidSyntax,
           "commands reject leading whitespace");

    const auto move_forward = network::parse_motor_command("MOVE 0 FORWARD");
    expect(static_cast<bool>(move_forward), "minimum speed is accepted");
    expect(move_forward.command.type == MotorCommandType::Move,
           "MOVE command type");
    expect(move_forward.command.speed == 0, "minimum speed value");
    expect(move_forward.command.forward, "forward direction");

    const auto move_reverse = network::parse_motor_command("MOVE +255 REVERSE \t");
    expect(static_cast<bool>(move_reverse), "maximum speed and plus sign are accepted");
    expect(move_reverse.command.speed == 255, "maximum speed value");
    expect(!move_reverse.command.forward, "reverse direction");
    expect(network::parse_motor_command("MOVE 256 FORWARD").error ==
               MotorCommandParseError::SpeedOutOfRange,
           "speed above maximum is rejected");
    expect(network::parse_motor_command("MOVE -1 REVERSE").error ==
               MotorCommandParseError::SpeedOutOfRange,
           "negative speed is rejected");
    expect(network::parse_motor_command("MOVE 100 SIDEWAYS").error ==
               MotorCommandParseError::InvalidDirection,
           "unknown movement direction is rejected");
    expect(network::parse_motor_command("MOVE 100 FORWARD extra").error ==
               MotorCommandParseError::InvalidSyntax,
           "MOVE rejects trailing data");
    expect(network::parse_motor_command("MOVE 100").error ==
               MotorCommandParseError::InvalidSyntax,
           "MOVE requires a direction");

    const auto rotate_min = network::parse_motor_command("ROTATE -360");
    const auto rotate_max = network::parse_motor_command("ROTATE +360");
    expect(static_cast<bool>(rotate_min), "minimum rotation is accepted");
    expect(static_cast<bool>(rotate_max), "maximum rotation is accepted");
    expect(rotate_min.command.degrees == -360, "minimum rotation value");
    expect(rotate_max.command.degrees == 360, "maximum rotation value");
    expect(network::parse_motor_command("ROTATE 361").error ==
               MotorCommandParseError::RotationOutOfRange,
           "rotation above maximum is rejected");
    expect(network::parse_motor_command("ROTATE -361").error ==
               MotorCommandParseError::RotationOutOfRange,
           "rotation below minimum is rejected");
    expect(network::parse_motor_command("ROTATE 90 trailing").error ==
               MotorCommandParseError::InvalidSyntax,
           "ROTATE rejects trailing data");
    expect(network::parse_motor_command("ROTATE 999 trailing").error ==
               MotorCommandParseError::RotationOutOfRange,
           "rotation range error takes precedence over trailing data");
    expect(network::parse_motor_command("MOVE 999").error ==
               MotorCommandParseError::InvalidSyntax,
           "incomplete MOVE is syntax error before range validation");

    expect(network::parse_motor_command("").error ==
               MotorCommandParseError::InvalidSyntax,
           "empty command is rejected");
    expect(network::parse_motor_command("MOVE nope FORWARD").error ==
               MotorCommandParseError::InvalidSyntax,
           "non-numeric speed is rejected");
    expect(network::parse_motor_command("ROTATE 99999999999999999999").error ==
               MotorCommandParseError::RotationOutOfRange,
           "oversized rotation is reported as a range error");
    expect(network::parse_motor_command("MOVE 99999999999999999999 FORWARD").error ==
               MotorCommandParseError::SpeedOutOfRange,
           "oversized speed is reported as a range error");
    expect(network::parse_motor_command("ROTATE 99999999999999999999x").error ==
               MotorCommandParseError::InvalidSyntax,
           "malformed oversized integer is rejected as syntax");
}
