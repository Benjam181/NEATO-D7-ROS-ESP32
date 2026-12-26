#include "PID.h"
#include "TestAssertions.h"

int main()
{
    motor::PID proportional(1.0f, 0.0f, 0.0f, 0.01f, 0.0f, 255.0f);
    expect(proportional.compute(100, 40) == 60, "PID proportional output");
    expect(proportional.compute(10, 40) == 0, "PID lower output saturation");
    expect(proportional.compute(255, 0) == 255, "PID upper output saturation");

    motor::PID integral(0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 255.0f);
    expect(integral.compute(10, 0) == 10, "PID integral contribution");
    integral.reset();
    expect(integral.compute(0, 0) == 0, "PID reset clears integral state");

    motor::PID balance(0.5f, 0.0f, 0.0f, 0.01f, -10.0f, 10.0f);
    expect(balance.compute_signed_error(8.0f) == 4.0f,
           "signed PID preserves a positive correction");
    expect(balance.compute_signed_error(-8.0f) == -4.0f,
           "signed PID preserves a negative correction");
    expect(balance.compute_signed_error(100.0f) == 10.0f,
           "signed PID clamps the positive correction");
    expect(balance.compute_signed_error(-100.0f) == -10.0f,
           "signed PID clamps the negative correction");

    expect(proportional.low_pass_filter(100, 0, 0.5f) == 50,
           "low-pass filter blends input");
    expect(proportional.low_pass_filter(100, 40, -1.0f) == 40,
           "low-pass filter clamps alpha below zero");
    expect(proportional.low_pass_filter(100, 40, 2.0f) == 100,
           "low-pass filter clamps alpha above one");
}
