#pragma once

#include <cmath>
#include <cstdlib>
#include <iostream>

inline void expect(bool condition, const char *description)
{
    if (!condition) {
        std::cerr << "Failed: " << description << '\n';
        std::exit(EXIT_FAILURE);
    }
}

inline void expect_near(float actual, float expected, float tolerance,
                        const char *description)
{
    expect(std::fabs(actual - expected) <= tolerance, description);
}
