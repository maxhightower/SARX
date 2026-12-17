#pragma once
// Minimal shared check helpers for the SARX-2..4 gate tests.
#include <cstdio>
#include <iostream>
#include <string>

namespace sarx_test {
inline int failures = 0;
inline int checks = 0;
inline void check(bool condition, const std::string& message) {
    ++checks;
    if (!condition) {
        ++failures;
        std::cerr << "FAIL: " << message << '\n';
    }
}
inline int finish(const char* name) {
    if (failures != 0) {
        std::cerr << name << ": " << failures << " of " << checks << " checks FAILED\n";
        return 1;
    }
    std::cout << name << ": all " << checks << " checks passed\n";
    return 0;
}
inline std::string root() { return SARX_SOURCE_DIR; }
} // namespace sarx_test
