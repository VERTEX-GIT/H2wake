// Minimal test harness (no external dependency).
//   TEST(name) { CHECK(cond); CHECK_EQ(a, b); CHECK_NEAR(a, b, eps); }
#pragma once

#include <cmath>
#include <cstdio>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

namespace check {

struct Case {
    const char* name;
    std::function<void()> fn;
};

inline std::vector<Case>& registry() {
    static std::vector<Case> cases;
    return cases;
}

inline int& failures() {
    static int count = 0;
    return count;
}

struct Register {
    Register(const char* name, std::function<void()> fn) { registry().push_back({name, std::move(fn)}); }
};

inline void fail(const char* file, int line, const std::string& what) {
    ++failures();
    std::fprintf(stderr, "  FAIL %s:%d: %s\n", file, line, what.c_str());
}

template <class A, class B>
std::string show(const A& a, const B& b) {
    std::ostringstream s;
    s << a << " vs " << b;
    return s.str();
}

}  // namespace check

#define CHECK_CONCAT2(a, b) a##b
#define CHECK_CONCAT(a, b) CHECK_CONCAT2(a, b)
#define TEST(name)                                                                  \
    static void name();                                                             \
    static check::Register CHECK_CONCAT(reg_, name)(#name, name);                   \
    static void name()
#define CHECK(cond) \
    do { if (!(cond)) check::fail(__FILE__, __LINE__, #cond); } while (0)
#define CHECK_EQ(a, b)                                                               \
    do { auto _a = (a); auto _b = (b);                                               \
         if (!(_a == _b)) check::fail(__FILE__, __LINE__, #a " == " #b " (" + check::show(_a, _b) + ")"); \
    } while (0)
#define CHECK_NEAR(a, b, eps)                                                        \
    do { double _a = (a), _b = (b);                                                  \
         if (!(std::fabs(_a - _b) <= (eps))) check::fail(__FILE__, __LINE__, #a " ~= " #b " (" + check::show(_a, _b) + ")"); \
    } while (0)
