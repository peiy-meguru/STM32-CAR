#pragma once
#include <cstdio>
#include <cstdlib>
#define CHECK(expr)                                                                                \
    do {                                                                                           \
        if (!(expr)) {                                                                             \
            std::fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expr);                        \
            std::abort();                                                                          \
        }                                                                                          \
    } while (false)
