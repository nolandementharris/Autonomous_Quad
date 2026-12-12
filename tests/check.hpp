#pragma once
#include <cmath>
#include <cstdio>
#include <cstdlib>

#define CHECK(cond)                                                      \
  do {                                                                   \
    if (!(cond)) {                                                       \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);        \
      std::exit(1);                                                      \
    }                                                                    \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                            \
  do {                                                                   \
    double a_ = (a), b_ = (b);                                           \
    if (std::fabs(a_ - b_) > (tol)) {                                    \
      std::printf("FAIL %s:%d  %s = %g, %s = %g (tol %g)\n", __FILE__,   \
                  __LINE__, #a, a_, #b, b_, static_cast<double>(tol));   \
      std::exit(1);                                                      \
    }                                                                    \
  } while (0)