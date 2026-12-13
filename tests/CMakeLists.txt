include(GoogleTest)

add_executable(quad_tests
  test_smoke.cpp
  test_math.cpp
)
target_link_libraries(quad_tests PRIVATE GTest::gtest_main quad_core)

gtest_discover_tests(quad_tests)