add_executable(TrmnlCoverCodecTest
  TrmnlCoverCodecTest.cpp
  ${REPO_ROOT}/src/network/TrmnlCoverCodec.cpp
)
target_include_directories(TrmnlCoverCodecTest PRIVATE
  ${REPO_ROOT}/src/network
)
target_link_libraries(TrmnlCoverCodecTest PRIVATE crosspoint_test_common GTest::gtest_main)
gtest_discover_tests(TrmnlCoverCodecTest)
