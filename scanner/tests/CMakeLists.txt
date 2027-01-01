include(GoogleTest)
file(GLOB_RECURSE test_srcs CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
add_executable(scanner_tests ${test_srcs})
target_include_directories(scanner_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(scanner_tests PRIVATE scanner_core GTest::gtest GTest::gmock GTest::gtest_main)
target_compile_definitions(scanner_tests PRIVATE SCANNER_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/data")
gtest_discover_tests(scanner_tests DISCOVERY_MODE PRE_TEST)

# The update tools (shell): needs openssl, dpkg-deb, apt-get (the Debian build container has them).
find_program(DPKG_DEB dpkg-deb)
find_program(OPENSSL_BIN openssl)
if(DPKG_DEB AND OPENSSL_BIN)
  add_test(NAME ScannerUpdate.Script COMMAND sh ${CMAKE_CURRENT_SOURCE_DIR}/update/test_scanner_update.sh ${PROJECT_SOURCE_DIR}/tools)
endif()

# CAD (src/cad): known parts there and back.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME Cad.KnownPartsComeBack COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/cad/cad_check.py ${PROJECT_SOURCE_DIR}/src/cad/scanner-cad $<TARGET_FILE:scanner-solid>)
