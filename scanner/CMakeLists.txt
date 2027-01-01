cmake_minimum_required(VERSION 3.22)
project(scanner VERSION 1.1.23 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
add_compile_options(-Wall -Wextra -Werror=return-type)

option(SCANNER_WITH_LIBCAMERA "Build the libcamera camera backend" ON)
option(SCANNER_WITH_GPIOD "Build the libgpiod output pin backend" ON)

find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d objdetect)
find_package(nlohmann_json REQUIRED)
find_package(CLI11 REQUIRED)
find_package(GTest REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(HTTPLIB REQUIRED IMPORTED_TARGET cpp-httplib)   # Debian libcpp-httplib-dev (shared library)
if(SCANNER_WITH_LIBCAMERA)
  pkg_check_modules(LIBCAMERA REQUIRED IMPORTED_TARGET libcamera)
endif()
if(SCANNER_WITH_GPIOD)
  pkg_check_modules(LIBGPIOD REQUIRED IMPORTED_TARGET libgpiod)
endif()

configure_file(src/common/version.hpp.in ${CMAKE_BINARY_DIR}/generated/common/version.hpp @ONLY)

enable_testing()
add_subdirectory(src)
add_subdirectory(tests)

install(TARGETS scanner RUNTIME DESTINATION /usr/bin)
# The CAD library comes along in the package: an update may not need packages that the scanner does not have (tools/scanner-update).
set(CAD_LIBS /usr/lib/scanner/cad-libs)
install(TARGETS scanner-solid RUNTIME_DEPENDENCIES PRE_INCLUDE_REGEXES "libTK" "libfreeimage" "libjxrglue" "libjpegxr" "libraw" PRE_EXCLUDE_REGEXES ".*"
        RUNTIME DESTINATION /usr/lib/scanner LIBRARY DESTINATION ${CAD_LIBS})
install(FILES /usr/share/doc/libocct-foundation-7.8/copyright DESTINATION /usr/share/doc/scanner RENAME LICENSE.OpenCASCADE)
install(FILES /usr/share/doc/libfreeimage3/copyright DESTINATION /usr/share/doc/scanner RENAME LICENSE.FreeImage)
install(FILES /usr/share/doc/libraw23t64/copyright DESTINATION /usr/share/doc/scanner RENAME LICENSE.LibRaw)
install(FILES /usr/share/doc/libjxr0t64/copyright DESTINATION /usr/share/doc/scanner RENAME LICENSE.jxrlib)
install(FILES config/scanner.json DESTINATION /etc/scanner)
install(PROGRAMS tools/hw_check.sh tools/scanner-update src/cad/scanner-cad DESTINATION /usr/lib/scanner)
install(FILES third_party/poisson/LICENSE DESTINATION /usr/share/doc/scanner RENAME LICENSE.PoissonRecon)
install(FILES pico/main.py DESTINATION /usr/share/scanner/pico)
install(FILES config/update-key.pem DESTINATION /usr/share/scanner)
install(FILES config/scanner-sudoers DESTINATION /etc/sudoers.d RENAME scanner PERMISSIONS OWNER_READ GROUP_READ)
install(FILES config/99-scanner-pwm.rules config/99-scanner-motor.rules DESTINATION /etc/udev/rules.d)
install(FILES config/scanner-tmpfiles.conf DESTINATION /usr/lib/tmpfiles.d RENAME scanner.conf)

install(DIRECTORY web/ DESTINATION /usr/share/scanner/web
        PATTERN "dev" EXCLUDE PATTERN "README.md" EXCLUDE)
install(FILES config/scanner-web.service DESTINATION /usr/lib/systemd/system)

set(CPACK_GENERATOR DEB)
set(CPACK_PACKAGE_NAME scanner)
set(CPACK_PACKAGE_VERSION ${PROJECT_VERSION})
set(CPACK_PACKAGE_CONTACT "scanner maintainers <root@localhost>")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "Raspberry Pi 5 stereo laser 3D scanner control program")
set(CPACK_DEBIAN_PACKAGE_ARCHITECTURE arm64)
set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS ON)
set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS_PRIVATE_DIRS ${CAD_LIBS})
# Shlibdeps adds the library deps (incl. libcpp-httplib0.18); libjs-three is
# not linked but is served by the web UI at /three; openssl verifies update files; scanner-cad is Python.
set(CPACK_DEBIAN_PACKAGE_DEPENDS "libjs-three, openssl, python3-numpy, python3-scipy")
set(CPACK_DEBIAN_FILE_NAME DEB-DEFAULT)
set(CPACK_DEBIAN_COMPRESSION_TYPE xz)   # with the CAD library gzip comes close to the size limit of an update (64 MB)
set(CPACK_DEBIAN_PACKAGE_CONTROL_EXTRA "")
# /etc files are conffiles automatically; listed explicitly for clarity.
file(WRITE ${CMAKE_BINARY_DIR}/conffiles "/etc/scanner/scanner.json\n/etc/udev/rules.d/99-scanner-pwm.rules\n/etc/udev/rules.d/99-scanner-motor.rules\n/etc/sudoers.d/scanner\n")
configure_file(config/postinst ${CMAKE_BINARY_DIR}/postinst COPYONLY)
configure_file(config/prerm ${CMAKE_BINARY_DIR}/prerm COPYONLY)
set(CPACK_DEBIAN_PACKAGE_CONTROL_EXTRA ${CMAKE_BINARY_DIR}/conffiles ${CMAKE_BINARY_DIR}/postinst ${CMAKE_BINARY_DIR}/prerm)
include(CPack)
