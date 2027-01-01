set(SCANNER_SRC ${CMAKE_CURRENT_SOURCE_DIR})
set(SCANNER_CORE_SOURCES)
foreach(mod common laser geometry profile calib stereo storage capture io web turntable)
  file(GLOB mod_srcs CONFIGURE_DEPENDS ${SCANNER_SRC}/${mod}/*.cpp)
  list(APPEND SCANNER_CORE_SOURCES ${mod_srcs})
endforeach()

# camera: everything except libcamera_*.cpp, which is opt-in
file(GLOB cam_srcs CONFIGURE_DEPENDS ${SCANNER_SRC}/camera/*.cpp)
file(GLOB cam_libcamera CONFIGURE_DEPENDS ${SCANNER_SRC}/camera/libcamera_*.cpp)
if(cam_libcamera)
  list(REMOVE_ITEM cam_srcs ${cam_libcamera})
endif()
list(APPEND SCANNER_CORE_SOURCES ${cam_srcs})
if(SCANNER_WITH_LIBCAMERA)
  list(APPEND SCANNER_CORE_SOURCES ${cam_libcamera})
endif()

# io: gpiod_*.cpp only with libgpiod
if(NOT SCANNER_WITH_GPIOD)
  list(FILTER SCANNER_CORE_SOURCES EXCLUDE REGEX ".*/io/gpiod_[^/]*\\.cpp$")
endif()

# the laser search runs over every pixel of every frame: -O3 turns its loops into vector (NEON) code, -O2 mostly does not
set_source_files_properties(${SCANNER_SRC}/laser/peaks.cpp PROPERTIES COMPILE_OPTIONS -O3)

# From points to a mesh: a library of its own that links nothing, so that no camera, file or web code can get in.
file(GLOB mesh_srcs CONFIGURE_DEPENDS ${SCANNER_SRC}/mesh/*.cpp)
add_library(mesh_core STATIC ${mesh_srcs})
target_include_directories(mesh_core PUBLIC ${SCANNER_SRC})
target_compile_options(mesh_core PRIVATE -O3)
target_include_directories(mesh_core SYSTEM PRIVATE ${CMAKE_SOURCE_DIR}/third_party/poisson)
# warnings inside the library's headers, which are kept as they came
set_source_files_properties(${SCANNER_SRC}/mesh/poisson.cpp PROPERTIES COMPILE_OPTIONS "-Wno-maybe-uninitialized;-Wno-stringop-overflow")
find_package(Threads REQUIRED)
target_link_libraries(mesh_core PUBLIC Threads::Threads)

add_library(scanner_core STATIC ${SCANNER_CORE_SOURCES})
target_include_directories(scanner_core PUBLIC ${SCANNER_SRC} ${CMAKE_BINARY_DIR}/generated)
target_link_libraries(scanner_core PUBLIC mesh_core ${OpenCV_LIBS} nlohmann_json::nlohmann_json PkgConfig::HTTPLIB)
target_include_directories(scanner_core PUBLIC ${OpenCV_INCLUDE_DIRS})
if(SCANNER_WITH_LIBCAMERA)
  target_link_libraries(scanner_core PUBLIC PkgConfig::LIBCAMERA)
  target_compile_definitions(scanner_core PUBLIC SCANNER_WITH_LIBCAMERA=1)
endif()
if(SCANNER_WITH_GPIOD)
  target_link_libraries(scanner_core PUBLIC PkgConfig::LIBGPIOD)
  target_compile_definitions(scanner_core PUBLIC SCANNER_WITH_GPIOD=1)
endif()

file(GLOB cli_srcs CONFIGURE_DEPENDS ${SCANNER_SRC}/cli/*.cpp)
add_executable(scanner ${cli_srcs})
target_link_libraries(scanner PRIVATE scanner_core CLI11::CLI11)

# From a mesh to CAD: a program of its own with the CAD library (OpenCASCADE 7.8, Debian), run by src/cad/scanner-cad.
find_path(OCCT_INCLUDE STEPControl_Writer.hxx PATH_SUFFIXES opencascade REQUIRED)
add_executable(scanner-solid ${SCANNER_SRC}/cad/solid.cpp)
target_include_directories(scanner-solid SYSTEM PRIVATE ${OCCT_INCLUDE})
target_link_libraries(scanner-solid PRIVATE nlohmann_json::nlohmann_json
  TKDESTEP TKXSBase TKOffset TKBool TKBO TKPrim TKMesh TKShHealing TKTopAlgo TKGeomAlgo TKBRep TKGeomBase TKG3d TKG2d TKMath TKernel)
# RPATH, not RUNPATH: it also holds for the libraries that these libraries need
set_target_properties(scanner-solid PROPERTIES INSTALL_RPATH /usr/lib/scanner/cad-libs)
target_link_options(scanner-solid PRIVATE -Wl,--disable-new-dtags)
