cmake_minimum_required(VERSION 3.21)
project(QuirewiseJpeg VERSION 0.9.0 LANGUAGES C)

# Quirewise JPEG: a standalone baseline JPEG decoder with no dependencies.
# Standalone format package so the format can evolve, be tested and be
# shipped on its own.

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
include(CTest)

option(QUIREWISE_JPEG_BUILD_SHARED "Build as a shared library" OFF)
option(QUIREWISE_JPEG_BUILD_TOOL "Build the jpegdecode command line tool" ON)

if(QUIREWISE_JPEG_BUILD_SHARED)
    set(QW_LIBRARY_TYPE SHARED)
else()
    set(QW_LIBRARY_TYPE STATIC)
endif()

if(NOT TARGET Quirewise::Types)
    if(QUIREWISE_TYPES_SOURCE_DIR)
        add_subdirectory("${QUIREWISE_TYPES_SOURCE_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/quirewise-types")
    else()
        find_package(QuirewiseTypes CONFIG REQUIRED)
    endif()
endif()

add_library(quirewise_jpeg ${QW_LIBRARY_TYPE}
    src/jpeg_decode_image.c
    src/jpeg_decode_rgb8.c
    src/jpeg_parse.c
    src/jpeg_encode.c
    src/jpeg_stream.c)
add_library(Quirewise::Jpeg ALIAS quirewise_jpeg)
set_target_properties(quirewise_jpeg PROPERTIES
    EXPORT_NAME Jpeg
    OUTPUT_NAME quirewise_jpeg
    POSITION_INDEPENDENT_CODE ON
    C_STANDARD 11
    C_STANDARD_REQUIRED ON)
target_link_libraries(quirewise_jpeg PUBLIC Quirewise::Types)
if(UNIX)
    # baseline encoder uses libm for the DCT constants
    target_link_libraries(quirewise_jpeg PUBLIC m)
endif()
target_compile_features(quirewise_jpeg PUBLIC c_std_11)
target_include_directories(quirewise_jpeg
    PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
    PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/src")
if(MSVC)
    target_compile_options(quirewise_jpeg PRIVATE /W4)
else()
    target_compile_options(quirewise_jpeg PRIVATE -Wall -Wextra -Wpedantic
        -Wshadow -Wstrict-prototypes -Wmissing-prototypes)
endif()

if(QUIREWISE_JPEG_BUILD_TOOL)
    add_executable(jpegdecode tools/jpegtool.c)
    target_compile_features(jpegdecode PRIVATE c_std_11)
    target_link_libraries(jpegdecode PRIVATE Quirewise::Jpeg)
    if(MSVC)
        target_compile_options(jpegdecode PRIVATE /W4)
    else()
        target_compile_options(jpegdecode PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    install(TARGETS jpegdecode RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

    # Speed and memory comparison for the reduced-scale decode; not a ctest
    # because wall-clock thresholds are machine dependent.
    add_executable(jpegbench tools/jpegbench.c)
    target_compile_features(jpegbench PRIVATE c_std_11)
    target_link_libraries(jpegbench PRIVATE Quirewise::Jpeg)
    if(WIN32)
        target_link_libraries(jpegbench PRIVATE psapi)
    endif()
    if(MSVC)
        target_compile_options(jpegbench PRIVATE /W4)
    else()
        target_compile_options(jpegbench PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    install(TARGETS jpegbench RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

    add_executable(jpegstream tools/jpegstream.c)
    target_compile_features(jpegstream PRIVATE c_std_11)
    target_link_libraries(jpegstream PRIVATE Quirewise::Jpeg)
    if(MSVC)
        target_compile_options(jpegstream PRIVATE /W4)
    else()
        target_compile_options(jpegstream PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()

install(TARGETS quirewise_jpeg EXPORT QuirewiseJpegTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT QuirewiseJpegTargets
    NAMESPACE Quirewise::
    FILE QuirewiseJpegTargets.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/QuirewiseJpeg)

configure_package_config_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/QuirewiseJpegConfig.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/QuirewiseJpegConfig.cmake"
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/QuirewiseJpeg)
write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/QuirewiseJpegConfigVersion.cmake"
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion)
install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/QuirewiseJpegConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/QuirewiseJpegConfigVersion.cmake"
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/QuirewiseJpeg)

if(BUILD_TESTING)
    function(qw_jpeg_test name source)
        add_executable(${name} ${source} ${ARGN})
        target_compile_features(${name} PRIVATE c_std_11)
        target_link_libraries(${name} PRIVATE Quirewise::Jpeg)
        add_test(NAME ${name} COMMAND ${name})
        set_tests_properties(${name} PROPERTIES
            ENVIRONMENT "QW_JPEG_DATA_DIR=${CMAKE_CURRENT_SOURCE_DIR}/tests/data/jpeg")
    endfunction()

    qw_jpeg_test(quirewise_jpeg_test tests/jpeg_test.c)
    qw_jpeg_test(quirewise_jpeg_encode_test tests/jpeg_encode_test.c)
    qw_jpeg_test(quirewise_jpeg_fuzz_smoke tests/jpeg_fuzz_smoke.c)
    # Reduced-scale decode: fixtures are generated by a test-only writer so no
    # sampling/restart/progressive/CMYK blobs need to be committed.
    qw_jpeg_test(quirewise_jpeg_scaled_test tests/jpeg_scaled_test.c
        tests/jpeg_fixture.c)
    qw_jpeg_test(quirewise_jpeg_stream_test tests/jpeg_stream_test.c
        tests/jpeg_fixture.c)

    if(TARGET jpegdecode)
        find_package(Python3 COMPONENTS Interpreter QUIET)
        if(Python3_Interpreter_FOUND)
            add_test(NAME quirewise_jpeg_tool
                COMMAND "${Python3_EXECUTABLE}"
                        "${CMAKE_CURRENT_SOURCE_DIR}/tests/jpeg_tool_test.py"
                        "$<TARGET_FILE:jpegdecode>"
                        "${CMAKE_CURRENT_SOURCE_DIR}/tests/data/jpeg")
        else()
            message(STATUS "Python3 not found; quirewise_jpeg_tool is skipped")
        endif()
    endif()
endif()
