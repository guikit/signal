cmake_minimum_required(VERSION 3.21)
project(guikit_signal VERSION 1.0.0 LANGUAGES CXX)

if (PROJECT_IS_TOP_LEVEL)
    set(CMAKE_CXX_STANDARD 20)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

option(GUIKIT_SIGNAL_BUILD_TESTS "Build GuiKit Signal unit tests" ${PROJECT_IS_TOP_LEVEL})
option(GUIKIT_SIGNAL_INSTALL "Enable CMake install targets for guikit_signal" ${PROJECT_IS_TOP_LEVEL})
option(GUIKIT_SIGNAL_WITH_HIGHWAY "Enable Google Highway multi-target SIMD in guikit_signal" ON)

if (GUIKIT_SIGNAL_BUILD_TESTS)
    enable_testing()
endif()

if (NOT TARGET guikit::core)
    if (EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/guikit/CMakeLists.txt")
        add_subdirectory(third_party/guikit EXCLUDE_FROM_ALL)
    else()
        find_package(guikit REQUIRED)
    endif()
endif()

set(GUIKIT_SIGNAL_SOURCES
    src/guikit/signal/signal_view.cpp
    src/guikit/signal/sonar_view.cpp
    src/guikit/signal/waterfall_view.cpp
)
set(_SIGNAL_USE_HWY OFF)
if (GUIKIT_SIGNAL_WITH_HIGHWAY AND TARGET hwy)
    set(_SIGNAL_USE_HWY ON)
elseif (GUIKIT_SIGNAL_WITH_HIGHWAY AND NOT KEEL_FREESTANDING AND NOT CMAKE_SYSTEM_NAME STREQUAL "Generic")
    find_package(hwy QUIET CONFIG)
    set(_hwy_imported_usable ON)
    if (MSVC AND TARGET hwy::hwy)
        get_target_property(_hwy_cfgs hwy::hwy IMPORTED_CONFIGURATIONS)
        if ((CMAKE_CONFIGURATION_TYPES OR CMAKE_BUILD_TYPE STREQUAL "Debug") AND NOT "DEBUG" IN_LIST _hwy_cfgs)
            set(_hwy_imported_usable OFF)
        endif()
    endif()
    if (TARGET hwy::hwy AND _hwy_imported_usable AND NOT TARGET hwy)
        add_library(hwy ALIAS hwy::hwy)
    endif()
    if (TARGET hwy)
        set(_SIGNAL_USE_HWY ON)
    endif()
endif()
if (_SIGNAL_USE_HWY)
    list(APPEND GUIKIT_SIGNAL_SOURCES src/guikit/signal/signal_highway.cpp)
endif()

add_library(guikit_signal STATIC ${GUIKIT_SIGNAL_SOURCES})
add_library(guikit::signal ALIAS guikit_signal)
set_target_properties(guikit_signal PROPERTIES EXPORT_NAME signal)

target_compile_features(guikit_signal PUBLIC cxx_std_20)
target_include_directories(guikit_signal
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
)
target_link_libraries(guikit_signal PUBLIC guikit::core)
if (_SIGNAL_USE_HWY)
    target_link_libraries(guikit_signal PRIVATE hwy)
    target_compile_definitions(guikit_signal PRIVATE GUIKIT_SIGNAL_WITH_HIGHWAY=1)
    if (MSVC AND NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        set_source_files_properties(src/guikit/signal/signal_highway.cpp PROPERTIES COMPILE_OPTIONS "/wd4127;/bigobj")
    endif()
endif()

if (COMMAND guikit_enforce_guidelines)
    guikit_enforce_guidelines(guikit_signal
        HEADERS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/include"
        ALLOWED_ANGLE_PREFIXES "hwy/"
        STANDALONE_HEADERS ${GUIKIT_SIGNAL_BUILD_TESTS}
        TEST_NAME guikit_signal_header_purity_scan
    )
endif()

if (GUIKIT_SIGNAL_INSTALL)
    include(GNUInstallDirs)
    include(CMakePackageConfigHelpers)

    install(TARGETS guikit_signal
        EXPORT guikitSignalTargets
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
    )
    install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/include/guikit"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}"
    )
    install(EXPORT guikitSignalTargets
        FILE guikitSignalTargets.cmake
        NAMESPACE guikit::
        DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/guikit_signal"
    )
    configure_package_config_file(
        "${CMAKE_CURRENT_SOURCE_DIR}/cmake/guikit_signalConfig.cmake.in"
        "${CMAKE_CURRENT_BINARY_DIR}/guikit_signalConfig.cmake"
        INSTALL_DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/guikit_signal"
    )
    write_basic_package_version_file(
        "${CMAKE_CURRENT_BINARY_DIR}/guikit_signalConfigVersion.cmake"
        VERSION ${PROJECT_VERSION}
        COMPATIBILITY SameMajorVersion
    )
    install(FILES
        "${CMAKE_CURRENT_BINARY_DIR}/guikit_signalConfig.cmake"
        "${CMAKE_CURRENT_BINARY_DIR}/guikit_signalConfigVersion.cmake"
        DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/guikit_signal"
    )
endif()

if (GUIKIT_SIGNAL_BUILD_TESTS AND TARGET guikit::guikit)
    add_executable(test_signal
        tests/test_signal.cpp
    )
    target_link_libraries(test_signal PRIVATE guikit::signal guikit::guikit)
    if (TARGET guikit::sdl)
        target_link_libraries(test_signal PRIVATE guikit::sdl)
    endif()
    if (TARGET SDL3::SDL3-static)
        target_link_libraries(test_signal PRIVATE SDL3::SDL3-static)
    elseif (TARGET SDL3::SDL3)
        target_link_libraries(test_signal PRIVATE SDL3::SDL3)
    endif()
    if (COMMAND guikit_enforce_guidelines)
        guikit_enforce_guidelines(test_signal ALLOW_HEADERS "SDL3/SDL.h")
    endif()
    add_test(NAME signal COMMAND test_signal)
endif()
