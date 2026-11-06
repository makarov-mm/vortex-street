cmake_minimum_required(VERSION 3.21)
project(VortexStreet LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Single-config generators (Ninja, Makefiles) build Release unless told otherwise.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(Qt6 REQUIRED COMPONENTS Widgets)
qt_standard_project_setup()

qt_add_executable(VortexStreet WIN32 MACOSX_BUNDLE
    src/main.cpp
    src/MainWindow.cpp
    src/MainWindow.h
    src/LbmCanvas.cpp
    src/LbmCanvas.h
    src/LbmSolver.cpp
    src/LbmSolver.h
    src/RowPool.cpp
    src/RowPool.h
)
target_link_libraries(VortexStreet PRIVATE Qt6::Widgets)
set_property(DIRECTORY PROPERTY VS_STARTUP_PROJECT VortexStreet)

if(MSVC)
    # UTF-8 sources, standard conformance, high warning level, fast floating point.
    target_compile_options(VortexStreet PRIVATE /utf-8 /permissive- /W4 /fp:fast)
else()
    target_compile_options(VortexStreet PRIVATE -Wall -Wextra -Wpedantic -ffast-math)
endif()
