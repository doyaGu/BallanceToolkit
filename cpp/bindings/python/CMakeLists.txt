# Optional nanobind Python compatibility shim.
# Disabled by default (-DBTK_BUILD_PYTHON_BINDINGS=OFF) so standalone builds need zero Python.

include(FetchContent)

find_package(Python 3.10 COMPONENTS Interpreter Development.Module REQUIRED)

FetchContent_Declare(
    nanobind
    GIT_REPOSITORY https://github.com/wjakob/nanobind.git
    GIT_TAG v2.4.0
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(nanobind)

nanobind_add_module(_btk_native
    src/btk_native.cpp
)

target_link_libraries(_btk_native
    PRIVATE
        btk_build_options
        btk::extract
        btk::view
        btk::rooms
        btk::plan
        btk::verify
)
