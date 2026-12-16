include(Modules.cmake)

# Compile each translation unit once. Keep the original complete archive or
# shared library, and only produce individual archives for clients that use them.
add_library(btk_autoplay ${BTK_LIB_TYPE} src/layer.cpp)
add_library(btk::autoplay ALIAS btk_autoplay)
target_include_directories(btk_autoplay PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(btk_autoplay PUBLIC
    btk_build_options btk::core btk::game btk::kit btk::runtime btk::extract)

foreach(module IN LISTS autoplay_modules)
    set(target btk_autoplay_${module})
    set(sources ${${module}_sources})
    list(TRANSFORM sources PREPEND "src/${module}/")
    list(TRANSFORM sources APPEND ".cpp")
    set(layers ${${module}_layers})
    list(TRANSFORM layers PREPEND "btk::")
    set(deps ${${module}_deps})
    list(TRANSFORM deps PREPEND "btk::autoplay_")

    add_library(${target}_objects OBJECT ${sources})
    target_include_directories(${target}_objects PRIVATE include)
    target_link_libraries(${target}_objects PRIVATE btk_build_options ${layers} ${deps})
    target_sources(btk_autoplay PRIVATE $<TARGET_OBJECTS:${target}_objects>)

    add_library(${target} STATIC EXCLUDE_FROM_ALL $<TARGET_OBJECTS:${target}_objects>)
    add_library(btk::autoplay_${module} ALIAS ${target})
    target_include_directories(${target} PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    target_link_libraries(${target} PUBLIC btk_build_options ${layers} ${deps})
endforeach()
