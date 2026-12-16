add_executable(btk-bench-autoplay EXCLUDE_FROM_ALL main.cpp)
target_link_libraries(btk-bench-autoplay PRIVATE btk_build_options btk::autoplay)
