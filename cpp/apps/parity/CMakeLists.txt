add_executable(btk-parity
    src/main.cpp
)

target_link_libraries(btk-parity
    PRIVATE
        btk_build_options
        btk::autoplay
)
