add_executable(ballance
    src/main.cpp
    src/cli_common.cpp
    src/cmd_build_plan.cpp
    src/cmd_play_verify.cpp
    src/cmd_studio_extra.cpp
    src/cmd_tools_dev.cpp
)

target_link_libraries(ballance
    PRIVATE
        btk_build_options
        btk::view
        btk::rooms
        btk::plan
        btk::verify
        httplib::httplib
)
