add_executable(btk
    src/main.cpp
    src/cli_common.cpp
    src/cli_ux.cpp
    src/cli_registry.cpp
    src/bounded.cpp
    src/native_solve.cpp
    src/cmd_shadow.cpp
    src/cmd_client.cpp
    src/cmd_session.cpp
    src/cmd_gallery.cpp
    src/cmd_editor.cpp
    src/cmd_build_plan.cpp
    src/cmd_play_verify.cpp
    src/cmd_specialized.cpp
    src/tas_records.cpp
    src/cmd_studio_extra.cpp
    src/cmd_tools_dev.cpp
)

target_link_libraries(btk
    PRIVATE
        btk_build_options
        btk::view
        btk::rooms
        btk::plan
        btk::verify
        httplib::httplib
)

install(TARGETS btk RUNTIME DESTINATION bin COMPONENT cli)
