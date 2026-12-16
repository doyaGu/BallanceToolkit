# Registers the compile-time/static architectural layer boundary audit test.

function(btk_register_layer_audit)
    add_test(
        NAME btk_layer_audit
        COMMAND "${CMAKE_COMMAND}"
            "-DCPP_ROOT=${CMAKE_SOURCE_DIR}"
            -P "${CMAKE_SOURCE_DIR}/cmake/RunLayerAudit.cmake"
    )
    add_test(
        NAME btk_autoplay_audit
        COMMAND "${CMAKE_COMMAND}"
            "-DCPP_ROOT=${CMAKE_SOURCE_DIR}"
            -P "${CMAKE_SOURCE_DIR}/cmake/RunAutoplayAudit.cmake"
    )
endfunction()
