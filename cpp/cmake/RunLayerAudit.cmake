# Static #include and boundary audit enforcing BallanceToolkit's exact layer table:
#   core < game < (kit, runtime, extract) < (view, route) < (rooms, plan) < autoplay < verify
# Also enforces that libnmo dynamic loading / symbols stay strictly inside btk_core.

set(ALL_LAYERS core game kit runtime extract view route rooms plan autoplay verify)

set(ALLOWED_core     "")
set(ALLOWED_game     "core")
set(ALLOWED_kit      "core")
set(ALLOWED_runtime  "core;game")
set(ALLOWED_extract  "core;game")
set(ALLOWED_view     "core;game;extract")
set(ALLOWED_route    "core;game;kit;extract")
set(ALLOWED_rooms    "core;game;kit;extract;route")
set(ALLOWED_plan     "core;game;kit;route")
set(ALLOWED_autoplay "core;game;kit;runtime;extract")
set(ALLOWED_verify   "core;game;runtime;extract;route;autoplay")

set(_errors "")

foreach(_layer IN LISTS ALL_LAYERS)
    set(_layer_dir "${CPP_ROOT}/libs/${_layer}")
    if(NOT EXISTS "${_layer_dir}")
        list(APPEND _errors "Missing layer directory: ${_layer_dir}")
        continue()
    endif()

    set(_allowed "${ALLOWED_${_layer}}")
    file(GLOB_RECURSE _files
        "${_layer_dir}/*.h"
        "${_layer_dir}/*.hpp"
        "${_layer_dir}/*.c"
        "${_layer_dir}/*.cpp"
    )

    foreach(_file IN LISTS _files)
        file(READ "${_file}" _content)
        file(RELATIVE_PATH _rel "${CPP_ROOT}" "${_file}")

        # 1) Check #include "btk/<dst>/..."
        string(REGEX MATCHALL "#[ \t]*include[ \t]*[\"<]btk/([a-z_]+)/" _matches "${_content}")
        foreach(_m IN LISTS _matches)
            string(REGEX REPLACE "#[ \t]*include[ \t]*[\"<]btk/([a-z_]+)/" "\\1" _dst "${_m}")
            if(NOT "${_dst}" STREQUAL "${_layer}")
                list(FIND _allowed "${_dst}" _pos)
                if(_pos EQUAL -1)
                    list(APPEND _errors
                        "Layer violation in ${_rel}: '${_layer}' must not include 'btk/${_dst}/...' (allowed: ${_allowed})"
                    )
                endif()
            endif()
        endforeach()

        # 2) Enforce libnmo boundary: only core may load dynamic libraries or reference libnmo shared libs
        if(NOT "${_layer}" STREQUAL "core")
            if(_content MATCHES "#[ \t]*include[ \t]*<dlfcn\\.h>"
               OR _content MATCHES "LoadLibrary[AW]?[ \t]*\\(|GetProcAddress[ \t]*\\("
               OR _content MATCHES "libnmo\\.(3\\.)?(dylib|so)|nmo\\.dll"
               OR _content MATCHES "nmo_context_create|nmo_document_load_file")
                list(APPEND _errors
                    "libnmo boundary violation in ${_rel}: reach libnmo only through btk/core/"
                )
            endif()
        endif()
    endforeach()
endforeach()

# Also enforce libnmo boundary across apps/ and bindings/
file(GLOB_RECURSE _extra_files
    "${CPP_ROOT}/apps/*.h" "${CPP_ROOT}/apps/*.hpp" "${CPP_ROOT}/apps/*.cpp"
    "${CPP_ROOT}/bindings/*.h" "${CPP_ROOT}/bindings/*.hpp" "${CPP_ROOT}/bindings/*.cpp"
)
foreach(_file IN LISTS _extra_files)
    file(READ "${_file}" _content)
    file(RELATIVE_PATH _rel "${CPP_ROOT}" "${_file}")
    if(_content MATCHES "#[ \t]*include[ \t]*<dlfcn\\.h>"
       OR _content MATCHES "LoadLibrary[AW]?[ \t]*\\(|GetProcAddress[ \t]*\\("
       OR _content MATCHES "libnmo\\.(3\\.)?(dylib|so)|nmo\\.dll"
       OR _content MATCHES "nmo_context_create|nmo_document_load_file")
        list(APPEND _errors
            "libnmo boundary violation in ${_rel}: reach libnmo only through btk/core/"
        )
    endif()
endforeach()

if(_errors)
    foreach(_err IN LISTS _errors)
        message(SEND_ERROR "${_err}")
    endforeach()
    message(FATAL_ERROR "btk_layer_audit FAILED")
endif()

message(STATUS "btk_layer_audit PASSED (11 layers verified)")
