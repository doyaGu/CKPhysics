set(suffixes trace core)
set(outputs romount.trace romount.core)
if (EXISTS "${RACE}/original.surfaces")
    list(APPEND outputs romount.surfaces)
    list(APPEND suffixes surfaces)
endif ()

execute_process(COMMAND "${HOST}" "${RENDER}" "${PLUGIN}" "${RACE}/setup.bin" "${RACE}/original.inputs"
        ${outputs}
        RESULT_VARIABLE result TIMEOUT 900)
if (NOT result STREQUAL "0")
    message(FATAL_ERROR "Physics race host exited with ${result}")
endif ()

# The host checks behavior in both modes. Only emulated arithmetic has a bitwise reference.
if (DEFINED EXACT AND NOT EXACT)
    return()
endif ()

foreach (suffix IN LISTS suffixes)
    set(options --ignore-eol)
    if (suffix STREQUAL "surfaces")
        set(options)
    endif ()
    execute_process(COMMAND "${CMAKE_COMMAND}" -E compare_files ${options}
            "${RACE}/original.${suffix}" "romount.${suffix}"
            RESULT_VARIABLE result)
    if (NOT result STREQUAL "0")
        message(FATAL_ERROR "ROMOUNT mismatch in ${CMAKE_CURRENT_BINARY_DIR}/romount.${suffix}")
    endif ()
endforeach ()
