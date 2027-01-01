execute_process(COMMAND "${HOST}" "${RENDER}" "${PLUGIN}" "${RACE}/setup.bin" "${RACE}/original.inputs"
        romount.trace romount.core
        RESULT_VARIABLE result TIMEOUT 900)
if (NOT result STREQUAL "0")
    message(FATAL_ERROR "Physics race host exited with ${result}")
endif ()

# The host checks behavior in both modes. Only emulated arithmetic has a bitwise reference.
if (DEFINED EXACT AND NOT EXACT)
    return()
endif ()

foreach (suffix trace core)
    execute_process(COMMAND "${CMAKE_COMMAND}" -E compare_files --ignore-eol
            "${RACE}/original.${suffix}" "romount.${suffix}"
            RESULT_VARIABLE result)
    if (NOT result STREQUAL "0")
        message(FATAL_ERROR "ROMOUNT mismatch in ${CMAKE_CURRENT_BINARY_DIR}/romount.${suffix}")
    endif ()
endforeach ()
