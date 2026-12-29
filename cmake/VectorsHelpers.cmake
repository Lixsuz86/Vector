# Project-wide compiler and sanitizer settings shared by all Vectors targets.

function(vectors_apply_compile_settings target)
    set_target_properties(${target} PROPERTIES CXX_EXTENSIONS OFF)

    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /permissive- /WX /utf-8)
        if(NOT CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
            target_compile_options(${target} PRIVATE /Zc:__cplusplus)
        endif()
    else()
        target_compile_options(
            ${target}
            PRIVATE
                -Wall
                -Wextra
                -Wpedantic
                -Wshadow
                -Wconversion
                -Wsign-conversion
                -Werror
        )
    endif()
endfunction()

function(vectors_apply_sanitizers target)
    if(NOT VECTORS_ENABLE_SANITIZERS)
        return()
    endif()

    if(MSVC AND NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        target_compile_options(${target} PRIVATE /fsanitize=address)
        target_link_options(${target} PRIVATE /fsanitize=address)
    elseif(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        target_compile_options(
            ${target}
            PRIVATE
                -fsanitize=address,undefined
                -fno-omit-frame-pointer
                -fno-sanitize-recover=all
        )
        target_link_options(${target} PRIVATE -fsanitize=address,undefined)
    else()
        message(
            FATAL_ERROR
                "VECTORS_ENABLE_SANITIZERS is not supported for compiler '${CMAKE_CXX_COMPILER_ID}'."
        )
    endif()

    # On Windows, Clang's ASan runtime is a DLL that is not on PATH by default.
    # Copy it next to every sanitized executable so CTest and direct runs work.
    if(WIN32 AND CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
        get_target_property(_vectors_target_type ${target} TYPE)
        if(_vectors_target_type MATCHES "EXECUTABLE|SHARED_LIBRARY|MODULE_LIBRARY")
            execute_process(
                COMMAND "${CMAKE_CXX_COMPILER}" -print-resource-dir
                OUTPUT_VARIABLE _vectors_clang_resource_dir
                OUTPUT_STRIP_TRAILING_WHITESPACE
                RESULT_VARIABLE _vectors_clang_probe_result
            )
            if(NOT _vectors_clang_probe_result EQUAL 0)
                message(FATAL_ERROR "Failed to query Clang resource directory.")
            endif()
            if(CMAKE_SYSTEM_PROCESSOR MATCHES "ARM64|aarch64")
                set(_vectors_asan_arch "arm64")
            else()
                set(_vectors_asan_arch "x86_64")
            endif()
            set(_vectors_asan_dll
                "${_vectors_clang_resource_dir}/lib/windows/clang_rt.asan_dynamic-${_vectors_asan_arch}.dll"
            )
            if(NOT EXISTS "${_vectors_asan_dll}")
                message(FATAL_ERROR "Clang ASan runtime DLL not found: ${_vectors_asan_dll}")
            endif()
            add_custom_command(
                TARGET ${target}
                POST_BUILD
                COMMAND
                    "${CMAKE_COMMAND}" -E copy_if_different "${_vectors_asan_dll}"
                    "$<TARGET_FILE_DIR:${target}>"
                VERBATIM
            )
        endif()
    endif()
endfunction()
