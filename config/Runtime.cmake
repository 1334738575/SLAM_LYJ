# Applications and Python extensions use the same runtime layout.
add_custom_target(slam_runtime ALL)
set(module_targets COMMON_LYJ ImageProcess_LYJ OPTIMIZE_LYJ SLAM_LYJ_src QT_LYJ
    PATH_PLAN_LYJ CUDA_LYJ Vulkan_LYJ)
if(TARGET aliked_assets)
    add_dependencies(slam_runtime aliked_assets)
endif()

if(NOT WIN32)
    # The build tree uses CMake's build RPATH. Bundle imported modules beside
    # locally built ones so the installed runtime can move to a new prefix.
    foreach(target IN LISTS module_targets)
        if(TARGET ${target})
            get_target_property(imported ${target} IMPORTED)
            if(imported)
                install(FILES "$<TARGET_FILE:${target}>" DESTINATION lib)
                if(SLAM_LYJ_WITH_VULKAN_ALIKED AND NOT SLAM_LYJ_IMAGEPROCESS_FROM_SOURCE)
                    # Imported libraries resolve their private dependencies relative to themselves.
                    add_custom_command(TARGET slam_runtime POST_BUILD
                        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
                            "$<TARGET_FILE:${target}>" "$<TARGET_FILE_DIR:AlikedVulkan>" VERBATIM)
                endif()
            endif()
        endif()
    endforeach()
    if(TARGET Vulkan_LYJ AND NOT SLAM_LYJ_VULKAN_FROM_SOURCE)
        install(DIRECTORY "$<TARGET_FILE_DIR:Vulkan_LYJ>/../bin/shader" DESTINATION bin)
        if(SLAM_LYJ_WITH_VULKAN_ALIKED AND NOT SLAM_LYJ_IMAGEPROCESS_FROM_SOURCE)
            add_custom_command(TARGET slam_runtime POST_BUILD
                COMMAND "${CMAKE_COMMAND}" -E copy_directory
                    "$<TARGET_FILE_DIR:Vulkan_LYJ>/../bin/shader" "${SLAM_LYJ_RUNTIME_DIR}/shader" VERBATIM)
        endif()
    endif()
    return()
endif()
set(bin "${SLAM_LYJ_RUNTIME_DIR}")
set(runtime_files ${mkl_dlls})
if(TARGET opencv_world)
    set(opencv_runtime opencv_world)
else()
    set(opencv_runtime ${OpenCV_LIBS})
endif()
set(runtime_targets ${module_targets} libjpeg-turbo::turbojpeg ${opencv_runtime})
if(SLAM_LYJ_BUILD_UI)
    set(qt "Qt${QT_VERSION_MAJOR}")
    list(APPEND runtime_targets ${qt}::Core ${qt}::Gui ${qt}::Widgets ${qt}::OpenGL ${qt}::Network ${qt}::OpenGLWidgets)
    get_target_property(qt_core ${qt}::Core IMPORTED_LOCATION_RELEASE)
    if(qt_core MATCHES "_conda[.]dll$")
        get_filename_component(qt_bin "${qt_core}" DIRECTORY)
        file(GLOB qt_runtime
            "${qt_bin}/icu*.dll" "${qt_bin}/pcre2-16.dll" "${qt_bin}/libpng*.dll"
            "${qt_bin}/zlib.dll" "${qt_bin}/zstd.dll" "${qt_bin}/libEGL.dll" "${qt_bin}/libGLESv2.dll"
            "${qt_bin}/libssl-*.dll" "${qt_bin}/libcrypto-*.dll")
        list(APPEND runtime_files ${qt_runtime})
    endif()
    foreach(plugin QWindowsIntegrationPlugin QOffscreenIntegrationPlugin)
        if(TARGET ${qt}::${plugin})
            add_custom_command(TARGET slam_runtime POST_BUILD
                COMMAND "${CMAKE_COMMAND}" -E make_directory "${bin}/platforms"
                COMMAND "${CMAKE_COMMAND}" -E copy_if_different "$<TARGET_FILE:${qt}::${plugin}>" "${bin}/platforms"
                VERBATIM)
            install(FILES "$<TARGET_FILE:${qt}::${plugin}>" DESTINATION bin/platforms)
        endif()
    endforeach()
endif()
foreach(target IN LISTS runtime_targets)
    if(TARGET ${target})
        get_target_property(kind ${target} TYPE)
        get_target_property(imported ${target} IMPORTED)
        if(imported AND kind STREQUAL "SHARED_LIBRARY")
            list(APPEND runtime_files "$<TARGET_FILE:${target}>")
        endif()
    endif()
endforeach()
if(runtime_files)
    list(REMOVE_DUPLICATES runtime_files)
    install(FILES ${runtime_files} DESTINATION bin)
    add_custom_command(TARGET slam_runtime POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${bin}"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different ${runtime_files} "${bin}" VERBATIM)
endif()
if(TARGET Vulkan_LYJ AND NOT SLAM_LYJ_VULKAN_FROM_SOURCE AND NOT TARGET Vulkan_LYJ::Vulkan_LYJ)
    install(DIRECTORY "$<TARGET_FILE_DIR:Vulkan_LYJ>/shader" DESTINATION bin)
    add_custom_command(TARGET slam_runtime POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E copy_directory
            "$<TARGET_FILE_DIR:Vulkan_LYJ>/shader" "${bin}/shader" VERBATIM)
endif()
