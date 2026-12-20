cmake_minimum_required(VERSION 3.21)
project(RunPythonInVenv LANGUAGES CXX)
if(PROJECT_IS_TOP_LEVEL)
    include(CTest)
endif()

if(NOT TARGET pybind11::embed)
    include("${CMAKE_CURRENT_LIST_DIR}/../cmake/packagePath.txt")
    set(SLAM_LYJ_BUILD_PYTHON_RUNNER ON)
    include("${CMAKE_CURRENT_LIST_DIR}/../cmake/Python.cmake")
endif()
add_executable(run_python_in_venv py3DGS.cpp)
target_compile_features(run_python_in_venv PRIVATE cxx_std_17)
target_link_libraries(run_python_in_venv PRIVATE pybind11::embed)
install(TARGETS run_python_in_venv RUNTIME DESTINATION bin)

if(BUILD_TESTING AND NOT CMAKE_CROSSCOMPILING)
    execute_process(COMMAND "${Python_EXECUTABLE}" -c "import sys; print(sys.prefix)"
        OUTPUT_VARIABLE _python_prefix OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
    add_test(NAME python_runner COMMAND run_python_in_venv "${_python_prefix}"
        "${CMAKE_CURRENT_SOURCE_DIR}/sample_module.py" join_args slam lyj)
    set_tests_properties(python_runner PROPERTIES PASS_REGULAR_EXPRESSION "slam,lyj")
    if(WIN32)
        string(REPLACE ";" "\\;" _system_path "$ENV{PATH}")
        set_tests_properties(python_runner PROPERTIES
            ENVIRONMENT "PATH=$<TARGET_FILE_DIR:Python::Python>\\;${_system_path}")
    endif()
endif()
