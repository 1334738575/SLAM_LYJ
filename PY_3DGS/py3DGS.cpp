#include <pybind11/embed.h>

#include <filesystem>
#include <iostream>
#include <stdexcept>

namespace py = pybind11;
namespace fs = std::filesystem;

namespace
{
    fs::path pythonExecutable(const fs::path &environment)
    {
#ifdef _WIN32
        const char *candidates[] = {"Scripts/python.exe", "python.exe"};
#else
        const char *candidates[] = {"bin/python3", "bin/python"};
#endif
        for (const auto *name : candidates)
        {
            const auto path = environment / name;
            if (fs::is_regular_file(path))
                return fs::absolute(path);
        }
        throw std::runtime_error("Cannot find Python in " + environment.string());
    }

    void callFunction(const fs::path &file, const char *name, int count, char **args)
    {
        auto sys = py::module_::import("sys");
        sys.attr("path").attr("insert")(0, file.parent_path().string());
        auto util = py::module_::import("importlib.util");
        const auto spec = util.attr("spec_from_file_location")(file.stem().string(), file.string());
        auto module = util.attr("module_from_spec")(spec);
        sys.attr("modules")[spec.attr("name")] = module;
        spec.attr("loader").attr("exec_module")(module);
        py::tuple arguments(count);
        for (int i = 0; i < count; ++i)
            arguments[i] = py::str(args[i]);
        auto result = module.attr(name)(*arguments);
        if (!result.is_none())
            py::print(result);
    }
}

int main(int argc, char **argv)
{
    if (argc < 4)
    {
        std::cerr << "Usage: run_python_in_venv ENV_DIR MODULE.py FUNCTION [ARG ...]\n";
        return 2;
    }
    try
    {
        const auto executable = pythonExecutable(argv[1]).wstring();
        const auto file = fs::absolute(argv[2]);
        if (!fs::is_regular_file(file) || file.extension() != ".py")
            throw std::runtime_error("Expected a Python module file: " + file.string());

        PyConfig config;
        PyConfig_InitPythonConfig(&config);
        config.parse_argv = 0;
        config.write_bytecode = 0;
        auto status = PyConfig_SetString(&config, &config.program_name, executable.c_str());
        if (PyStatus_Exception(status))
        {
            PyConfig_Clear(&config);
            throw std::runtime_error("Cannot set the Python environment");
        }
        py::scoped_interpreter interpreter(&config, 1, argv + 2, false);
        try
        {
            callFunction(file, argv[3], argc - 4, argv + 4);
        }
        catch (const py::error_already_set &error)
        {
            std::cerr << error.what() << '\n';
            return 1;
        }
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
