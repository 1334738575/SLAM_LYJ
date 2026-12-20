#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/stl/filesystem.h>
#include <algorithm>
#include <filesystem>
#include "UI/Studio.h"

namespace py = pybind11;

namespace
{
    int runStudio(std::vector<std::string> arguments)
    {
        auto threading = py::module_::import("threading");
        if (!threading.attr("current_thread")().is(threading.attr("main_thread")()))
            throw std::runtime_error("Studio must run on the Python main thread");

        // Qt normally searches next to python.exe. Use the deployed platform
        // plug-ins alongside the extension when the caller has not selected a path.
        const auto module = py::module_::import("QT_LYJ_Py");
        const auto platforms = module.attr("__file__").cast<std::filesystem::path>().parent_path() / "platforms";
        if (std::filesystem::is_directory(platforms) &&
            std::find(arguments.begin(), arguments.end(), "-platformpluginpath") == arguments.end())
        {
            arguments.emplace_back("-platformpluginpath");
            arguments.push_back(platforms.string());
        }
        arguments.insert(arguments.begin(), "fastsfm_ui");
        std::vector<char *> argv;
        for (auto &arg : arguments)
            argv.push_back(arg.data());
        argv.push_back(nullptr);
        py::gil_scoped_release release;
        return QT_LYJ::runStudio(static_cast<int>(arguments.size()), argv.data());
    }
}

PYBIND11_MODULE(QT_LYJ_Py, m)
{
    m.def("run_studio", &runStudio, py::arg("args") = std::vector<std::string>{},
          "Launch FastSFM Studio on the main thread of a process without a Qt application.");
    m.attr("testQT") = m.attr("run_studio");
}
