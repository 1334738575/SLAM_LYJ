#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "pipeline/FastSfmPipeline.h"
#include <mutex>

namespace py = pybind11;
using namespace FASTSFM_LYJ;

namespace
{
    class PythonPipeline
    {
    public:
        explicit PythonPipeline(const PipelineOptions &options) : pipeline_(options) {}

        StageResult runStages(const std::vector<PipelineStage> &stages)
        {
            if (stages.empty())
                throw py::value_error("Specify at least one stage");
            py::gil_scoped_release release;
            std::lock_guard<std::mutex> lock(mutex_);
            return pipeline_.runStages(stages);
        }

        void setOptions(PipelineOptions options)
        {
            py::gil_scoped_release release;
            std::lock_guard<std::mutex> lock(mutex_);
            pipeline_.setOptions(options);
        }

        void reset()
        {
            py::gil_scoped_release release;
            std::lock_guard<std::mutex> lock(mutex_);
            pipeline_.resetInMemoryState();
        }

        int loadPriors()
        {
            py::gil_scoped_release release;
            std::lock_guard<std::mutex> lock(mutex_);
            std::string error;
            if (!pipeline_.loadPriors(&error))
                throw std::runtime_error(error);
            return pipeline_.frameCount();
        }

    private:
        Pipeline pipeline_;
        std::mutex mutex_;
    };

    std::vector<FeatureFrameRecord> readFeatures(const std::string &path)
    {
        std::vector<FeatureFrameRecord> frames;
        std::string error;
        if (!readFeatureFile(path, frames, &error))
            throw std::runtime_error(error.empty() ? "Invalid feature file " + path : error);
        return frames;
    }

    py::array_t<float> keypoints(const FeatureFrameRecord &frame)
    {
        const auto count = static_cast<py::ssize_t>(frame.keypoints.size());
        py::array_t<float> result({count, py::ssize_t(2)});
        auto xy = result.mutable_unchecked<2>();
        for (py::ssize_t i = 0; i < count; ++i)
        {
            xy(i, 0) = frame.keypoints[i].x;
            xy(i, 1) = frame.keypoints[i].y;
        }
        return result;
    }

    py::dict readMatches(const std::string &path)
    {
        MatchFileRecord record;
        {
            py::gil_scoped_release release;
            std::string error;
            if (!readRawMatchFile(path, record, &error))
                throw std::runtime_error(error.empty() ? "Invalid match file " + path : error);
        }
        py::dict result;
        for (const auto &pair : record.pairs)
        {
            const auto count = static_cast<py::ssize_t>(pair.matches.size());
            py::array_t<int> matches({count, py::ssize_t(2)});
            auto indices = matches.mutable_unchecked<2>();
            for (py::ssize_t i = 0; i < count; ++i)
            {
                indices(i, 0) = pair.matches[i].first;
                indices(i, 1) = pair.matches[i].second;
            }
            result[py::make_tuple(pair.id1, pair.id2)] = std::move(matches);
        }
        return result;
    }

    py::array_t<float> readPoints(const std::string &path, size_t maxPoints)
    {
        std::vector<Eigen::Vector3f> points;
        {
            py::gil_scoped_release release;
            std::string error;
            if (!readPointFile(path, points, maxPoints, &error))
                throw std::runtime_error(error);
        }
        py::array_t<float> result({static_cast<py::ssize_t>(points.size()), py::ssize_t(3)});
        auto xyz = result.mutable_unchecked<2>();
        for (py::ssize_t i = 0; i < xyz.shape(0); ++i)
            for (int j = 0; j < 3; ++j)
                xyz(i, j) = points[i][j];
        return result;
    }

    py::array_t<double> readPoses(const std::string &path)
    {
        std::vector<PoseRecord> poses;
        {
            py::gil_scoped_release release;
            std::string error;
            if (!readPoseFile(path, poses, &error))
                throw std::runtime_error(error);
        }
        py::array_t<double> result({static_cast<py::ssize_t>(poses.size()), py::ssize_t(4), py::ssize_t(4)});
        auto tcw = result.mutable_unchecked<3>();
        for (const auto &pose : poses)
        {
            for (int row = 0; row < 3; ++row)
            {
                for (int col = 0; col < 3; ++col)
                    tcw(pose.id, row, col) = pose.R(row, col);
                tcw(pose.id, row, 3) = pose.t[row];
            }
            for (int col = 0; col < 4; ++col)
                tcw(pose.id, 3, col) = col == 3 ? 1.0 : 0.0;
        }
        return result;
    }
}

void bindPipeline(py::module_ &m)
{
    py::enum_<PipelineStage>(m, "PipelineStage")
        .value("FEATURE_EXTRACTION", PipelineStage::FeatureExtraction)
        .value("PAIR_GENERATION", PipelineStage::PairGeneration)
        .value("FEATURE_MATCHING", PipelineStage::FeatureMatching)
        .value("GLOBAL_POSE_INIT", PipelineStage::GlobalPoseInit)
        .value("ROTATION_OPTIMIZATION", PipelineStage::RotationOptimization)
        .value("TRANSLATION_OPTIMIZATION", PipelineStage::TranslationOptimization)
        .value("TRIANGULATION", PipelineStage::Triangulation)
        .value("GLOBAL_BUNDLE_ADJUSTMENT", PipelineStage::GlobalBundleAdjustment);
    py::enum_<FeatureBackend>(m, "FeatureBackend")
        .value("SIFT", FeatureBackend::Sift)
        .value("ORB", FeatureBackend::Orb)
        .value("SIFT_GPU", FeatureBackend::SiftGpu)
        .value("ALIKED_T16", FeatureBackend::AlikedT16)
        .value("ALIKED_N16", FeatureBackend::AlikedN16);
    py::enum_<DescriptorBackend>(m, "DescriptorBackend")
        .value("AUTO", DescriptorBackend::Auto)
        .value("SIFT", DescriptorBackend::Sift)
        .value("ORB", DescriptorBackend::Orb);

    py::class_<StageArtifacts>(m, "StageArtifacts")
        .def(py::init<>())
        .def_readwrite("features", &StageArtifacts::features)
        .def_readwrite("edge_features", &StageArtifacts::edge_features)
        .def_readwrite("pairs", &StageArtifacts::pairs)
        .def_readwrite("raw_matches", &StageArtifacts::raw_matches)
        .def_readwrite("rel_poses", &StageArtifacts::rel_poses)
        .def_readwrite("epipolar", &StageArtifacts::epipolar)
        .def_readwrite("init_pose", &StageArtifacts::init_pose)
        .def_readwrite("rotation_pose", &StageArtifacts::rotation_pose)
        .def_readwrite("translation_pose", &StageArtifacts::translation_pose)
        .def_readwrite("ba_input_pose", &StageArtifacts::ba_input_pose)
        .def_readwrite("ba_output_pose", &StageArtifacts::ba_output_pose)
        .def_readwrite("landmark_dump", &StageArtifacts::landmark_dump)
        .def_readwrite("points_before", &StageArtifacts::points_before)
        .def_readwrite("points_after", &StageArtifacts::points_after);

    py::class_<PipelineOptions>(m, "PipelineOptions")
        .def(py::init<>())
        .def_readwrite("dataset_dir", &PipelineOptions::dataset_dir)
        .def_readwrite("output_dir", &PipelineOptions::output_dir)
        .def_readwrite("max_images", &PipelineOptions::max_images)
        .def_readwrite("feature_type", &PipelineOptions::feature_type)
        .def_readwrite("descriptor_type", &PipelineOptions::descriptor_type)
        .def_readwrite("aliked_max_points", &PipelineOptions::aliked_max_points)
        .def_readwrite("aliked_guided", &PipelineOptions::aliked_guided)
        .def_readwrite("camera_type", &PipelineOptions::camera_type)
        .def_readwrite("sequence_window", &PipelineOptions::sequence_window)
        .def_readwrite("sequence_only", &PipelineOptions::sequence_only)
        .def_readwrite("use_mesh", &PipelineOptions::use_mesh)
        .def_readwrite("fix_multi_camera_rig", &PipelineOptions::fix_multi_camera_rig)
        .def_readwrite("extract_point_features", &PipelineOptions::extract_point_features)
        .def_readwrite("extract_edge_features", &PipelineOptions::extract_edge_features)
        .def_readwrite("dbow_vocabulary_path", &PipelineOptions::dbow_vocabulary_path)
        .def_readwrite("dbow_min_score", &PipelineOptions::dbow_min_score)
        .def_readwrite("fastmap", &PipelineOptions::fastmap)
        .def_readwrite("epipolar_after_translation", &PipelineOptions::epipolar_after_translation)
        .def_readwrite("rotation_iterations", &PipelineOptions::rotation_iterations)
        .def_readwrite("translation_iterations", &PipelineOptions::translation_iterations)
        .def_readwrite("ba_iterations", &PipelineOptions::ba_iterations)
        .def_readwrite("translation_prior_weight", &PipelineOptions::translation_prior_weight)
        .def_readwrite("direction_weight_scale", &PipelineOptions::direction_weight_scale)
        .def_readwrite("skip_ba_optimization", &PipelineOptions::skip_ba_optimization)
        .def_readwrite("artifacts", &PipelineOptions::artifacts);

    py::class_<StageResult>(m, "StageResult")
        .def_readonly("stage", &StageResult::stage)
        .def_readonly("ok", &StageResult::ok)
        .def_readonly("message", &StageResult::message)
        .def_readonly("elapsed_ms", &StageResult::elapsed_ms)
        .def_readonly("outputs", &StageResult::outputs)
        .def_property_readonly("metrics", [](const StageResult &result) {
            py::dict metrics;
            for (const auto &item : result.metrics.items)
                metrics[py::str(item.first)] = item.second;
            return metrics;
        });

    py::class_<PythonPipeline>(m, "Pipeline")
        .def(py::init<const PipelineOptions &>(), py::arg("options"))
        .def("set_options", &PythonPipeline::setOptions, py::arg("options"))
        .def("load_priors", &PythonPipeline::loadPriors, "Load priors and return the frame count.")
        .def("run_stage", [](PythonPipeline &pipeline, PipelineStage stage) {
            return pipeline.runStages({stage});
        }, py::arg("stage"))
        .def("run_stages", &PythonPipeline::runStages, py::arg("stages"),
             "Return the last stage result, stopping at the first failure.")
        .def("reset", &PythonPipeline::reset);

    py::class_<FeatureFrameRecord>(m, "FeatureFrame")
        .def_readonly("id", &FeatureFrameRecord::id)
        .def_readonly("width", &FeatureFrameRecord::width)
        .def_readonly("height", &FeatureFrameRecord::height)
        .def_readonly("camera_model", &FeatureFrameRecord::camera_model)
        .def_readonly("camera_params", &FeatureFrameRecord::camera_params)
        .def_property_readonly("keypoints", &keypoints);

    m.def("read_features", &readFeatures, py::arg("path"), py::call_guard<py::gil_scoped_release>(),
          "Read features.txt as frames with camera metadata and (N, 2) keypoint coordinates.");
    m.def("read_matches", &readMatches, py::arg("path"),
          "Read rawmatches.txt as (frame1, frame2) to (N, 2) keypoint index arrays.");
    m.def("read_points", &readPoints, py::arg("path"), py::arg("max_points") = 0,
          "Return an independent float32 array of shape (N, 3). Zero reads all points.");
    m.def("read_poses", &readPoses, py::arg("path"),
          "Return world-to-camera matrices indexed by frame id, shape (N, 4, 4).");
}
