#include <pybind11/pybind11.h>
#include <pybind11/stl/filesystem.h>

#include "pipeline/MultiFishPipeline.h"
#include "pipeline/Reconstruction.h"

namespace py = pybind11;
using namespace FASTSFM_LYJ;
using SLAM_LYJ_Tex::FeatureType;
using SLAM_LYJ_Tex::DescriptorType;
using SLAM_LYJ_Tex::CannyExtractOptions;
using AlikedOptions = SLAM_LYJ_Tex::AlikedFeatureMatcher::Options;

void bindPipeline(py::module_ &m);

namespace
{
    void reconstruct(ReconstructionOptions options)
    {
        if (options.maxImages < 0)
            throw py::value_error("max_images must be nonnegative");
        if (SLAM_LYJ_Tex::isAliked(options.featureType))
        {
#ifndef SLAM_LYJ_WITH_VULKAN_ALIKED
            throw py::value_error("ALIKED requires SLAM_LYJ_WITH_VULKAN_ALIKED=ON");
#endif
            if (options.aliked.max_points <= 0)
                throw py::value_error("aliked.max_points must be positive");
        }
#ifndef SLAM_LYJ_WITH_SIFTGPU
        if (options.featureType == FeatureType::SiftGpu)
            throw py::value_error("SiftGPU requires SLAM_LYJ_WITH_SIFTGPU=ON");
#endif
        py::gil_scoped_release release;
        if (runReconstruction(options) != 0)
            throw std::runtime_error("Reconstruction failed for " + options.datasetDir +
                                     " (output " + options.outputDirectory + ")");
    }

    void multiFish(MultiFishOptions options)
    {
        if (options.camera != "cam0" && options.camera != "cam1" && options.camera != "both")
            throw py::value_error("camera must be cam0, cam1 or both");
        py::gil_scoped_release release;
        if (runMultiFish(options) != 0)
            throw std::runtime_error("Multi-fisheye reconstruction failed for " + options.dataset_dir);
    }
}

PYBIND11_MODULE(SLAM_LYJ_Py, m)
{
    m.doc() = "Sparse reconstruction, staged processing and result readers";
    m.def("SLAM_LYJ_VERSION", [] { return 1; });
#ifdef SLAM_LYJ_PY_VULKAN
    m.def("SLAM_LYJ_VULKAN", [] { return true; });
#else
    m.def("SLAM_LYJ_VULKAN", [] { return false; });
#endif
    py::enum_<COMMON_LYJ::CameraType>(m, "CameraType")
        .value("DEFAULT", COMMON_LYJ::DEFAULT)
        .value("PINHOLE", COMMON_LYJ::PINHOLE)
        .value("FISHEYE", COMMON_LYJ::FISHEYE);
    py::enum_<FeatureType>(m, "FeatureType")
        .value("SIFT", FeatureType::Sift)
        .value("ORB", FeatureType::Orb)
        .value("SIFT_GPU", FeatureType::SiftGpu)
        .value("ALIKED_T16", FeatureType::AlikedT16)
        .value("ALIKED_N16", FeatureType::AlikedN16);
    py::enum_<DescriptorType>(m, "DescriptorType")
        .value("AUTO", DescriptorType::Auto)
        .value("SIFT", DescriptorType::Sift)
        .value("ORB", DescriptorType::Orb);

    py::class_<AlikedOptions>(m, "AlikedOptions")
        .def(py::init<>())
        .def_readwrite("max_points", &AlikedOptions::max_points)
        .def_readwrite("min_score", &AlikedOptions::min_score)
        .def_readwrite("min_cosine", &AlikedOptions::min_cosine)
        .def_readwrite("guided", &AlikedOptions::guided)
        .def_readwrite("model_directory", &AlikedOptions::model_directory);

    py::class_<CannyExtractOptions>(m, "CannyExtractOptions")
        .def(py::init<>())
        .def_readwrite("low_threshold", &CannyExtractOptions::low_threshold)
        .def_readwrite("high_threshold", &CannyExtractOptions::high_threshold)
        .def_readwrite("aperture_size", &CannyExtractOptions::aperture_size)
        .def_readwrite("border_margin", &CannyExtractOptions::border_margin)
        .def_readwrite("max_features", &CannyExtractOptions::max_features)
        .def_readwrite("min_gradient_norm", &CannyExtractOptions::min_gradient_norm);

    py::class_<ReconstructionOptions>(m, "ReconstructionOptions")
        .def(py::init<>())
        .def_readwrite("reconstruct_only", &ReconstructionOptions::reconstructOnly)
        .def_readwrite("fastmap", &ReconstructionOptions::fastmap)
        .def_readwrite("epipolar_only", &ReconstructionOptions::epipolarOnly)
        .def_readwrite("epipolar_initial_poses", &ReconstructionOptions::epipolarInitialPoses)
        .def_readwrite("landmark_only", &ReconstructionOptions::landmarkOnly)
        .def_readwrite("texture_only", &ReconstructionOptions::textureOnly)
        .def_readwrite("canny_line_only", &ReconstructionOptions::cannyLineOnly)
        .def_readwrite("orb_plane_canny_line_only", &ReconstructionOptions::orbPlaneCannyLineOnly)
        .def_readwrite("use_light_glue_results", &ReconstructionOptions::useLightGlueResults)
        .def_readwrite("generate_pairs", &ReconstructionOptions::generatePairs)
        .def_readwrite("sequence_only", &ReconstructionOptions::sequenceOnly)
        .def_readwrite("extract_features_only", &ReconstructionOptions::extractFeaturesOnly)
        .def_readwrite("extract_point_features", &ReconstructionOptions::extractPointFeatures)
        .def_readwrite("extract_edge_features", &ReconstructionOptions::extractEdgeFeatures)
        .def_readwrite("use_mesh", &ReconstructionOptions::useMesh)
        .def_readwrite("aliked", &ReconstructionOptions::aliked)
        .def_readwrite("canny_line_iterations", &ReconstructionOptions::cannyLineIterations)
        .def_readwrite("canny_line_pair_window", &ReconstructionOptions::cannyLinePairWindow)
        .def_readwrite("canny_edge_sample_stride", &ReconstructionOptions::cannyEdgeSampleStride)
        .def_readwrite("canny_line_processing_threads", &ReconstructionOptions::cannyLineProcessingThreads)
        .def_readwrite("canny_line_match_threads", &ReconstructionOptions::cannyLineMatchThreads)
        .def_readwrite("joint_iterations", &ReconstructionOptions::jointIterations)
        .def_readwrite("canny_line_max_distance", &ReconstructionOptions::cannyLineMaxDistance)
        .def_readwrite("canny_line_max_angle_deg", &ReconstructionOptions::cannyLineMaxAngleDeg)
        .def_readwrite("canny_line_max_gradient_angle_deg", &ReconstructionOptions::cannyLineMaxGradientAngleDeg)
        .def_readwrite("canny_line_robust_scale", &ReconstructionOptions::cannyLineRobustScale)
        .def_readwrite("canny_line_debug_output", &ReconstructionOptions::cannyLineDebugOutput)
        .def_readwrite("canny_options", &ReconstructionOptions::cannyOptions)
        .def_readwrite("feature_type", &ReconstructionOptions::featureType)
        .def_readwrite("descriptor_type", &ReconstructionOptions::descriptorType)
        .def_readwrite("camera_type", &ReconstructionOptions::cameraType)
        .def_readwrite("max_images", &ReconstructionOptions::maxImages)
        .def_readwrite("dataset_dir", &ReconstructionOptions::datasetDir)
        .def_readwrite("dbow_vocabulary_path", &ReconstructionOptions::dbowVocabularyPath)
        .def_readwrite("output_dir", &ReconstructionOptions::outputDirectory)
        .def_readwrite("dbow_min_score", &ReconstructionOptions::dbowMinScore);

    py::class_<MultiFishOptions>(m, "MultiFishOptions")
        .def(py::init<>())
        .def_readwrite("dataset_dir", &MultiFishOptions::dataset_dir)
        .def_readwrite("output_dir", &MultiFishOptions::output_dir)
        .def_readwrite("max_frames", &MultiFishOptions::max_frames)
        .def_readwrite("sequence_window", &MultiFishOptions::sequence_window)
        .def_readwrite("camera", &MultiFishOptions::camera)
        .def_readwrite("feature_type", &MultiFishOptions::feature_type)
        .def_readwrite("descriptor_type", &MultiFishOptions::descriptor_type)
        .def_readwrite("aliked", &MultiFishOptions::aliked)
        .def_readwrite("fastmap", &MultiFishOptions::fastmap)
        .def_readwrite("prior_pose_init", &MultiFishOptions::prior_pose_init)
        .def_readwrite("prior_only", &MultiFishOptions::prior_only)
        .def_readwrite("fast_long_track_triangulation", &MultiFishOptions::fast_long_track_triangulation)
        .def_readwrite("optimize_rig_extrinsics", &MultiFishOptions::optimize_rig_extrinsics)
        .def_readwrite("dump_pairs_only", &MultiFishOptions::dump_pairs_only)
        .def_readwrite("undistort_only", &MultiFishOptions::undistort_only)
        .def_readwrite("subimage_match_only", &MultiFishOptions::subimage_match_only)
        .def_readwrite("pair_test_only", &MultiFishOptions::pair_test_only)
        .def_readwrite("colmap_matches_dir", &MultiFishOptions::colmap_matches_dir)
        .def_readwrite("lightglue_dir", &MultiFishOptions::lightglue_dir)
        .def_readwrite("max_prior_rotation_angle_deg", &MultiFishOptions::max_prior_rotation_angle_deg)
        .def_readwrite("prior_epipolar_threshold", &MultiFishOptions::prior_epipolar_threshold)
        .def_readwrite("prior_perturb_rot_deg", &MultiFishOptions::prior_perturb_rot_deg)
        .def_readwrite("prior_perturb_trans_m", &MultiFishOptions::prior_perturb_trans_m)
        .def_readwrite("center_match_fraction", &MultiFishOptions::center_match_fraction)
        .def_readwrite("test_frame_a", &MultiFishOptions::test_frame_a)
        .def_readwrite("test_frame_b", &MultiFishOptions::test_frame_b);

    m.def("run_reconstruction", &reconstruct, py::arg("options"),
          "Run the same reconstruction as sparse_reconstruction. Raises RuntimeError on failure.");
    m.def("run_multi_fish", &multiFish, py::arg("options"));
    bindPipeline(m);
}
