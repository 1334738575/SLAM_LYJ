"""Exercise the extension using a temporary two-frame dataset."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

sys.path.insert(0, sys.argv[1])

import numpy as np
import SLAM_LYJ_Py as slam
import example_Py


def make_frames(directory):
    (directory / "cam_0.txt").write_text("fx = 300\nfy = 300\ncx = 160\ncy = 120\n")
    pixels = np.random.default_rng(7).integers(0, 256, (240, 320), dtype=np.uint8)
    for index in range(2):
        (directory / f"rt_{index}.txt").write_text(
            f"1 0 0 {index}\n0 1 0 0\n0 0 1 0\n0 0 0 1\n"
        )
        # OpenCV detects the image format from its signature.
        image = np.roll(pixels, index * 4, axis=1)
        (directory / f"{index}.png").write_bytes(b"P5\n320 240\n255\n" + image.tobytes())


def check_pipeline(directory):
    options = slam.PipelineOptions()
    options.dataset_dir = str(directory)
    options.output_dir = str(directory / "stages")
    options.use_mesh = False
    options.sequence_only = True
    options.feature_type = slam.FeatureBackend.SIFT
    pipeline = slam.Pipeline(options)
    assert pipeline.load_priors() == 2
    result = pipeline.run_stage(slam.PipelineStage.FEATURE_EXTRACTION)
    assert result.ok, result.message
    assert int(result.metrics["frames"]) == 2
    assert int(result.metrics["features"]) > 0
    result = pipeline.run_stages([slam.PipelineStage.PAIR_GENERATION])
    assert result.ok, result.message
    options.max_images = 1
    pipeline.set_options(options)
    assert pipeline.load_priors() == 1
    pipeline.reset()

    config = slam.ReconstructionOptions()
    config.dataset_dir = str(directory)
    config.output_dir = str(directory / "batch")
    config.feature_type = slam.FeatureType.SIFT
    config.extract_features_only = True
    config.use_mesh = False
    slam.run_reconstruction(config)
    frames = slam.read_features(str(directory / "batch/features.txt"))
    assert len(frames) == 2 and frames[0].id == 0
    assert frames[0].keypoints.shape[1] == 2 and frames[0].camera_model == "pinhole"
    config.max_images = -1
    try:
        slam.run_reconstruction(config)
    except ValueError:
        pass
    else:
        raise AssertionError("negative max_images was accepted")


def check_readers(directory):
    matches = directory / "rawmatches.txt"
    matches.write_text("RawMatchTextVersion 2\nPairSize 1\nid1 0 id2 1\nmatchSize 2\n0 1\n2 5\n")
    assert slam.read_matches(str(matches))[0, 1].tolist() == [[0, 1], [2, 5]]
    points = directory / "points.txt"
    points.write_text("1 2 3\n4 5 6\n")
    xyz = slam.read_points(str(points), max_points=1)
    points.unlink()
    assert xyz.dtype == np.float32
    assert xyz.tolist() == [[1, 2, 3]]
    poses = directory / "poses.txt"
    poses.write_text("FrameSize 1\nid 0 R 1 0 0 0 1 0 0 0 1 t 4 5 6\n")
    tcw = slam.read_poses(str(poses))
    assert tcw.shape == (1, 4, 4)
    assert tcw[0, :, 3].tolist() == [4, 5, 6, 1]
    try:
        slam.read_points(str(points))
    except RuntimeError as error:
        assert points.name in str(error)
    else:
        raise AssertionError("missing file was accepted")


if __name__ == "__main__":
    item = example_Py.PyStruct(4)
    assert example_Py.testPtr([item])[0] is item and item.version == 10
    with TemporaryDirectory() as temp:
        root = Path(temp)
        make_frames(root)
        check_pipeline(root)
        check_readers(root)
