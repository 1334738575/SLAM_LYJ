"""Run the reconstruction extension from the configured Python environment."""
import argparse
from pathlib import Path

import SLAM_LYJ_Py as slam


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--output-dir", type=Path, default=Path("tmp"))
    parser.add_argument("--max-images", type=int, default=0)
    parser.add_argument("--no-mesh", action="store_true")
    parser.add_argument("--sequence-only", action="store_true")
    parser.add_argument("--extract-features-only", action="store_true")
    args = parser.parse_args()
    options = slam.ReconstructionOptions()
    options.dataset_dir = str(args.dataset)
    options.output_dir = str(args.output_dir)
    options.max_images = args.max_images
    options.use_mesh = not args.no_mesh
    options.sequence_only = args.sequence_only
    options.extract_features_only = args.extract_features_only
    slam.run_reconstruction(options)


if __name__ == "__main__":
    main()
