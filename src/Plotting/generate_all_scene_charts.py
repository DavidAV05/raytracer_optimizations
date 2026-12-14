#!/usr/bin/env python3
"""Generate the six benchmark figures for all three ray-tracing scenes.

Expected project layout:

  project_root/
    Results/
      basicScene/
        BVH_Median/{summary.csv,shadow_summary.csv,diffuse_summary.csv,ao_summary.csv}
        BVH_SAH/...
        BVH_Wide4/...
        BVH_Midpoint/...
        KDTree/...
        BIH/...
      busyScene/...
      busySceneCoupleStrays/...
    generate_all_scene_charts.py

Outputs (PDF + PNG) and audited source data are written under:
  IMAGES/benchmark_charts/

The script reads summary CSVs only. It never modifies Results/ or the C++ code.
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path
from typing import Dict

import matplotlib
matplotlib.use("Agg")  # Safe for CLion's terminal; no display window required.
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator
import numpy as np
import pandas as pd

ALGORITHMS = [
    "BVH_Median",
    "BVH_SAH",
    "BVH_Wide4",
    "BVH_Midpoint",
    "KDTree",
    "BIH",
]

ALGORITHM_LABELS = [
    "BVH\nMedian",
    "BVH\nSAH",
    "BVH\nWide4",
    "BVH\nMidpoint",
    "kD-Tree",
    "BIH",
]

CAMERAS = ["Front", "Side", "Diagonal"]
CAMERA_COLORS = {
    "Front": "#4C78A8",
    "Side": "#F58518",
    "Diagonal": "#54A24B",
}

# Keep the existing CSV filenames produced by CsvWriter.
RAY_FILES = {
    "Primary Rays": "summary.csv",
    "Shadow Rays": "shadow_summary.csv",
    "Diffuse Bounce Rays": "diffuse_summary.csv",
    "Ambient Occlusion Rays": "ao_summary.csv",
}

SCENES = {
    "basicScene": {
        "title": "Basic Scene",
        "slug": "basic_scene",
    },
    "busyScene": {
        "title": "Busy Scene",
        "slug": "busy_scene",
    },
    "busySceneCoupleStrays": {
        "title": "Busy Scene with Couple Strays",
        "slug": "couple_strays",
    },
}

REQUIRED_COLUMNS = {"Algorithm", "Camera", "AvgTraversalSteps", "AvgTriangleTests"}
METRICS = {
    "traversal": {
        "column": "AvgTraversalSteps",
        "title": "Average Traversal Steps",
        "ylabel": "Average traversal steps per ray",
        "suffix": "avg_traversal_steps",
        "log": False,
    },
    "triangle_tests": {
        "column": "AvgTriangleTests",
        "title": "Average Triangle Intersection Tests",
        "ylabel": "Average triangle intersection tests per ray",
        "suffix": "avg_triangle_tests",
        "log": True,
    },
}


def slugify(value: str) -> str:
    value = value.strip().lower()
    value = re.sub(r"[^a-z0-9]+", "_", value)
    return value.strip("_") or "scene"


def load_and_validate(results_root: Path) -> tuple[pd.DataFrame, list[str]]:
    """Load exactly 3 scenes x 6 algorithms x 4 ray types x 3 cameras."""
    records: list[dict] = []
    seen: set[tuple[str, str, str, str]] = set()

    for scene_folder, scene_info in SCENES.items():
        scene_dir = results_root / scene_folder
        if not scene_dir.is_dir():
            raise FileNotFoundError(f"Missing scene result folder: {scene_dir}")

        for algorithm in ALGORITHMS:
            algorithm_dir = scene_dir / algorithm
            if not algorithm_dir.is_dir():
                raise FileNotFoundError(f"Missing algorithm folder: {algorithm_dir}")

            for ray_label, csv_name in RAY_FILES.items():
                csv_path = algorithm_dir / csv_name
                if not csv_path.is_file():
                    raise FileNotFoundError(f"Missing summary CSV: {csv_path}")

                df = pd.read_csv(csv_path)
                missing = REQUIRED_COLUMNS - set(df.columns)
                if missing:
                    raise ValueError(
                        f"{csv_path} is missing columns: {', '.join(sorted(missing))}"
                    )

                df = df.copy()
                df["Algorithm"] = df["Algorithm"].astype(str).str.strip()
                df["Camera"] = df["Camera"].astype(str).str.strip()

                algorithms_in_file = df["Algorithm"].unique().tolist()
                if algorithms_in_file != [algorithm]:
                    raise ValueError(
                        f"{csv_path}: expected Algorithm='{algorithm}', "
                        f"found {algorithms_in_file}"
                    )

                unknown = sorted(set(df["Camera"].unique()) - set(CAMERAS))
                if unknown:
                    raise ValueError(f"{csv_path}: unknown camera names: {unknown}")

                for camera in CAMERAS:
                    rows = df[df["Camera"] == camera]
                    if len(rows) != 1:
                        raise ValueError(
                            f"{csv_path}: expected exactly one '{camera}' row, "
                            f"found {len(rows)}"
                        )

                    row = rows.iloc[0]
                    key = (scene_folder, algorithm, ray_label, camera)
                    if key in seen:
                        raise ValueError(f"Duplicate data row for {key}")
                    seen.add(key)

                    values = {}
                    for column in ("AvgTraversalSteps", "AvgTriangleTests"):
                        value = pd.to_numeric(pd.Series([row[column]]), errors="raise").iloc[0]
                        value = float(value)
                        if not np.isfinite(value) or value < 0:
                            raise ValueError(
                                f"Invalid {column}={value} in {csv_path}, camera={camera}"
                            )
                        values[column] = value

                    records.append({
                        "SceneFolder": scene_folder,
                        "Scene": scene_info["title"],
                        "Algorithm": algorithm,
                        "Camera": camera,
                        "RayType": ray_label,
                        "AvgTraversalSteps": values["AvgTraversalSteps"],
                        "AvgTriangleTests": values["AvgTriangleTests"],
                        "SourceCSV": str(csv_path),
                    })

    expected = len(SCENES) * len(ALGORITHMS) * len(RAY_FILES) * len(CAMERAS)
    if len(records) != expected or len(seen) != expected:
        raise ValueError(
            f"Expected {expected} unique scene/algorithm/ray/camera rows; "
            f"loaded {len(records)} rows and {len(seen)} unique keys."
        )

    data = pd.DataFrame.from_records(records)
    return data, list(SCENES.keys())


def panel_limits(
        data: pd.DataFrame,
        ray_label: str,
        metric: str,
        logarithmic: bool,
        scene_folder: str,
        metric_key: str,
):
    """Return panel limits, with a readability exception for Basic traversal.

    Normally, a ray-type panel uses one shared range across all scenes.
    Basic Scene traversal is the exception: its values are much smaller than
    those in the two busy scenes, so it gets a scene-local range. Cross-scene
    comparisons should use the dedicated cross-scene charts, not bar heights
    from these per-scene figures.
    """
    use_scene_local_range = (
            scene_folder == "basicScene" and metric_key == "traversal"
    )
    source = data
    if use_scene_local_range:
        source = data[data["SceneFolder"] == scene_folder]

    values = source.loc[source["RayType"] == ray_label, metric].to_numpy(dtype=float)
    if values.size == 0:
        raise ValueError(f"No values found for {ray_label}/{metric}")

    if logarithmic:
        positive = values[values > 0]
        if positive.size != values.size:
            raise ValueError(
                f"Log-scale chart requires positive {metric} means; "
                f"found zero in {ray_label}. Check the source summaries."
            )
        return max(float(positive.min()) * 0.5, 1e-3), float(positive.max()) * 1.35

    return 0.0, max(float(values.max()) * 1.12, 1.0)


def create_scene_chart(
        data: pd.DataFrame,
        scene_folder: str,
        scene_title: str,
        output_path: Path,
        metric_key: str,
) -> None:
    metric_info = METRICS[metric_key]
    metric_column = metric_info["column"]
    logarithmic = metric_info["log"]

    # A slightly more compact canvas combined with larger type keeps text
    # readable when the PDF is included at \textwidth in Overleaf.
    fig, axes = plt.subplots(2, 2, figsize=(13, 8.5))
    axes_flat = axes.flatten()
    x = np.arange(len(ALGORITHMS))
    bar_width = 0.24
    offsets = [-bar_width, 0.0, bar_width]

    scene_data = data[data["SceneFolder"] == scene_folder]

    for ax, ray_label in zip(axes_flat, RAY_FILES.keys()):
        panel = scene_data[scene_data["RayType"] == ray_label]

        for camera_index, camera in enumerate(CAMERAS):
            heights = []
            for algorithm in ALGORITHMS:
                rows = panel[
                    (panel["Algorithm"] == algorithm)
                    & (panel["Camera"] == camera)
                    ]
                if len(rows) != 1:
                    raise ValueError(
                        f"Expected one value for {scene_folder}/{ray_label}/"
                        f"{algorithm}/{camera}, found {len(rows)}"
                    )
                heights.append(float(rows.iloc[0][metric_column]))

            ax.bar(
                x + offsets[camera_index],
                heights,
                width=bar_width,
                color=CAMERA_COLORS[camera],
                label=camera,
                zorder=3,
                )

        ax.set_title(ray_label, fontsize=16, fontweight="bold", pad=11)
        ax.set_xticks(x)
        ax.set_xticklabels(ALGORITHM_LABELS, fontsize=13)
        ax.set_xlabel("Acceleration structure", fontsize=13, labelpad=7)
        ax.set_ylabel(metric_info["ylabel"], fontsize=13, labelpad=8)
        ax.tick_params(axis="y", labelsize=12)
        ax.grid(axis="y", linestyle="--", alpha=0.3, zorder=0)
        ax.set_axisbelow(True)

        # The Basic Scene traversal chart uses its own per-ray-type range
        # because its traversal values are much lower than those of the busy
        # scenes. All other charts keep cross-scene shared limits.
        low, high = panel_limits(
            data, ray_label, metric_column, logarithmic,
            scene_folder, metric_key
        )
        if logarithmic:
            ax.set_yscale("log")
        else:
            ax.yaxis.set_major_locator(MaxNLocator(nbins=5))
        ax.set_ylim(low, high)

    handles, labels = axes_flat[0].get_legend_handles_labels()
    fig.legend(
        handles[:len(CAMERAS)],
        labels[:len(CAMERAS)],
        title="Camera viewpoint",
        title_fontsize=14,
        fontsize=13,
        loc="upper center",
        ncol=3,
        frameon=False,
        bbox_to_anchor=(0.5, 0.945),
    )
    fig.suptitle(
        f"{scene_title} — {metric_info['title']}",
        fontsize=21,
        fontweight="bold",
        y=0.995,
    )
    fig.tight_layout(rect=(0.025, 0.035, 0.99, 0.875), h_pad=2.2, w_pad=1.8)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output_path, format="pdf", bbox_inches="tight")
    fig.savefig(output_path.with_suffix(".png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Generate two benchmark figures for each of the three scenes."
    )
    parser.add_argument(
        "--project-root",
        default=".",
        help="Project root containing Results/ (default: current directory).",
    )
    parser.add_argument(
        "--results-dir",
        default="Results",
        help="Results directory relative to project root (default: Results).",
    )
    parser.add_argument(
        "--output-dir",
        default="IMAGES/benchmark_charts",
        help="Output directory relative to project root (default: IMAGES/benchmark_charts).",
    )
    args = parser.parse_args()

    project_root = Path(args.project_root).expanduser().resolve()
    results_root = (project_root / args.results_dir).resolve()
    output_dir = (project_root / args.output_dir).resolve()

    try:
        print(f"Project root : {project_root}")
        print(f"Results      : {results_root}")
        print(f"Output       : {output_dir}")
        data, _ = load_and_validate(results_root)
        print("\nSOURCE VALIDATION PASSED")
        print(f"Scenes       : {len(SCENES)}")
        print(f"Algorithms   : {len(ALGORITHMS)}")
        print(f"Ray types    : {len(RAY_FILES)}")
        print(f"Cameras      : {len(CAMERAS)}")
        print(f"Unique rows  : {len(data)} / 216")
        print("Missing/duplicate rows: 0")

        # Save exactly the values used by the bar charts, including source file paths.
        output_dir.mkdir(parents=True, exist_ok=True)
        source_data_path = output_dir / "benchmark_chart_source_data.csv"
        data.to_csv(source_data_path, index=False, float_format="%.9f")
        print(f"Source data  : {source_data_path}")

        for scene_folder, scene_info in SCENES.items():
            for metric_key, metric_info in METRICS.items():
                output_name = f"{scene_info['slug']}_{metric_info['suffix']}.pdf"
                output_path = output_dir / output_name
                create_scene_chart(
                    data,
                    scene_folder,
                    scene_info["title"],
                    output_path,
                    metric_key,
                )
                print(f"Created      : {output_path}")
                print(f"Created      : {output_path.with_suffix('.png')}")

        print("\nSUCCESS: all six PDF figures and PNG previews were generated.")
        print("Shared y-axis limits are used across scenes, except Basic Scene traversal.")
        print("Basic Scene traversal uses scene-local limits so its bars remain readable.")
        print("No files under Results/ were modified.")
        return 0

    except Exception as exc:
        print(f"\nERROR: {exc}", file=sys.stderr)
        print("No claim of a complete six-figure run can be made.", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
