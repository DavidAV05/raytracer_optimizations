import argparse
import matplotlib.pyplot as plt
import numpy as np
import os
import pandas as pd

plt.rcParams.update({
    "font.size": 18,
    "axes.titlesize": 22,
    "axes.labelsize": 20,
    "xtick.labelsize": 16,
    "ytick.labelsize": 16,
    "legend.fontsize": 15,
    "legend.title_fontsize": 18,
})


def load_data(files):
    """Load CSV files and combine their results."""

    dataframes = []

    for file in files:
        df = pd.read_csv(file)

        # Get the algorithm name from the first CSV row
        algorithm = df["Algorithm"].iloc[0]

        df["Structure"] = algorithm
        dataframes.append(df)

    return pd.concat(dataframes, ignore_index=True)


def plot_metric(df, metric, ylabel, title):
    """Plot one bar per input file and camera viewpoint."""

    summary = (
        df.groupby(["Camera", "Structure"], sort=False)[metric]
        .mean()
        .reset_index()
    )

    cameras = list(df["Camera"].drop_duplicates())
    structures = list(df["Structure"].drop_duplicates())

    x = np.arange(len(cameras))
    width = 0.8 / len(structures)

    fig, ax = plt.subplots(figsize=(11, 6))

    for i, structure in enumerate(structures):
        values = []

        for camera in cameras:
            result = summary[
                (summary["Camera"] == camera)
                & (summary["Structure"] == structure)
                ][metric]

            values.append(result.iloc[0] if not result.empty else np.nan)

        offset = (i - (len(structures) - 1) / 2) * width

        ax.bar(
            x + offset,
            values,
            width,
            label=structure
        )

    ax.set_xlabel("Camera Viewpoint")
    ax.set_ylabel(ylabel)
    ax.set_title(title)
    ax.set_xticks(x)
    ax.set_xticklabels(cameras)
    ax.legend(title="Algorithm")
    ax.grid(axis="y", linestyle="--", alpha=0.5)

    fig.tight_layout()

    return fig, ax


def main():
    parser = argparse.ArgumentParser(
        description="Compare ray-tracing acceleration structures."
    )

    parser.add_argument(
        "-i", "--input",
        nargs="+",
        required=True,
        help="CSV files containing ray-tracing results."
    )

    parser.add_argument(
        "-o", "--output",
        nargs="?",
        const="",
        default=None,
        help="Save plots as PDFs. Optionally specify an output filename prefix."
    )

    args = parser.parse_args()

    df = load_data(args.input)

    fig_traversal, ax_traversal = plot_metric(
        df,
        "TraversalSteps",
        "Average Traversal Steps",
        "Average Traversal Steps per Camera Viewpoint"
    )

    fig_triangles, ax_triangles = plot_metric(
        df,
        "TriangleTests",
        "Average Triangle Tests",
        "Average Triangle Tests per Camera Viewpoint"
    )

    if args.output is not None:
        prefix = args.output

        if prefix:
            traversal_path = f"{prefix}_traversal_steps.pdf"
            triangles_path = f"{prefix}_triangle_tests.pdf"
        else:
            traversal_path = "traversal_steps.pdf"
            triangles_path = "triangle_tests.pdf"

        fig_traversal.savefig(traversal_path, format="pdf", bbox_inches="tight")
        fig_triangles.savefig(triangles_path, format="pdf", bbox_inches="tight")

        print(f"Saved: {traversal_path}")
        print(f"Saved: {triangles_path}")

    if args.output is None:
        plt.show()


if __name__ == "__main__":
    main()
