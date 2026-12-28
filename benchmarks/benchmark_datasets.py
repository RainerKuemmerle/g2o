#!/usr/bin/env python3
"""Benchmark the linear solvers of g2o on public pose graph datasets.

Downloads the datasets, runs the g2o command line application on each of them,
and writes an overview (overview.md, results.csv) along with plots of the
timings (timings.png) and of the optimized graphs (graphs.png).

Requires matplotlib and a Release build of g2o including the apps, e.g.,
  cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release
  python3 benchmarks/benchmark_datasets.py --g2o build-release/bin/g2o
"""

import argparse
import csv
import math
import os
import re
import statistics
import subprocess
import sys
import tempfile
import urllib.request
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.ticker import LogLocator, NullLocator
from mpl_toolkits.mplot3d.art3d import Line3DCollection

# The datasets as distributed along with SE-Sync, pinned to a commit
URL = (
    "https://raw.githubusercontent.com/david-m-rosen/SE-Sync/"
    "2d09956223447ef08ecf22925b481c19552fb667/data/{}.g2o"
)
DATASETS_2D = (
    "MIT CSAIL intel manhattan kitti_00 kitti_02 kitti_05 city10000 ais2klinik"
)
DATASETS_3D = (
    "smallGrid3D parking-garage sphere2500 sphere_bignoise_vertex3 torus3D "
    "cubicle rim grid3D"
)
DATASETS = DATASETS_2D.split() + DATASETS_3D.split()
# Only on request: grid3D is slow due to the fill-in. About 30% of the information
# matrices of cubicle and rim are not positive definite, i.e., Gauss-Newton fails.
ON_REQUEST = ["grid3D", "cubicle", "rim"]
DEFAULT_DATASETS = [d for d in DATASETS if d not in ON_REQUEST]

# name: (suffix of the algorithm in g2o, color, marker)
SOLVERS = {
    "eigen": ("", "#257de0", "o"),
    "block_eigen": ("_block_eigen", "#f47230", "s"),
    "cholmod": ("_cholmod", "#00b894", "^"),
    "csparse": ("_csparse", "#f2a600", "D"),
    "pcg": ("pcg", "#ee7fac", "v"),
}
DEFAULT_SOLVERS = ["eigen", "block_eigen", "cholmod", "csparse"]

INK, INK_LIGHT, GRID = "#191919", "#666666", "#e4e4e4"


def algorithm(solver, dim):
    block = "3_2" if dim == 2 else "6_3"
    if solver == "pcg":
        return f"gn_pcg{block}"
    return f"gn_fix{block}{SOLVERS[solver][0]}"


def read_graph(filename):
    """Read the positions of the poses and the edges of a .g2o file."""
    positions, edges = {}, []
    dim = 2
    for line in filename.read_text().splitlines():
        tokens = line.split()
        if not tokens:
            continue
        if tokens[0].startswith("VERTEX_"):
            dim = 3 if tokens[0].startswith("VERTEX_SE3") else 2
            positions[int(tokens[1])] = tuple(map(float, tokens[2 : 2 + dim]))
        elif tokens[0].startswith("EDGE_"):
            edges.append((int(tokens[1]), int(tokens[2])))
    return dim, positions, edges


def fetch(name, directory):
    """Download a dataset and add the vertices, if the file only has edges."""
    filename = directory / f"{name}.g2o"
    if filename.exists():
        return filename
    print(f"Downloading {name}")
    with urllib.request.urlopen(URL.format(name), timeout=60) as response:
        text = response.read().decode()
    if "VERTEX_" not in text:
        rows = [line.split() for line in text.splitlines() if line.strip()]
        ids = sorted({int(i) for row in rows for i in row[1:3]})
        is_3d = rows[0][0].startswith("EDGE_SE3")
        tag, pose = ("SE3:QUAT", "0 0 0 0 0 0 1") if is_3d else ("SE2", "0 0 0")
        text = "".join(f"VERTEX_{tag} {i} {pose}\n" for i in ids) + text
    partial = filename.with_suffix(".part")
    partial.write_text(text)
    partial.replace(filename)
    return filename


def run(args, filename, algorithm_name, output):
    """Optimize once, returns the statistics of each iteration or an error."""
    env = dict(os.environ)
    for variable in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
        env[variable] = str(args.threads)
    with tempfile.TemporaryDirectory() as tmp:
        stats = Path(tmp) / "stats.txt"
        # The initial guess is the spanning tree: not each file has a usable one
        command = [args.g2o, "--guess", "-i", args.iterations, "--stats", stats]
        command += ["--solver", algorithm_name, "-o", output, filename]
        try:
            process = subprocess.run(
                list(map(str, command)),
                check=False,
                env=env,
                capture_output=True,
                text=True,
                timeout=args.timeout,
            )
        except subprocess.TimeoutExpired:
            return None, "timeout"
        if process.returncode != 0 or not stats.exists():
            print(process.stderr[-500:], file=sys.stderr)
            return None, "failed"
        if "Cholesky failed" in process.stderr:
            return None, "solver failed"
        rows = [
            {k: float(v) for k, v in re.findall(r"(\w+)= (\S+)", line)}
            for line in stats.read_text().splitlines()
        ]
    rows = [row for row in rows if row["iteration"] >= 0]
    if not rows or not math.isfinite(rows[-1]["chi2"]):
        return None, "diverged"
    return rows, ""


def benchmark(args, files, graph_dir):
    samples, errors = {}, {}
    # Repeat the whole set, such that a disturbance does not hit all the runs of
    # one solver
    for repetition in range(args.repeat):
        for name, filename in files.items():
            dim = 2 if name in DATASETS_2D.split() else 3
            for solver in args.solvers:
                key = (name, solver)
                if key in errors:
                    continue
                print(f"[{repetition + 1}/{args.repeat}] {name} {solver}", flush=True)
                output = graph_dir / f"{name}_{solver}.g2o"
                rows, error = run(args, filename, algorithm(solver, dim), output)
                if error:
                    print(f"  {error}")
                    errors[key] = error
                    samples.pop(key, None)
                else:
                    samples.setdefault(key, []).append(rows)

    results = []
    for name in files:
        for solver in args.solvers:
            key = (name, solver)
            result = {"dataset": name, "solver": solver, "error": errors.get(key, "")}
            if key in samples:
                runs = samples[key]
                times = [sum(row["timeIteration"] for row in rows) for rows in runs]
                linear = [sum(row["timeLinearSolver"] for row in rows) for rows in runs]
                last = runs[0][-1]
                result.update(
                    vertices=int(last["numVertices"]),
                    edges=int(last["numEdges"]),
                    iterations=len(runs[0]),
                    time=statistics.median(times),
                    time_min=min(times),
                    time_max=max(times),
                    time_linear_solver=statistics.median(linear),
                    chi2=last["chi2"],
                )
            results.append(result)
    return results


def write_overview(args, results, output):
    fields = "dataset solver vertices edges iterations time time_min time_max"
    fields = fields.split() + ["time_linear_solver", "chi2", "error"]
    with open(output / "results.csv", "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(results)

    caption = (
        f"Time in ms for {args.iterations} iterations of Gauss-Newton, "
        f"median of {args.repeat} runs, {args.threads} thread(s)."
    )
    lines = [
        caption,
        "",
        "| Dataset | Vertices | Edges | " + " | ".join(args.solvers) + " | chi2 |",
        "| --- |" + " ---: |" * (len(args.solvers) + 3),
    ]
    for name in args.datasets:
        rows = {r["solver"]: r for r in results if r["dataset"] == name}
        valid = [r for r in rows.values() if not r["error"]]
        best = min((r["time"] for r in valid), default=None)
        cells = []
        for solver in args.solvers:
            row = rows[solver]
            cell = row["error"] or f"{row['time'] * 1e3:.1f}"
            cells.append(f"**{cell}**" if row.get("time") == best and valid else cell)
        chi2 = [r["chi2"] for r in valid]
        chi2_text = f"{chi2[0]:g}" if chi2 else "-"
        # Each solver solves the same linear systems
        if chi2 and max(chi2) - min(chi2) > 1e-3 * abs(min(chi2)):
            chi2_text = f"{min(chi2):g} to {max(chi2):g} (differs)"
        size = [f"{valid[0][k]}" if valid else "-" for k in ("vertices", "edges")]
        lines.append("| " + " | ".join([name, *size, *cells, chi2_text]) + " |")
    text = "\n".join(lines) + "\n"
    (output / "overview.md").write_text(text)
    print("\n" + text)


def plot_timings(args, results, filename):
    names = [
        n
        for n in args.datasets
        if any(r["dataset"] == n and not r["error"] for r in results)
    ]
    # slowest dataset at the bottom
    names.sort(
        key=lambda n: (
            -min(r["time"] for r in results if r["dataset"] == n and not r["error"])
        )
    )
    fig, ax = plt.subplots(figsize=(9, 1.6 + 0.38 * len(names)), layout="constrained")
    for i, name in enumerate(names):
        times = [
            r["time"] * 1e3 for r in results if r["dataset"] == name and not r["error"]
        ]
        ax.plot([min(times), max(times)], [i, i], color=GRID, lw=2, zorder=1)
    for solver in args.solvers:
        rows = [r for r in results if r["solver"] == solver and not r["error"]]
        _, color, marker = SOLVERS[solver]
        x = [r["time"] * 1e3 for r in rows]
        y = [names.index(r["dataset"]) for r in rows]
        ax.scatter(
            x,
            y,
            s=64,
            color=color,
            marker=marker,
            edgecolor="white",
            label=solver,
            zorder=3,
        )
    ax.set_xscale("log")
    ax.xaxis.set_major_locator(LogLocator(subs=(1, 2, 5)))
    ax.xaxis.set_minor_locator(NullLocator())
    ax.xaxis.set_major_formatter(lambda value, _: f"{value:,g}")
    ax.set_yticks(range(len(names)), names)
    ax.set_ylim(-0.6, len(names) - 0.4)
    ax.set_xlabel(
        f"Time for {args.iterations} iterations [ms], log scale", color=INK_LIGHT
    )
    ax.grid(axis="x", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    ax.tick_params(length=0, colors=INK_LIGHT)
    ax.spines[:].set_visible(False)
    fig.suptitle(
        "Gauss-Newton on pose graphs by linear solver", x=0.01, ha="left", color=INK
    )
    fig.legend(
        loc="outside upper right",
        ncols=len(args.solvers),
        frameon=False,
        labelcolor=INK,
    )
    fig.savefig(filename, dpi=150)
    plt.close(fig)


def plot_graphs(args, results, graph_dir, filename):
    best = {}
    for r in results:
        if (
            not r["error"]
            and r["chi2"] < best.get(r["dataset"], {"chi2": math.inf})["chi2"]
        ):
            best[r["dataset"]] = r
    if not best:
        return
    columns = min(4, len(best))
    rows = math.ceil(len(best) / columns)
    fig = plt.figure(figsize=(3.2 * columns, 3.4 * rows), layout="constrained")
    for i, (name, result) in enumerate(best.items()):
        dim, positions, edges = read_graph(graph_dir / f"{name}_{result['solver']}.g2o")
        ax = fig.add_subplot(
            rows, columns, i + 1, projection="3d" if dim == 3 else None
        )
        collection = Line3DCollection if dim == 3 else LineCollection
        segments = {True: [], False: []}
        for a, b in edges:
            segments[abs(a - b) == 1].append((positions[a], positions[b]))
        ax.add_collection(
            collection(segments[False], colors="#f47230", lw=0.4, alpha=0.5)
        )
        ax.add_collection(collection(segments[True], colors="#257de0", lw=0.7))
        limits = [(min(c), max(c)) for c in zip(*positions.values())]
        ax.set_xlim(*limits[0])
        ax.set_ylim(*limits[1])
        if dim == 3:
            ax.set_zlim(*limits[2])
        ax.set_aspect("equal")
        ax.axis("off")
        ax.set_title(
            f"{name}\n{result['vertices']:,} poses, {result['edges']:,} edges",
            fontsize=9,
            color=INK,
        )
    handles = [
        plt.Line2D([], [], color="#257de0", lw=2, label="consecutive poses"),
        plt.Line2D(
            [], [], color="#f47230", lw=2, label="other edges, e.g., loop closures"
        ),
    ]
    fig.legend(
        handles=handles,
        loc="outside upper left",
        ncols=2,
        frameon=False,
        labelcolor=INK,
    )
    fig.savefig(filename, dpi=150)
    plt.close(fig)


def check_build_type(g2o):
    cache = g2o.resolve().parent.parent / "CMakeCache.txt"
    if cache.exists():
        match = re.search(
            r"^CMAKE_BUILD_TYPE:\w+=(.*)$", cache.read_text(), re.MULTILINE
        )
        if match and match[1] not in ("Release", "RelWithDebInfo"):
            print(
                f"WARNING: timings of a {match[1] or 'default'} build are not meaningful"
            )


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    add = parser.add_argument
    add(
        "--g2o",
        type=Path,
        default=Path("build/bin/g2o"),
        help="g2o binary (default: %(default)s)",
    )
    add(
        "--output",
        type=Path,
        help="output directory (default: benchmark_datasets in the build)",
    )
    add(
        "--datasets",
        nargs="+",
        choices=DATASETS,
        default=DEFAULT_DATASETS,
        metavar="NAME",
        help="any of "
        + ", ".join(DATASETS)
        + " (default: all except "
        + ", ".join(ON_REQUEST)
        + ")",
    )
    add(
        "--solvers",
        nargs="+",
        choices=SOLVERS,
        default=DEFAULT_SOLVERS,
        metavar="NAME",
        help="any of " + ", ".join(SOLVERS) + " (default: all except pcg)",
    )
    add("--iterations", type=int, default=10, help="default: %(default)s")
    add("--repeat", type=int, default=3, help="runs per solver (default: %(default)s)")
    add("--threads", type=int, default=1, help="default: %(default)s")
    add(
        "--timeout",
        type=float,
        default=60,
        help="seconds per run (default: %(default)s)",
    )
    args = parser.parse_args()
    if min(args.iterations, args.repeat, args.threads) < 1:
        parser.error("iterations, repeat and threads must be positive")
    if not args.g2o.is_file():
        parser.error(f"{args.g2o} does not exist, build g2o or use --g2o")
    args.g2o = args.g2o.resolve()
    check_build_type(args.g2o)

    output = args.output or args.g2o.parent.parent / "benchmark_datasets"
    data_dir, graph_dir = output / "data", output / "graphs"
    for directory in (data_dir, graph_dir):
        directory.mkdir(parents=True, exist_ok=True)

    files = {name: fetch(name, data_dir) for name in args.datasets}
    results = benchmark(args, files, graph_dir)
    write_overview(args, results, output)
    if all(r["error"] for r in results):
        sys.exit("No run succeeded")
    plot_timings(args, results, output / "timings.png")
    plot_graphs(args, results, graph_dir, output / "graphs.png")
    print(f"Results are in {output}")


if __name__ == "__main__":
    main()
