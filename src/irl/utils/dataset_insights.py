import re
from collections import Counter
from pathlib import Path

import numpy


def _scenario_name_from_parquet_path(parquet_file):
    path = Path(parquet_file)
    name = path.name
    for suffix in ("_ConnCompGraph.parquet", "_ConnCompGraph.csv", ".parquet", ".csv"):
        if name.endswith(suffix):
            return name[: -len(suffix)]
    return path.stem


def _count_corridors_from_dataframe(conncomp_df):
    corridor_pattern = re.compile(r"^Corridor_\d+$")
    return sum(1 for column in conncomp_df.columns if corridor_pattern.match(str(column)))


def _summarize_corridor_counts(scenario_records):
    def _summary(counts):
        if not counts:
            return {
                "count": 0,
                "mean": 0.0,
                "median": 0.0,
                "min": None,
                "max": None,
                "distribution": {},
            }

        distribution = {int(key): int(value) for key, value in sorted(Counter(counts).items())}
        return {
            "count": len(counts),
            "mean": float(numpy.mean(counts)),
            "median": float(numpy.median(counts)),
            "min": int(min(counts)),
            "max": int(max(counts)),
            "distribution": distribution,
        }

    correct_counts = [record["corridor_count"] for record in scenario_records if record.get("is_correct") is True]
    wrong_counts = [record["corridor_count"] for record in scenario_records if record.get("is_correct") is False]
    skipped_count = sum(1 for record in scenario_records if record.get("is_correct") is None)

    return {
        "total_evaluated": len(scenario_records),
        "skipped": skipped_count,
        "correct": _summary(correct_counts),
        "wrong": _summary(wrong_counts),
    }


def _format_corridor_summary(summary):
    def _format_section(title, data):
        distribution = ", ".join(f"{corridors}: {count}" for corridors, count in data["distribution"].items()) or "-"
        return (
            f"{title}: count={data['count']}, mean={data['mean']:.2f}, median={data['median']:.2f}, "
            f"min={data['min']}, max={data['max']}, distribution={{ {distribution} }}"
        )

    return "\n".join(
        [
            f"Total evaluated scenarios: {summary['total_evaluated']}",
            f"Skipped scenarios: {summary['skipped']}",
            _format_section("Correct scenarios", summary["correct"]),
            _format_section("Wrong scenarios", summary["wrong"]),
        ]
    )
