#!/usr/bin/env python3
"""Render stage-test validation JSON files into a standalone HTML or Markdown report.

Supports:
  - A single JSON file containing {"stages": [...]} or {"results": [...]} or a stage dict
  - Multiple JSON files (or a directory of *.json files), one per stage or test suite

Generates:
  - Overall pass/fail summary table
  - Per-stage metric breakdown table
  - Visual plots (pass/fail distribution & per-stage duration/metric charts via matplotlib)
"""

import argparse
import base64
import html
import io
import json
from pathlib import Path
from typing import Any, Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def _load_records(inputs: List[Path]) -> List[Dict[str, Any]]:
    files: List[Path] = []
    for p in inputs:
        if p.is_dir():
            files.extend(sorted(p.glob("*.json")))
        elif p.exists():
            files.append(p)
        else:
            raise FileNotFoundError(f"Input path does not exist: {p}")

    if not files:
        raise FileNotFoundError("No JSON files found to render.")

    records: List[Dict[str, Any]] = []
    for fp in files:
        data = json.loads(fp.read_text(encoding="utf-8"))
        if isinstance(data, list):
            for idx, item in enumerate(data):
                records.append(_normalize_record(item, f"{fp.stem}_{idx}"))
        elif isinstance(data, dict):
            if "stages" in data and isinstance(data["stages"], list):
                for idx, item in enumerate(data["stages"]):
                    records.append(_normalize_record(item, f"{fp.stem}_{idx}"))
            elif "results" in data and isinstance(data["results"], list):
                for idx, item in enumerate(data["results"]):
                    records.append(_normalize_record(item, f"{fp.stem}_{idx}"))
            else:
                records.append(_normalize_record(data, fp.stem))
    return records


def _normalize_record(item: Dict[str, Any], fallback_name: str) -> Dict[str, Any]:
    name = str(item.get("stage") or item.get("name") or item.get("id") or fallback_name)
    raw_status = item.get("passed")
    if raw_status is None and "status" in item:
        status_str = str(item["status"]).strip().upper()
        passed = status_str in ("PASS", "PASSED", "OK", "TRUE", "1")
    else:
        passed = bool(raw_status)

    duration = item.get("duration_s", item.get("elapsed_s", item.get("time_s")))
    metrics = dict(item.get("metrics") or {})
    for k, v in item.items():
        if k not in ("stage", "name", "id", "passed", "status", "duration_s", "elapsed_s", "time_s", "metrics", "checks", "notes", "error"):
            if isinstance(v, (int, float, bool, str)):
                metrics[k] = v

    return {
        "name": name,
        "passed": passed,
        "status_label": "PASS" if passed else "FAIL",
        "duration_s": float(duration) if isinstance(duration, (int, float)) else None,
        "metrics": metrics,
        "notes": str(item.get("notes") or item.get("error") or ""),
    }


def _plot_charts(records: List[Dict[str, Any]], plot_dir: Path | None) -> Dict[str, bytes]:
    charts: Dict[str, bytes] = {}
    names = [r["name"] for r in records]
    pass_count = sum(1 for r in records if r["passed"])
    fail_count = len(records) - pass_count

    # 1. Overall Pass / Fail summary + Duration chart
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2), dpi=130)

    axes[0].bar(["PASS", "FAIL"], [pass_count, fail_count], color=["#2e8b57", "#c93b3b"], width=0.5)
    axes[0].set_title("Stage Pass / Fail Summary")
    axes[0].set_ylabel("Count")
    axes[0].grid(axis="y", alpha=0.25)
    for idx, val in enumerate([pass_count, fail_count]):
        axes[0].text(idx, val + 0.05, str(val), ha="center", va="bottom", fontweight="bold")

    durations = [r["duration_s"] if r["duration_s"] is not None else 0.0 for r in records]
    colors = ["#2e8b57" if r["passed"] else "#c93b3b" for r in records]
    y_pos = list(range(len(names)))
    axes[1].barh(y_pos, durations, color=colors)
    axes[1].set_yticks(y_pos)
    axes[1].set_yticklabels(names, fontsize=8)
    axes[1].invert_yaxis()
    axes[1].set_xlabel("Duration (s)")
    axes[1].set_title("Per-Stage Execution Time")
    axes[1].grid(axis="x", alpha=0.25)

    plt.tight_layout()
    buf = io.BytesIO()
    fig.savefig(buf, format="png")
    plt.close(fig)
    charts["summary"] = buf.getvalue()

    # 2. Primary numeric metrics across stages (if numeric metrics exist)
    numeric_keys: List[str] = []
    for r in records:
        for k, v in r["metrics"].items():
            if isinstance(v, (int, float)) and not isinstance(v, bool) and k not in numeric_keys:
                numeric_keys.append(k)
    numeric_keys = numeric_keys[:3]

    if numeric_keys:
        fig2, ax = plt.subplots(figsize=(10, 4.0), dpi=130)
        x = list(range(len(names)))
        width = 0.75 / len(numeric_keys)
        for idx, mkey in enumerate(numeric_keys):
            vals = [
                float(r["metrics"][mkey]) if isinstance(r["metrics"].get(mkey), (int, float)) and not isinstance(r["metrics"].get(mkey), bool) else 0.0
                for r in records
            ]
            offsets = [xi + (idx - (len(numeric_keys) - 1) / 2.0) * width for xi in x]
            ax.bar(offsets, vals, width=width, label=mkey)
        ax.set_xticks(x)
        ax.set_xticklabels(names, rotation=20, ha="right", fontsize=8)
        ax.set_title("Per-Stage Metrics Comparison")
        ax.legend(fontsize=8)
        ax.grid(axis="y", alpha=0.25)
        plt.tight_layout()
        buf2 = io.BytesIO()
        fig2.savefig(buf2, format="png")
        plt.close(fig2)
        charts["metrics"] = buf2.getvalue()

    if plot_dir is not None:
        plot_dir.mkdir(parents=True, exist_ok=True)
        for key, png_bytes in charts.items():
            (plot_dir / f"report_{key}.png").write_bytes(png_bytes)

    return charts


def _render_html(records: List[Dict[str, Any]], charts: Dict[str, bytes], title: str) -> str:
    total = len(records)
    passed = sum(1 for r in records if r["passed"])
    rows_html = []
    metric_keys: List[str] = []
    for r in records:
        for k in r["metrics"]:
            if k not in metric_keys:
                metric_keys.append(k)

    for r in records:
        badge_cls = "pass" if r["passed"] else "fail"
        dur = f"{r['duration_s']:.2f}s" if r["duration_s"] is not None else "—"
        metric_cells = "".join(
            f"<td>{html.escape(str(r['metrics'].get(k, '—')))}</td>" for k in metric_keys
        )
        rows_html.append(
            f"<tr><td>{html.escape(r['name'])}</td>"
            f"<td><span class='badge {badge_cls}'>{r['status_label']}</span></td>"
            f"<td>{dur}</td>{metric_cells}"
            f"<td>{html.escape(r['notes'] or '—')}</td></tr>"
        )

    metric_headers = "".join(f"<th>{html.escape(k)}</th>" for k in metric_keys)
    imgs_html = "".join(
        f"<div class='chart'><img src='data:image/png;base64,{base64.b64encode(png).decode('ascii')}' alt='{k} plot'/></div>"
        for k, png in charts.items()
    )

    return f"""<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8"/>
  <title>{html.escape(title)}</title>
  <style>
    body {{ font-family: system-ui, -apple-system, sans-serif; margin: 28px auto; max-width: 1120px; color: #1b1f23; background: #fafbfc; }}
    h1 {{ margin-bottom: 6px; }}
    .summary {{ margin: 12px 0 22px; font-size: 1.05rem; }}
    table {{ border-collapse: collapse; width: 100%; background: #fff; box-shadow: 0 1px 3px rgba(0,0,0,0.08); }}
    th, td {{ border: 1px solid #dfe2e5; padding: 8px 10px; text-align: left; font-size: 0.92rem; }}
    th {{ background: #f1f4f8; }}
    .badge {{ padding: 2px 8px; border-radius: 4px; font-weight: 600; font-size: 0.82rem; color: #fff; }}
    .badge.pass {{ background: #2e8b57; }}
    .badge.fail {{ background: #c93b3b; }}
    .chart {{ margin-top: 24px; background: #fff; padding: 12px; border: 1px solid #dfe2e5; }}
    img {{ max-width: 100%; height: auto; display: block; margin: auto; }}
  </style>
</head>
<body>
  <h1>{html.escape(title)}</h1>
  <div class="summary"><strong>Total Passed:</strong> {passed} / {total}</div>
  <table>
    <thead>
      <tr><th>Stage</th><th>Status</th><th>Duration</th>{metric_headers}<th>Notes</th></tr>
    </thead>
    <tbody>
      {"".join(rows_html)}
    </tbody>
  </table>
  {imgs_html}
</body>
</html>
"""


def _render_markdown(records: List[Dict[str, Any]], plot_dir: Path, title: str) -> str:
    total = len(records)
    passed = sum(1 for r in records if r["passed"])
    metric_keys: List[str] = []
    for r in records:
        for k in r["metrics"]:
            if k not in metric_keys:
                metric_keys.append(k)

    lines = [
        f"# {title}",
        "",
        f"**Total Passed:** {passed} / {total}",
        "",
        "## Pass / Fail & Per-Stage Metrics",
        "",
    ]
    headers = ["Stage", "Status", "Duration"] + metric_keys + ["Notes"]
    lines.append("| " + " | ".join(headers) + " |")
    lines.append("| " + " | ".join("---" for _ in headers) + " |")
    for r in records:
        dur = f"{r['duration_s']:.2f}s" if r["duration_s"] is not None else "—"
        vals = [str(r["metrics"].get(k, "—")) for k in metric_keys]
        row = [r["name"], r["status_label"], dur] + vals + [r["notes"] or "—"]
        lines.append("| " + " | ".join(row) + " |")

    lines.append("")
    lines.append("## Plots")
    lines.append("")
    for png in sorted(plot_dir.glob("report_*.png")):
        lines.append(f"![{png.stem}]({png.name})")
    lines.append("")
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Render IGVC stage JSON results into HTML or Markdown with plots.")
    parser.add_argument("--input", "-i", nargs="+", type=Path, required=True, help="JSON file(s) or directory")
    parser.add_argument("--output", "-o", type=Path, required=True, help="Output .html or .md path")
    parser.add_argument("--format", "-f", choices=("html", "md", "auto"), default="auto", help="Output format")
    parser.add_argument("--title", default="IGVC Rover Stage Validation Report", help="Report heading")
    args = parser.parse_args()

    fmt = args.format
    if fmt == "auto":
        fmt = "md" if args.output.suffix.lower() in (".md", ".markdown") else "html"

    records = _load_records(args.input)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    plot_dir = args.output.parent if fmt == "md" else None
    charts = _plot_charts(records, plot_dir=plot_dir)

    if fmt == "md":
        content = _render_markdown(records, plot_dir=args.output.parent, title=args.title)
    else:
        content = _render_html(records, charts=charts, title=args.title)

    args.output.write_text(content, encoding="utf-8")
    print(f"Rendered {len(records)} stage record(s) -> {args.output}")


if __name__ == "__main__":
    main()
