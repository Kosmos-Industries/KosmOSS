from itertools import pairwise

import numpy as np
import pandas as pd
import pytest

from viz import mission_dashboard as md


def make_telemetry(n: int = 60) -> pd.DataFrame:
    t = np.linspace(0.0, 3000.0, n)
    states = (
        ["Detumbling"] * 10
        + ["Nominal Operation"] * 20
        + ["Maneuvering"] * 25
        + ["Emergency"] * (n - 55)
    )
    angle = t / 900.0
    data = {
        "UTC Time": [f"2024-03-01T23:10:{i % 60:02d}.500000000 UTC" for i in range(n)],
        "Time (s)": t,
        "Longitude (deg)": np.linspace(-170, 170, n),
        "Latitude (deg)": np.linspace(-60, 60, n),
        "Altitude (km)": np.linspace(400, 0, n),
        "Current State": states,
        "Energy Error": np.linspace(0, 1e-3, n),
        "Angular Momentum Error": np.linspace(0, 1e-4, n),
        "Time Since State Change (s)": np.zeros(n),
    }
    for i, axis in enumerate("XYZ"):
        data[f"Position {axis} (km)"] = 6800 * np.cos(angle + i)
        data[f"Velocity {axis} (km/s)"] = 7.5 * np.sin(angle + i)
        data[f"Angular Velocity {axis} (rad/s)"] = np.full(n, 0.01 * (i + 1))
        data[f"Control Torque {axis} (N⋅m)"] = np.zeros(n)
        data[f"Thrust {axis} (N)"] = np.zeros(n)
    for axis, value in zip("WXYZ", [1.0, 0.0, 0.0, 0.0], strict=True):
        data[f"Quaternion {axis}"] = np.full(n, value)
    return pd.DataFrame(data)


def test_mode_spans_are_contiguous_and_ordered():
    df = md.add_derived_columns(make_telemetry())
    spans = md.mode_spans(df)
    assert [s.mode for s in spans] == [
        "Detumbling",
        "Nominal Operation",
        "Maneuvering",
        "Emergency",
    ]
    for prev, nxt in pairwise(spans):
        assert prev.end_min == pytest.approx(nxt.start_min)
    assert spans[-1].end_min == pytest.approx(50.0)


def test_summary_detects_impact_and_detumble():
    df = md.add_derived_columns(make_telemetry())
    summary = md.summarize(df)
    assert summary.impact
    assert summary.final_mode == "Emergency"
    assert summary.peak_thrust_n == 0
    assert summary.detumble_s == pytest.approx(df.loc[10, "Time (s)"])
    assert summary.start_utc == "2024-03-01 23:10:00 UTC"


def test_format_duration():
    assert md.format_duration(59.6) == "1m 00s"
    assert md.format_duration(3725) == "1h 02m 05s"


def test_load_reports_missing_columns(tmp_path):
    path = tmp_path / "telemetry.csv"
    make_telemetry().drop(columns=["Altitude (km)"]).to_csv(path, index=False)
    with pytest.raises(ValueError, match="Altitude"):
        md.load_telemetry(path)


def test_load_reports_missing_file(tmp_path):
    with pytest.raises(FileNotFoundError, match="cargo run"):
        md.load_telemetry(tmp_path / "nope.csv")


def test_dashboard_renders_standalone_html(tmp_path):
    csv_path = tmp_path / "telemetry.csv"
    out_path = tmp_path / "dashboard.html"
    make_telemetry().to_csv(csv_path, index=False)

    md.main(["--csv", str(csv_path), "--out", str(out_path)])

    page = out_path.read_text(encoding="utf-8")
    assert page.startswith("<!DOCTYPE html>")
    assert "PlotlyGeoAssets" in page  # world map embedded for offline use
    for fig_id in ["timeline", "ground_track", "orbit_3d", "altitude", "torque"]:
        assert f'id="{fig_id}"' in page
    assert "No burns were executed" in page
    assert "Ground impact" in page


def test_plotly_loads_before_any_chart_when_burns_present(tmp_path):
    df = make_telemetry()
    df.loc[35:40, "Thrust X (N)"] = 50.0
    csv_path = tmp_path / "telemetry.csv"
    out_path = tmp_path / "dashboard.html"
    df.to_csv(csv_path, index=False)

    md.main(["--csv", str(csv_path), "--out", str(out_path)])

    page = out_path.read_text(encoding="utf-8")
    head, body = page.split("</head>", 1)
    assert "plotly.js" in head and "plotly.js" not in body
    assert 'id="thrust"' in body
    assert "No burns were executed" not in body
