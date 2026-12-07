#!/usr/bin/env python3
"""Build an interactive, self-contained HTML mission dashboard from KosmOSS telemetry.

Usage:
    python -m viz.mission_dashboard [--csv output/simulation_data.csv]
                                    [--out output/mission_dashboard.html] [--open]
"""

from __future__ import annotations

import argparse
import html
import json
import webbrowser
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pandas as pd
import plotly
import plotly.graph_objects as go

PROJECT_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CSV = PROJECT_ROOT / "output" / "simulation_data.csv"
DEFAULT_OUT = PROJECT_ROOT / "output" / "mission_dashboard.html"
# Vendored world map so the ground track renders offline (see assets/LICENSE-sane-topojson).
WORLD_TOPOJSON = Path(__file__).resolve().parent / "assets" / "world_110m.json"

EARTH_RADIUS_KM = 6378.137
# Must match `FsmConfig::default()` in src/fsm/state_machine.rs.
STABLE_RATE_DEG_S = np.rad2deg(0.01)
EMERGENCY_RATE_DEG_S = np.rad2deg(0.5)
MAX_TORQUE_NM = 1.0

# --- Theme ----------------------------------------------------------------------------
# Dark mission-control theme. Palette validated for CVD separation on the #191919 surface.
SURFACE = "#191919"
PAGE = "#0b0b0b"
INK = "#efefef"
INK_2 = "#9c9c9c"
GRID = "#303030"
AXIS = "#474747"
SERIES = ["#338ced", "#e76624", "#00a888", "#d28e05", "#9887ef"]
CRITICAL = "#dc3c3d"
WARNING = "#fbb315"
GOOD = "#0aac23"
FONT = 'system-ui, -apple-system, "Segoe UI", sans-serif'

# Operational modes in lifecycle order -> colour. Emergency uses the reserved status colour
# and is always paired with an icon + label.
MODES = {
    "Safe Mode": SERIES[0],
    "Detumbling": SERIES[1],
    "Nominal Operation": SERIES[2],
    "Maneuver Preparation": SERIES[3],
    "Maneuvering": SERIES[4],
    "Emergency": CRITICAL,
}

COL = {
    "t": "Time (s)",
    "utc": "UTC Time",
    "lon": "Longitude (deg)",
    "lat": "Latitude (deg)",
    "alt": "Altitude (km)",
    "state": "Current State",
    "e_err": "Energy Error",
    "h_err": "Angular Momentum Error",
}
POS = [f"Position {a} (km)" for a in "XYZ"]
VEL = [f"Velocity {a} (km/s)" for a in "XYZ"]
QUAT = [f"Quaternion {a}" for a in "WXYZ"]
RATE = [f"Angular Velocity {a} (rad/s)" for a in "XYZ"]
TORQUE = [f"Control Torque {a} (N⋅m)" for a in "XYZ"]
THRUST = [f"Thrust {a} (N)" for a in "XYZ"]
REQUIRED_COLUMNS = [
    *COL.values(),
    *POS,
    *VEL,
    *QUAT,
    *RATE,
    *TORQUE,
    *THRUST,
]


# --- Data -----------------------------------------------------------------------------
def load_telemetry(path: Path) -> pd.DataFrame:
    """Read the simulator CSV and add derived columns used by the dashboard."""
    if not path.exists():
        raise FileNotFoundError(
            f"Telemetry not found at {path}. Run the simulation first: cargo run --release"
        )
    df = pd.read_csv(path)
    missing = sorted(set(REQUIRED_COLUMNS) - set(df.columns))
    if missing:
        raise ValueError(f"Telemetry is missing columns: {', '.join(missing)}")
    return add_derived_columns(df)


def add_derived_columns(df: pd.DataFrame) -> pd.DataFrame:
    df = df.sort_values(COL["t"]).reset_index(drop=True)
    df["met_min"] = df[COL["t"]] / 60.0
    df["speed_kms"] = np.linalg.norm(df[VEL].to_numpy(), axis=1)
    df["rate_deg_s"] = np.rad2deg(np.linalg.norm(df[RATE].to_numpy(), axis=1))
    df["torque_nm"] = np.linalg.norm(df[TORQUE].to_numpy(), axis=1)
    df["thrust_n"] = np.linalg.norm(df[THRUST].to_numpy(), axis=1)
    return df


@dataclass(frozen=True)
class ModeSpan:
    mode: str
    start_min: float
    end_min: float


def mode_spans(df: pd.DataFrame) -> list[ModeSpan]:
    """Contiguous runs of the same FSM mode; each run ends where the next begins."""
    states = df[COL["state"]].to_numpy()
    times = df["met_min"].to_numpy()
    if len(states) == 0:
        return []
    starts = np.flatnonzero(np.r_[True, states[1:] != states[:-1]])
    spans = []
    for i, start in enumerate(starts):
        end = times[starts[i + 1]] if i + 1 < len(starts) else times[-1]
        spans.append(ModeSpan(str(states[start]), float(times[start]), float(end)))
    return spans


@dataclass(frozen=True)
class Summary:
    start_utc: str
    end_utc: str
    duration_s: float
    max_alt_km: float
    final_alt_km: float
    peak_rate_deg_s: float
    detumble_s: float | None
    peak_thrust_n: float
    samples: int
    impact: bool
    final_mode: str


def summarize(df: pd.DataFrame) -> Summary:
    nominal = df.loc[df[COL["state"]] == "Nominal Operation", COL["t"]]
    final_alt = float(df[COL["alt"]].iloc[-1])
    return Summary(
        start_utc=format_utc(df[COL["utc"]].iloc[0]),
        end_utc=format_utc(df[COL["utc"]].iloc[-1]),
        duration_s=float(df[COL["t"]].iloc[-1] - df[COL["t"]].iloc[0]),
        max_alt_km=float(df[COL["alt"]].max()),
        final_alt_km=final_alt,
        peak_rate_deg_s=float(df["rate_deg_s"].max()),
        detumble_s=float(nominal.iloc[0]) if not nominal.empty else None,
        peak_thrust_n=float(df["thrust_n"].max()),
        samples=len(df),
        impact=final_alt <= 1.0,
        final_mode=str(df[COL["state"]].iloc[-1]),
    )


def format_utc(value: str) -> str:
    """Trim hifitime's nanosecond timestamps (``2024-03-01T23:58:40.710000000 UTC``) to
    whole seconds."""
    stamp = pd.Timestamp(str(value).removesuffix(" UTC"))
    return stamp.strftime("%Y-%m-%d %H:%M:%S UTC")


def format_duration(seconds: float) -> str:
    seconds = round(seconds)
    h, rem = divmod(seconds, 3600)
    m, s = divmod(rem, 60)
    return f"{h}h {m:02d}m {s:02d}s" if h else f"{m}m {s:02d}s"


# --- Figures --------------------------------------------------------------------------
def _axis(title: str = "", **kw) -> dict:
    return dict(
        title=dict(text=title, font=dict(size=12, color=INK_2)),
        gridcolor=GRID,
        zerolinecolor=AXIS,
        linecolor=AXIS,
        tickfont=dict(size=11, color=INK_2),
        **kw,
    )


def _base_layout(height: int, **kw) -> dict:
    layout = dict(
        height=height,
        margin=dict(l=56, r=16, t=12, b=40),
        paper_bgcolor=SURFACE,
        plot_bgcolor=SURFACE,
        font=dict(family=FONT, color=INK, size=12),
        hoverlabel=dict(bgcolor="#262626", bordercolor=AXIS, font=dict(color=INK)),
        legend=dict(
            orientation="h",
            yanchor="bottom",
            y=1.0,
            xanchor="right",
            x=1.0,
            font=dict(color=INK_2, size=11),
            bgcolor="rgba(0,0,0,0)",
        ),
    )
    layout.update(kw)
    return layout


def _mode_runs(df: pd.DataFrame):
    """Yield (mode, frame) for each contiguous mode run, overlapping by one sample so the
    drawn line is continuous across transitions."""
    states = df[COL["state"]].to_numpy()
    starts = np.flatnonzero(np.r_[True, states[1:] != states[:-1]])
    for i, start in enumerate(starts):
        stop = starts[i + 1] + 1 if i + 1 < len(starts) else len(df)
        yield str(states[start]), df.iloc[start:stop]


def _add_mode_traces(fig: go.Figure, df: pd.DataFrame, make_trace) -> None:
    seen: set[str] = set()
    for mode, run in _mode_runs(df):
        trace = make_trace(run, MODES.get(mode, INK_2))
        trace.update(
            name=_mode_label(mode),
            legendgroup=mode,
            showlegend=mode not in seen,
        )
        seen.add(mode)
        fig.add_trace(trace)


def _mode_label(mode: str) -> str:
    return f"⚠ {mode}" if mode == "Emergency" else mode


def mode_timeline_figure(df: pd.DataFrame) -> go.Figure:
    fig = go.Figure()
    seen: set[str] = set()
    for span in mode_spans(df):
        width = max(span.end_min - span.start_min, 1e-6)
        color = MODES.get(span.mode, INK_2)
        fig.add_trace(
            go.Bar(
                y=["mode"],
                x=[width],
                base=[span.start_min],
                orientation="h",
                marker=dict(color=color, line=dict(color=SURFACE, width=2)),
                name=_mode_label(span.mode),
                legendgroup=span.mode,
                showlegend=span.mode not in seen,
                text=[_mode_label(span.mode)],
                textposition="inside",
                insidetextanchor="middle",
                textfont=dict(color="#0b0b0b" if color == SERIES[3] else "#ffffff"),
                hovertemplate=(
                    f"<b>{html.escape(_mode_label(span.mode))}</b><br>"
                    f"T+{span.start_min:.1f} → T+{span.end_min:.1f} min"
                    f"<br>{width:.1f} min<extra></extra>"
                ),
            )
        )
        seen.add(span.mode)
    fig.update_layout(
        **_base_layout(118, margin=dict(l=16, r=16, t=8, b=36)),
        barmode="overlay",
        bargap=0.25,
        xaxis=_axis("Mission elapsed time [min]", range=_time_range(df)),
        yaxis=dict(visible=False),
        uniformtext=dict(minsize=10, mode="hide"),
        showlegend=False,
    )
    return fig


def ground_track_figure(df: pd.DataFrame) -> go.Figure:
    fig = go.Figure()
    _add_mode_traces(
        fig,
        df,
        lambda run, color: go.Scattergeo(
            lon=run[COL["lon"]],
            lat=run[COL["lat"]],
            mode="lines",
            line=dict(color=color, width=2),
            customdata=np.c_[run["met_min"], run[COL["alt"]]],
            hovertemplate=(
                "T+%{customdata[0]:.1f} min<br>%{lat:.2f}°, %{lon:.2f}°"
                "<br>alt %{customdata[1]:.1f} km<extra></extra>"
            ),
        ),
    )
    first, last = df.iloc[0], df.iloc[-1]
    impact = last[COL["alt"]] <= 1.0
    for row, label, symbol, color in [
        (first, "Start", "circle", INK),
        (
            last,
            "Impact" if impact else "End",
            "x" if impact else "square",
            CRITICAL if impact else INK,
        ),
    ]:
        fig.add_trace(
            go.Scattergeo(
                lon=[row[COL["lon"]]],
                lat=[row[COL["lat"]]],
                mode="markers+text",
                marker=dict(
                    size=10,
                    symbol=symbol,
                    color=color,
                    line=dict(color=SURFACE, width=2),
                ),
                text=[label],
                textposition="top center",
                textfont=dict(color=INK, size=11),
                showlegend=False,
                hovertemplate=f"<b>{label}</b><br>%{{lat:.2f}}°, %{{lon:.2f}}°<extra></extra>",
            )
        )
    fig.update_geos(
        projection_type="natural earth",
        bgcolor=SURFACE,
        showocean=True,
        oceancolor="#121a24",
        showland=True,
        landcolor="#262626",
        showcountries=True,
        countrycolor="#3a3a3a",
        coastlinecolor="#4d5a66",
        showlakes=False,
        lataxis=dict(showgrid=True, gridcolor=GRID, dtick=30),
        lonaxis=dict(showgrid=True, gridcolor=GRID, dtick=30),
        showframe=False,
    )
    fig.update_layout(**_base_layout(420, margin=dict(l=0, r=0, t=28, b=0)))
    return fig


def _camera_facing(df: pd.DataFrame, distance: float = 1.9) -> dict:
    """Camera eye along the mean orbit normal (tilted slightly), so the orbit reads as an
    ellipse around the globe rather than edge-on."""
    h = np.cross(df[POS].to_numpy(), df[VEL].to_numpy()).mean(axis=0)
    norm = np.linalg.norm(h)
    normal = h / norm if norm > 0 else np.array([0.0, 0.0, 1.0])
    # Tilt towards the first position so the view has some depth.
    first = df[POS].to_numpy()[0]
    direction = normal + 0.35 * first / np.linalg.norm(first)
    x, y, z = distance * direction / np.linalg.norm(direction)
    return dict(x=float(x), y=float(y), z=float(z))


def orbit_3d_figure(df: pd.DataFrame) -> go.Figure:
    u, v = np.mgrid[0 : 2 * np.pi : 60j, 0 : np.pi : 30j]
    r = EARTH_RADIUS_KM
    fig = go.Figure(
        go.Surface(
            x=r * np.cos(u) * np.sin(v),
            y=r * np.sin(u) * np.sin(v),
            z=r * np.cos(v),
            colorscale=[[0, "#0f2236"], [1, "#1b3b5c"]],
            showscale=False,
            opacity=0.55,
            hoverinfo="skip",
            lighting=dict(ambient=0.7, diffuse=0.4, specular=0.05),
        )
    )
    _add_mode_traces(
        fig,
        df,
        lambda run, color: go.Scatter3d(
            x=run[POS[0]],
            y=run[POS[1]],
            z=run[POS[2]],
            mode="lines",
            line=dict(color=color, width=5),
            customdata=np.c_[run["met_min"], run[COL["alt"]]],
            hovertemplate="T+%{customdata[0]:.1f} min<br>alt %{customdata[1]:.1f} km<extra></extra>",
        ),
    )
    extent = float(np.abs(df[POS].to_numpy()).max()) * 1.05
    axis = dict(
        range=[-extent, extent],
        backgroundcolor=SURFACE,
        gridcolor=GRID,
        zerolinecolor=AXIS,
        showbackground=True,
        tickfont=dict(color=INK_2, size=10),
        title=dict(font=dict(color=INK_2, size=11)),
    )
    fig.update_layout(
        **_base_layout(420, margin=dict(l=0, r=0, t=28, b=0), showlegend=False),
        scene=dict(
            xaxis={**axis, "title": {**axis["title"], "text": "X [km]"}},
            yaxis={**axis, "title": {**axis["title"], "text": "Y [km]"}},
            zaxis={**axis, "title": {**axis["title"], "text": "Z [km]"}},
            aspectmode="cube",
            camera=dict(eye=_camera_facing(df)),
            bgcolor=SURFACE,
        ),
    )
    return fig


def _time_range(df: pd.DataFrame) -> list[float]:
    return [float(df["met_min"].iloc[0]), float(df["met_min"].iloc[-1])]


def _transition_shapes(df: pd.DataFrame) -> list[dict]:
    return [
        dict(
            type="line",
            xref="x",
            yref="paper",
            x0=span.start_min,
            x1=span.start_min,
            y0=0,
            y1=1,
            line=dict(color=AXIS, width=1, dash="dot"),
            layer="below",
        )
        for span in mode_spans(df)[1:]
    ]


def time_series_figure(
    df: pd.DataFrame,
    series: list[tuple[str, pd.Series, str]],
    y_title: str,
    *,
    height: int = 260,
    log_y: bool = False,
    thresholds: list[tuple[float, str, str]] = (),
    hover_format: str = ".4g",
) -> go.Figure:
    """Line chart against mission time, with mode-transition guides and optional
    horizontal thresholds ``(value, label, colour)``."""
    fig = go.Figure()
    for name, values, color in series:
        fig.add_trace(
            go.Scatter(
                x=df["met_min"],
                y=values,
                name=name,
                mode="lines",
                line=dict(color=color, width=2),
                hovertemplate=f"%{{y:{hover_format}}}",
            )
        )
    shapes = _transition_shapes(df)
    annotations = []
    for value, label, color in thresholds:
        shapes.append(
            dict(
                type="line",
                xref="paper",
                x0=0,
                x1=1,
                y0=value,
                y1=value,
                line=dict(color=color, width=1.5, dash="dash"),
            )
        )
        annotations.append(
            dict(
                xref="paper",
                x=1,
                y=np.log10(value) if log_y else value,
                text=label,
                showarrow=False,
                xanchor="right",
                yanchor="bottom",
                font=dict(color=INK_2, size=11),
            )
        )
    fig.update_layout(
        **_base_layout(height, showlegend=len(series) > 1),
        hovermode="x unified",
        xaxis=_axis(
            "Mission elapsed time [min]",
            range=_time_range(df),
            showspikes=True,
            spikecolor=INK_2,
            spikethickness=1,
            spikedash="solid",
            spikemode="across",
            hoverformat=".1f",
        ),
        yaxis=_axis(y_title, type="log" if log_y else "linear", exponentformat="power"),
        shapes=shapes,
        annotations=annotations,
    )
    return fig


def altitude_speed_figure(df: pd.DataFrame) -> go.Figure:
    fig = go.Figure(
        go.Scatter(
            x=df["speed_kms"],
            y=df[COL["alt"]],
            mode="markers",
            marker=dict(
                size=8,
                color=df["met_min"],
                colorscale=[[0, "#cce3fd"], [0.5, "#338ced"], [1, "#0e3d7e"]],
                line=dict(color=SURFACE, width=1),
                colorbar=dict(
                    title=dict(text="T+ [min]", font=dict(color=INK_2, size=11)),
                    tickfont=dict(color=INK_2, size=10),
                    thickness=10,
                    outlinewidth=0,
                ),
            ),
            customdata=df["met_min"],
            hovertemplate=(
                "T+%{customdata:.1f} min<br>%{x:.3f} km/s<br>%{y:.1f} km<extra></extra>"
            ),
        )
    )
    fig.update_layout(
        **_base_layout(320, showlegend=False),
        xaxis=_axis("Inertial speed [km/s]"),
        yaxis=_axis("Geodetic altitude [km]"),
    )
    return fig


def build_figures(df: pd.DataFrame) -> dict[str, go.Figure]:
    axes = list(zip("XYZ", SERIES[:3], strict=True))
    figs = {
        "timeline": mode_timeline_figure(df),
        "ground_track": ground_track_figure(df),
        "orbit_3d": orbit_3d_figure(df),
        "altitude": time_series_figure(
            df,
            [("Altitude", df[COL["alt"]], SERIES[0])],
            "Altitude [km]",
            height=280,
            hover_format=".1f",
        ),
        "rate": time_series_figure(
            df,
            [("|ω|", df["rate_deg_s"], SERIES[0])],
            "Body rate |ω| [deg/s]",
            log_y=True,
            thresholds=[
                (EMERGENCY_RATE_DEG_S, "Emergency threshold", CRITICAL),
                (STABLE_RATE_DEG_S, "Stable threshold", GOOD),
            ],
        ),
        "rate_components": time_series_figure(
            df,
            [(f"ω{a}", np.rad2deg(df[c]), color) for (a, color), c in zip(axes, RATE, strict=True)],
            "Body rate [deg/s]",
        ),
        "torque": time_series_figure(
            df,
            [(f"τ{a}", df[c], color) for (a, color), c in zip(axes, TORQUE, strict=True)],
            "Control torque [N·m]",
            thresholds=[(MAX_TORQUE_NM, "Actuator limit", WARNING)],
        ),
        "quaternion": time_series_figure(
            df,
            [
                (f"q{a.lower()}", df[c], SERIES[i])
                for i, (a, c) in enumerate(zip("WXYZ", QUAT, strict=True))
            ],
            "Component [-]",
        ),
        "energy": time_series_figure(
            df.iloc[1:],
            [("Energy", df[COL["e_err"]].iloc[1:].clip(lower=1e-16), SERIES[0])],
            "Relative change [-]",
            log_y=True,
            height=240,
        ),
        "momentum": time_series_figure(
            df.iloc[1:],
            [
                (
                    "Angular momentum",
                    df[COL["h_err"]].iloc[1:].clip(lower=1e-16),
                    SERIES[0],
                )
            ],
            "Relative change [-]",
            log_y=True,
            height=240,
        ),
        "corridor": altitude_speed_figure(df),
    }
    if df["thrust_n"].max() > 0:
        figs["thrust"] = time_series_figure(
            df,
            [("|F|", df["thrust_n"], SERIES[0])],
            "Thrust [N]",
            hover_format=".2f",
        )
    return figs


# --- HTML -----------------------------------------------------------------------------
LINKED_TIME_CHARTS = [
    "timeline",
    "altitude",
    "rate",
    "rate_components",
    "torque",
    "thrust",
    "quaternion",
    "energy",
    "momentum",
]

CSS = f"""
:root {{
  color-scheme: dark;
  --page: {PAGE}; --surface: {SURFACE}; --ink: {INK}; --ink-2: {INK_2};
  --hairline: rgba(255,255,255,0.10); --critical: {CRITICAL}; --good: {GOOD};
}}
* {{ box-sizing: border-box; }}
body {{ margin: 0; background: var(--page); color: var(--ink); font: 14px/1.45 {FONT}; }}
header {{ display: flex; flex-wrap: wrap; align-items: center; gap: 12px 24px;
  padding: 20px 28px; border-bottom: 1px solid var(--hairline);
  position: sticky; top: 0; z-index: 10; background: rgba(11,11,11,0.92);
  backdrop-filter: blur(8px); }}
header h1 {{ font-size: 18px; margin: 0; font-weight: 600; letter-spacing: 0.01em; }}
header h1 span {{ color: var(--ink-2); font-weight: 400; }}
.meta {{ color: var(--ink-2); font-size: 13px; font-variant-numeric: tabular-nums; }}
.badge {{ margin-left: auto; display: inline-flex; align-items: center; gap: 8px;
  padding: 6px 12px; border-radius: 999px; font-weight: 600; font-size: 13px;
  border: 1px solid currentColor; }}
.badge.critical {{ color: #ff8a8a; background: rgba(220,60,61,0.12); }}
.badge.good {{ color: #53c556; background: rgba(10,172,35,0.12); }}
main {{ padding: 24px 28px 48px; max-width: 1600px; margin: 0 auto; }}
.kpis {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(170px, 1fr));
  gap: 12px; margin-bottom: 20px; }}
.kpi {{ background: var(--surface); border: 1px solid var(--hairline); border-radius: 12px;
  padding: 14px 16px; }}
.kpi .label {{ color: var(--ink-2); font-size: 12px; text-transform: uppercase;
  letter-spacing: 0.06em; }}
.kpi .value {{ font-size: 26px; font-weight: 600; margin-top: 4px; }}
.kpi .sub {{ color: var(--ink-2); font-size: 12px; }}
section > h2 {{ font-size: 13px; text-transform: uppercase; letter-spacing: 0.08em;
  color: var(--ink-2); font-weight: 600; margin: 28px 0 10px; }}
.grid {{ display: grid; gap: 16px; }}
.cols-2 {{ grid-template-columns: repeat(2, minmax(0, 1fr)); }}
.cols-3-2 {{ grid-template-columns: minmax(0, 3fr) minmax(0, 2fr); }}
@media (max-width: 1000px) {{ .cols-2, .cols-3-2 {{ grid-template-columns: 1fr; }} }}
.card {{ background: var(--surface); border: 1px solid var(--hairline); border-radius: 12px;
  padding: 14px 16px 8px; min-width: 0; }}
.card h3 {{ margin: 0; font-size: 14px; font-weight: 600; }}
.card p {{ margin: 2px 0 6px; color: var(--ink-2); font-size: 12px; }}
.legend {{ display: flex; flex-wrap: wrap; gap: 6px 16px; margin: 8px 0 2px; font-size: 12px;
  color: var(--ink-2); }}
.legend i {{ display: inline-block; width: 10px; height: 10px; border-radius: 3px;
  margin-right: 6px; vertical-align: -1px; }}
.note {{ color: var(--ink-2); font-size: 13px; padding: 24px 0; text-align: center; }}
table {{ width: 100%; border-collapse: collapse; font-size: 13px;
  font-variant-numeric: tabular-nums; }}
th, td {{ text-align: left; padding: 8px 10px; border-bottom: 1px solid var(--hairline); }}
th {{ color: var(--ink-2); font-weight: 600; font-size: 12px; }}
td .dot {{ display: inline-block; width: 8px; height: 8px; border-radius: 50%;
  margin-right: 8px; }}
details summary {{ cursor: pointer; color: var(--ink-2); font-size: 13px; padding: 4px 0; }}
.table-scroll {{ max-height: 420px; overflow: auto; margin-top: 8px; }}
.hint {{ color: var(--ink-2); font-size: 12px; margin: 0 0 8px; }}
footer {{ color: var(--ink-2); font-size: 12px; text-align: center; padding: 16px; }}
"""

LINK_JS = """
(() => {
  const ids = %s.filter((id) => document.getElementById(id));
  let syncing = false;
  ids.forEach((id) => {
    document.getElementById(id).on('plotly_relayout', (ev) => {
      if (syncing) return;
      let update;
      if ('xaxis.range[0]' in ev) update = {'xaxis.range': [ev['xaxis.range[0]'], ev['xaxis.range[1]']]};
      else if (ev['xaxis.autorange']) update = {'xaxis.autorange': true};
      else return;
      syncing = true;
      Promise.all(ids.filter((o) => o !== id).map((o) => Plotly.relayout(o, update)))
        .finally(() => { syncing = false; });
    });
  });
})();
"""


def _kpi(label: str, value: str, sub: str = "") -> str:
    sub_html = f'<div class="sub">{html.escape(sub)}</div>' if sub else ""
    return (
        f'<div class="kpi"><div class="label">{html.escape(label)}</div>'
        f'<div class="value">{html.escape(value)}</div>{sub_html}</div>'
    )


class _PlotRenderer:
    """Renders figures to HTML fragments. plotly.js itself is loaded once in <head>."""

    def __init__(self, figs: dict[str, go.Figure]):
        self.figs = figs

    def plot(self, fig_id: str) -> str:
        return self.figs[fig_id].to_html(
            full_html=False,
            include_plotlyjs=False,
            div_id=fig_id,
            config={"displaylogo": False, "responsive": True},
        )

    def card(self, fig_id: str, title: str, subtitle: str) -> str:
        if fig_id not in self.figs:
            return ""
        return (
            f'<div class="card"><h3>{html.escape(title)}</h3>'
            f"<p>{html.escape(subtitle)}</p>{self.plot(fig_id)}</div>"
        )


def _mode_legend(df: pd.DataFrame) -> str:
    present = list(dict.fromkeys(df[COL["state"]]))
    items = "".join(
        f'<span><i style="background:{MODES.get(m, INK_2)}"></i>{html.escape(_mode_label(m))}</span>'
        for m in MODES
        if m in present
    )
    return f'<div class="legend">{items}</div>'


def _events_table(df: pd.DataFrame) -> str:
    rows = []
    for span in mode_spans(df):
        color = MODES.get(span.mode, INK_2)
        rows.append(
            f"<tr><td>T+{span.start_min:.2f} min</td>"
            f'<td><span class="dot" style="background:{color}"></span>{html.escape(_mode_label(span.mode))}</td>'
            f"<td>{span.end_min - span.start_min:.2f} min</td></tr>"
        )
    return (
        "<table><thead><tr><th>Entered</th><th>Mode</th><th>Duration</th></tr></thead>"
        f"<tbody>{''.join(rows)}</tbody></table>"
    )


def _data_table(df: pd.DataFrame) -> str:
    cols = {
        "T+ [min]": df["met_min"].map("{:.2f}".format),
        "Mode": df[COL["state"]],
        "Alt [km]": df[COL["alt"]].map("{:.1f}".format),
        "Lat [°]": df[COL["lat"]].map("{:.2f}".format),
        "Lon [°]": df[COL["lon"]].map("{:.2f}".format),
        "Speed [km/s]": df["speed_kms"].map("{:.3f}".format),
        "|ω| [°/s]": df["rate_deg_s"].map("{:.3g}".format),
        "|τ| [N·m]": df["torque_nm"].map("{:.3g}".format),
        "|F| [N]": df["thrust_n"].map("{:.3g}".format),
    }
    table = pd.DataFrame(cols)
    head = "".join(f"<th>{html.escape(c)}</th>" for c in table.columns)
    body = "".join(
        "<tr>" + "".join(f"<td>{html.escape(str(v))}</td>" for v in row) + "</tr>"
        for row in table.itertuples(index=False)
    )
    return f"<table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table>"


def render_html(df: pd.DataFrame, source: Path | None = None) -> str:
    summary = summarize(df)
    renderer = _PlotRenderer(build_figures(df))
    card = renderer.card

    if summary.impact:
        badge = '<span class="badge critical">✕ Ground impact</span>'
    elif summary.final_mode == "Emergency":
        badge = '<span class="badge critical">⚠ Ended in Emergency</span>'
    else:
        badge = f'<span class="badge good">✓ {html.escape(summary.final_mode)}</span>'

    detumble = format_duration(summary.detumble_s) if summary.detumble_s is not None else "—"
    kpis = "".join(
        [
            _kpi(
                "Mission elapsed",
                format_duration(summary.duration_s),
                f"{summary.samples} telemetry samples",
            ),
            _kpi("Peak altitude", f"{summary.max_alt_km:,.0f} km", "geodetic, WGS84"),
            _kpi(
                "Final altitude",
                f"{summary.final_alt_km:,.1f} km",
                "surface reached" if summary.impact else summary.final_mode,
            ),
            _kpi(
                "Peak body rate",
                f"{summary.peak_rate_deg_s:.2f} °/s",
                f"stable < {STABLE_RATE_DEG_S:.2f} °/s",
            ),
            _kpi("Time to detumble", detumble, "until Nominal Operation"),
            _kpi(
                "Peak thrust",
                f"{summary.peak_thrust_n:,.1f} N" if summary.peak_thrust_n > 0 else "No burns",
                "orbit guidance",
            ),
        ]
    )

    thrust_card = card("thrust", "Thrust", "Commanded orbit-guidance force magnitude")
    if not thrust_card:
        thrust_card = (
            '<div class="card"><h3>Thrust</h3><p>Commanded orbit-guidance force magnitude</p>'
            '<div class="note">No burns were executed during this mission.</div></div>'
        )

    body = f"""
<header>
  <h1>KosmOSS <span>· Mission Dashboard</span></h1>
  <div class="meta">{html.escape(summary.start_utc)} → {html.escape(summary.end_utc)}</div>
  {badge}
</header>
<main>
  <div class="kpis">{kpis}</div>

  <section>
    <h2>Flight modes</h2>
    <div class="card">
      <h3>Operational mode timeline</h3>
      <p>Spacecraft FSM state over the mission. Dotted guides on the charts below mark each transition.</p>
      {_mode_legend(df)}
      {renderer.plot("timeline")}
    </div>
  </section>

  <section>
    <h2>Trajectory</h2>
    <div class="grid cols-3-2">
      {card("ground_track", "Ground track", "Sub-satellite point, coloured by flight mode")}
      {card("orbit_3d", "Inertial trajectory", "GCRS position, coloured by flight mode; drag to rotate")}
    </div>
  </section>

  <section>
    <h2>Telemetry</h2>
    <p class="hint">Drag across any time chart to zoom; all time charts stay in sync. Double-click to reset.</p>
    <div class="grid cols-2">
      {card("altitude", "Altitude", "Height above the WGS84 ellipsoid")}
      {card("rate", "Body rate magnitude", "Against the FSM detumble and emergency thresholds (log scale)")}
      {card("rate_components", "Body rates", "Angular velocity in the body frame")}
      {card("torque", "Control torque", "Geometric attitude controller output, body frame")}
      {card("quaternion", "Attitude quaternion", "Body → GCRS, scalar-first")}
      {thrust_card}
    </div>
  </section>

  <section>
    <h2>Integrity &amp; environment</h2>
    <div class="grid cols-2">
      {card("energy", "Orbital energy change", "|ΔE / E₀|: drift from integration error, drag and thrust")}
      {card("momentum", "Angular momentum change", "|Δh| / |h₀|")}
    </div>
    <div class="grid" style="margin-top:16px">
      {card("corridor", "Altitude vs speed", "Geodetic altitude against inertial speed, shaded by mission time")}
    </div>
  </section>

  <section>
    <h2>Logs</h2>
    <div class="grid cols-2">
      <div class="card"><h3>Mode transitions</h3><p>Every FSM state the spacecraft entered.</p>{_events_table(df)}</div>
      <div class="card"><h3>Telemetry table</h3><p>Every sample behind the charts.</p>
        <details><summary>Show {summary.samples} rows</summary>
          <div class="table-scroll">{_data_table(df)}</div></details></div>
    </div>
  </section>
</main>
<footer>Generated from {html.escape(source.name if source else "telemetry")} · KosmOSS</footer>
<script>{LINK_JS % json.dumps(LINKED_TIME_CHARTS)}</script>
"""
    plotly_js = f"<script>{plotly.offline.get_plotlyjs()}</script>"
    geo_assets = (
        "<script>window.PlotlyGeoAssets = {topojson: {world_110m: "
        f"{WORLD_TOPOJSON.read_text(encoding='utf-8')}}}}};</script>"
    )
    return (
        '<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">'
        '<meta name="viewport" content="width=device-width, initial-scale=1">'
        f"<title>KosmOSS Mission Dashboard</title><style>{CSS}</style>{plotly_js}{geo_assets}</head>"
        f"<body>{body}</body></html>"
    )


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--csv", type=Path, default=DEFAULT_CSV, help="telemetry CSV")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT, help="output HTML file")
    parser.add_argument("--open", action="store_true", help="open the dashboard in a browser")
    args = parser.parse_args(argv)

    df = load_telemetry(args.csv)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(render_html(df, args.csv), encoding="utf-8")
    print(f"Dashboard written to {args.out}")
    if args.open:
        webbrowser.open(args.out.resolve().as_uri())


if __name__ == "__main__":
    main()
