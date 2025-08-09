"""
Foxglove MCP Server — Local Only
================================
Expose **local MCAP utilities** and **OpenCV image/video annotation** to LLMs via MCP.

Quick start
-----------
# 1) Create venv & install deps (uv recommended)
uv venv && source .venv/bin/activate
uv init  # if you want a pyproject.toml; or just use `uv pip install ...`
uv add "mcp[cli]" mcap foxglove-sdk matplotlib protobuf plotly opencv-python pillow \
       mcap-ros2-support mcap-ros1-support mcap-protobuf-support

# 2) Run in dev/stdio mode
uv run mcp dev src/foxglove_mcp_local.py
# or
uv run python src/foxglove_mcp_local.py stdio

# 3) Example tool calls
- 从 /vehicle/odom.twist.linear.x 抽取时序 → CSV/PNG（可时间窗/方框/点高亮）
- 将 /camera/h264 组帧并 remux → MP4 预览（无重编码，需 ffmpeg）
- 图片/视频标注（方框、多边形、文字、圆、线；支持时间段显示）

Security & defaults
-------------------
- 本地文件访问受 `MCAP_BASE_DIRS` 白名单限制（逗号分隔）。未设置时仅允许当前工作目录。
- `mcap_video_preview` 需要 `ffmpeg` 在 PATH；`video_annotate` 采用 OpenCV writer（默认 fourcc=mp4v）。
"""
from __future__ import annotations

import csv
import json
import os
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Literal, Optional, Tuple

from mcp.server.fastmcp import FastMCP

# Optional imports
try:
    import foxglove  # foxglove-sdk
except Exception:  # pragma: no cover
    foxglove = None

try:
    from mcap.reader import make_reader
    from mcap.writer import Writer
    from mcap.records import Schema, Channel
except Exception as e:  # pragma: no cover
    raise RuntimeError("mcap package is required: pip install mcap") from e

# OpenCV / Pillow for annotation
try:
    import cv2  # type: ignore
except Exception:
    cv2 = None  # type: ignore

import numpy as np  # required after cv2 import

try:
    from PIL import Image, ImageDraw, ImageFont  # type: ignore
except Exception:
    Image = None  # type: ignore
    ImageDraw = None  # type: ignore
    ImageFont = None  # type: ignore


# -----------------------------
# Helpers
# -----------------------------

def _parse_time(value: Optional[str]) -> Optional[datetime]:
    if not value:
        return None
    v = value
    if v.endswith("Z"):
        v = v.replace("Z", "+0000")
    for fmt in ("%Y-%m-%dT%H:%M:%S.%f%z", "%Y-%m-%dT%H:%M:%S%z"):
        try:
            return datetime.strptime(v, fmt)
        except Exception:
            pass
    raise ValueError(f"invalid time: {value}")


def _ns(dt: datetime) -> int:
    return int(dt.timestamp() * 1e9)


def _dt_from_ns(ns: int) -> str:
    return datetime.utcfromtimestamp(ns / 1e9).isoformat() + "Z"


def _ensure_under_allowlist(path: Path) -> Path:
    path = path.resolve()
    allow = os.getenv("MCAP_BASE_DIRS")
    roots = [Path.cwd().resolve()] if not allow else [Path(p).resolve() for p in allow.split(",") if p.strip()]
    if not any(str(path).startswith(str(root)) for root in roots):
        raise PermissionError(f"{path} is outside MCAP_BASE_DIRS allowlist: {roots}")
    return path


def _get_by_path(obj: Any, path: str) -> Any:
    cur = obj
    for seg in path.split('.'):
        name = seg
        idx = None
        if '[' in seg and seg.endswith(']'):
            i = seg.index('[')
            name = seg[:i]
            try:
                idx = int(seg[i+1:-1])
            except Exception:
                return None
        if isinstance(cur, dict):
            cur = cur.get(name)
        else:
            cur = getattr(cur, name, None)
        if cur is None:
            return None
        if idx is not None:
            try:
                cur = cur[idx]
            except Exception:
                return None
    return cur


# Optional decoders for non-JSON topics (Proto/ROS2/ROS1)
try:
    from mcap_protobuf.decoder import DecoderFactory as PbDecoderFactory  # type: ignore
except Exception:
    PbDecoderFactory = None  # type: ignore
try:
    from mcap_ros2.decoder import DecoderFactory as Ros2DecoderFactory  # type: ignore
except Exception:
    Ros2DecoderFactory = None  # type: ignore
try:
    from mcap_ros1.decoder import DecoderFactory as Ros1DecoderFactory  # type: ignore
except Exception:
    Ros1DecoderFactory = None  # type: ignore


mcp = FastMCP("Foxglove MCP (Local)")
# Main class for handling MCAP operations and annotations via MCP protocol

# -----------------------------
# Local MCAP tools
# -----------------------------
"""Read **local** MCAP metadata summary (channels / schemas / time range).

Notes
-----
- Local file access is restricted by the `MCAP_BASE_DIRS` allowlist (comma-separated).
  If unset, only the current working directory is allowed.
- Uses MCAP summary when available; otherwise scans messages to estimate time range.

Args
----
path : str
    MCAP file path.

Returns
-------
dict
    {
      "file": str,
      "library": Optional[str],
      "profile": Optional[str],
      "channels": List[{"topic","message_encoding","schema_id"}],
      "schemas":  List[{"id","name","encoding"}],
      "start": Optional[iso8601Z],
      "end":   Optional[iso8601Z]
    }
"""
@mcp.tool()
def mcap_info(path: str) -> Dict[str, Any]:
    """Return basic MCAP file summary: channels/schemas/time-range (best-effort).

    Args:
        path (str): MCAP file path, must be within the MCAP_BASE_DIRS whitelist.

    Returns:
        dict: Summary of the MCAP file including channels, schemas, and time range.
    """
    file = _ensure_under_allowlist(Path(path))
    with open(file, "rb") as f:
        reader = make_reader(f)
        header = reader.get_header()
        channels: Dict[int, Dict[str, Any]] = {}
        schemas: Dict[int, Dict[str, Any]] = {}
        start_ns: Optional[int] = None
        end_ns: Optional[int] = None
        # Use summary if present
        if getattr(reader, "get_summary", None):
            try:
                s = reader.get_summary()  # type: ignore[attr-defined]
                for cid, ch in s.channels.items():
                    channels[cid] = {"topic": ch.topic, "message_encoding": ch.message_encoding, "schema_id": ch.schema_id}
                for sid, sc in s.schemas.items():
                    schemas[sid] = {"id": sid, "name": sc.name, "encoding": sc.encoding}
                if s.chunk_indexes:
                    start_ns = min(ci.message_start_time for ci in s.chunk_indexes)
                    end_ns = max(ci.message_end_time for ci in s.chunk_indexes)
            except Exception:
                pass
        if start_ns is None or end_ns is None:
            for _, _, msg in reader.iter_messages():
                ts = msg.log_time
                start_ns = ts if start_ns is None or ts < start_ns else start_ns
                end_ns = ts if end_ns is None or ts > end_ns else end_ns
        return {
            "file": str(file),
            "library": getattr(header, "library", None),
            "profile": getattr(header, "profile", None),
            "channels": list(channels.values()),
            "schemas": list(schemas.values()),
            "start": _dt_from_ns(start_ns) if start_ns else None,
            "end": _dt_from_ns(end_ns) if end_ns else None,
        }


# Tool: mcap_list_topics
# 摘要：列出文件内所有话题的 channel/schema/编码信息。
# Args:
#   path (str): MCAP 文件路径。
# Returns:
#   dict{topics: {"/topic": {channel_id, message_encoding, schema_id, schema_name?, schema_encoding?}}}
@mcp.tool()
def mcap_list_topics(path: str) -> Dict[str, Any]:
    """List topics, encoding, schema, channel id for a local MCAP file.

    Args:
        path (str): MCAP file path.

    Returns:
        dict: Dictionary containing topics with their channel and schema details.
    """
    file = _ensure_under_allowlist(Path(path))
    with open(file, "rb") as f:
        reader = make_reader(f)
        out: Dict[str, Dict[str, Any]] = {}
        for _, ch in reader.iter_channels():
            out[ch.topic] = {"channel_id": ch.id, "message_encoding": ch.message_encoding, "schema_id": ch.schema_id}
        schemas = {s.id: s for s in reader.iter_schemas()}
        for t, v in out.items():
            sid = v.get("schema_id")
            if sid in schemas:
                v["schema_name"] = schemas[sid].name
                v["schema_encoding"] = schemas[sid].encoding
        return {"topics": out}


# Tool: mcap_preview
# 摘要：预览某个 topic 的前 N 条消息，可限定时间窗；可选择将 payload 解析为 JSON。
# Args:
#   path (str): MCAP 路径
#   topic (str): 话题名
#   start/end (str|None): ISO8601（支持 2025-01-01T00:00:00.123Z）
#   limit (int): 返回消息条数上限
#   decode ("raw"|"json"): 是否尝试 JSON 解码
# Returns:
#   dict{messages:[{t, publish_time, size, payload}], count}
@mcp.tool()
def mcap_preview(
    path: str,
    topic: str,
    start: Optional[str] = None,
    end: Optional[str] = None,
    limit: int = 20,
    decode: Literal["raw", "json"] = "raw",
) -> Dict[str, Any]:
    """Preview first N messages on a topic (optionally within [start,end]).

    Args:
        path (str): MCAP file path.
        topic (str): Topic name to preview messages from.
        start (Optional[str]): Start time for the preview window in ISO8601 format (e.g., 2025-01-01T00:00:00.123Z).
        end (Optional[str]): End time for the preview window in ISO8601 format (e.g., 2025-01-01T00:00:00.123Z).
        limit (int): Maximum number of messages to preview.
        decode (Literal["raw", "json"]): Whether to attempt JSON decoding of the message payload.

    Returns:
        dict: Dictionary containing the previewed messages and their count.
    """
    file = _ensure_under_allowlist(Path(path))
    start_ns = _ns(_parse_time(start)) if start else None
    end_ns = _ns(_parse_time(end)) if end else None
    rows: List[Dict[str, Any]] = []
    with open(file, "rb") as f:
        reader = make_reader(f)
        n = 0
        for schema, ch, msg in reader.iter_messages(topics=[topic]):
            if start_ns and msg.log_time < start_ns:
                continue
            if end_ns and msg.log_time > end_ns:
                continue
            payload: Any = msg.data
            if decode == "json":
                try:
                    payload = json.loads(msg.data.decode("utf-8"))
                except Exception:
                    payload = {"_bytes": len(msg.data)}
            rows.append({"t": _dt_from_ns(msg.log_time), "publish_time": _dt_from_ns(msg.publish_time), "size": len(msg.data), "payload": payload})
            n += 1
            if n >= limit:
                break
    return {"messages": rows, "count": len(rows)}


# Tool: mcap_trim
# 摘要：按时间窗与话题子集裁剪 MCAP，保持原始 payload 按需复制 Schema/Channel。
# Args:
#   src_path (str): 源 MCAP
#   dst_path (str): 目标 MCAP（自动创建目录）
#   topics (List[str]|None): 仅保留的话题；缺省为全部
#   start/end (str|None): ISO8601 时间窗
# Returns:
#   dict{output: "/abs/new.mcap"}
@mcp.tool()
def mcap_trim(
    src_path: str,
    dst_path: str,
    topics: Optional[List[str]] = None,
    start: Optional[str] = None,
    end: Optional[str] = None,
) -> Dict[str, Any]:
    """Trim a MCAP by time window and topic subset, writing a new MCAP.

    Args:
        src_path (str): Source MCAP file path.
        dst_path (str): Destination MCAP file path (will be created if it does not exist).
        topics (Optional[List[str]]): List of topics to retain; if None, all topics are retained.
        start (Optional[str]): Start time for the trim window in ISO8601 format (e.g., 2025-01-01T00:00:00.123Z).
        end (Optional[str]): End time for the trim window in ISO8601 format (e.g., 2025-01-01T00:00:00.123Z).

    Returns:
        dict: Dictionary containing the path to the trimmed MCAP file.
    """
    src = _ensure_under_allowlist(Path(src_path))
    dst = _ensure_under_allowlist(Path(dst_path))
    dst.parent.mkdir(parents=True, exist_ok=True)

    with open(src, "rb") as rf, open(dst, "wb") as wf:
        reader = make_reader(rf)
        writer = Writer(wf)
        writer.start()
        schema_map: Dict[int, int] = {}
        channel_map: Dict[int, int] = {}

        def reg(schema: Optional[Schema], ch: Channel) -> int:
            sid = None
            if schema is not None:
                if schema.id not in schema_map:
                    schema_map[schema.id] = writer.register_schema(schema.name, schema.encoding, schema.data)
                sid = schema_map[schema.id]
            if ch.id not in channel_map:
                channel_map[ch.id] = writer.register_channel(topic=ch.topic, message_encoding=ch.message_encoding, schema_id=sid)
            return channel_map[ch.id]

        start_ns = _ns(_parse_time(start)) if start else None
        end_ns = _ns(_parse_time(end)) if end else None

        for schema, ch, msg in reader.iter_messages(topics=topics or None):
            if start_ns and msg.log_time < start_ns:
                continue
            if end_ns and msg.log_time > end_ns:
                continue
            new_cid = reg(schema, ch)
            writer.add_message(channel_id=new_cid, log_time=msg.log_time, publish_time=msg.publish_time, data=msg.data)
        writer.finish()
def mcap_timeseries(
    path: str,
    topic: str,
    field_path: str,
    start: Optional[str] = None,
    end: Optional[str] = None,
    csv_out: Optional[str] = None,
    png_out: Optional[str] = None,
    resample_hz: Optional[float] = None,
    max_points: int = 500000,
    # highlight
    highlight_spans: Optional[List[Dict[str, str]]] = None,
    highlight_boxes: Optional[List[Dict[str, Any]]] = None,
    highlight_points: Optional[List[str]] = None,
) -> Dict[str, Any]:
    """Extract a numeric field into a time series (JSON + Proto/ROS2/ROS1 if decoders installed)."""
    file = _ensure_under_allowlist(Path(path))
    csv_path = _ensure_under_allowlist(Path(csv_out)) if csv_out else None
    png_path = _ensure_under_allowlist(Path(png_out)) if png_out else None

    start_ns = _ns(_parse_time(start)) if start else None
    end_ns = _ns(_parse_time(end)) if end else None

    samples: List[Tuple[int, float]] = []
    with open(file, "rb") as f:
        factories = []
        if PbDecoderFactory is not None:
            factories.append(PbDecoderFactory())
        if Ros2DecoderFactory is not None:
            factories.append(Ros2DecoderFactory())
        if Ros1DecoderFactory is not None:
            factories.append(Ros1DecoderFactory())
        reader = make_reader(f, decoder_factories=factories or None)

        used_decoded = False
        if hasattr(reader, "iter_decoded_messages"):
            for schema, ch, msg, decoded in reader.iter_decoded_messages(topics=[topic]):
                if start_ns and msg.log_time < start_ns:
                    continue
                if end_ns and msg.log_time > end_ns:
                    continue
                payload_obj: Any = decoded
                if payload_obj is None:
                    try:
                        payload_obj = json.loads(msg.data.decode("utf-8"))
                    except Exception:
                        payload_obj = None
                if payload_obj is None:
                    continue
                v = _get_by_path(payload_obj, field_path)
                if isinstance(v, (int, float)):
                    samples.append((msg.log_time, float(v)))
                    used_decoded = used_decoded or (decoded is not None)
                    if len(samples) >= max_points:
                        break
        else:
            for schema, ch, msg in reader.iter_messages(topics=[topic]):
                if start_ns and msg.log_time < start_ns:
                    continue
                if end_ns and msg.log_time > end_ns:
                    continue
                try:
                    data = json.loads(msg.data.decode("utf-8"))
                except Exception:
                    continue
                v = _get_by_path(data, field_path)
                if isinstance(v, (int, float)):
                    samples.append((msg.log_time, float(v)))
                    if len(samples) >= max_points:
                        break

    if not samples:
        return {"count": 0, "csv": str(csv_path) if csv_path else None, "png": str(png_path) if png_path else None, "decoded": False}

    if resample_hz and resample_hz > 0:
        step_ns = int(1e9 / float(resample_hz))
        bins: Dict[int, Tuple[int, float]] = {}
        for ts, val in samples:
            b = ts // step_ns
            bins[b] = (ts, val)
        samples = sorted([(ts, val) for (_, (ts, val)) in bins.items()])

    if csv_path:
        with open(csv_path, "w", newline="") as cf:
            w = csv.writer(cf)
            w.writerow(["t_iso", "t_ns", "value"])
            for ts, val in samples:
                w.writerow([_dt_from_ns(ts), ts, val])

    plotted = False
    if png_path:
        try:
            import matplotlib.pyplot as plt  # type: ignore
            import matplotlib.dates as mdates  # type: ignore
            from matplotlib.patches import Rectangle  # type: ignore

            xs = [datetime.utcfromtimestamp(ts / 1e9) for ts, _ in samples]
            ys = [val for _, val in samples]
            fig = plt.figure()
            ax = fig.gca()
            ax.plot(xs, ys)
            ax.set_xlabel("time (UTC)")
            ax.set_ylabel(field_path)
            ax.set_title(f"{topic}:{field_path}")

            if highlight_spans:
                for span in highlight_spans:
                    s = _parse_time(span.get("start")) if span.get("start") else None
                    e = _parse_time(span.get("end")) if span.get("end") else None
                    if s and e:
                        ax.axvspan(s, e, alpha=0.15)
                        if span.get("label"):
                            ax.text(s, max(ys), span["label"], va="bottom")

            if highlight_boxes:
                for box in highlight_boxes:
                    s = _parse_time(box.get("start")) if box.get("start") else None
                    e = _parse_time(box.get("end")) if box.get("end") else None
                    ymin = box.get("ymin")
                    ymax = box.get("ymax")
                    if s and e and isinstance(ymin, (int, float)) and isinstance(ymax, (int, float)):
                        x0 = mdates.date2num(s)
                        x1 = mdates.date2num(e)
                        width = x1 - x0
                        rect = Rectangle((x0, ymin), width, ymax - ymin, fill=False, linewidth=2)
                        ax.add_patch(rect)
                        if box.get("label"):
                            ax.text(s, ymax, box["label"], va="bottom")

            if highlight_points:
                for t in highlight_points:
                    dt = _parse_time(t)
                    if dt:
                        ax.axvline(dt, linestyle=":")

            fig.autofmt_xdate()
            fig.tight_layout()
            fig.savefig(png_path)
            plt.close(fig)
            plotted = True
        except Exception:
            plotted = False

    return {"count": len(samples), "csv": str(csv_path) if csv_path else None, "png": str(png_path) if png_path else None, "decoded": True, "plotted": plotted}


# Tool: mcap_video_preview
# 摘要：拼接 H264/H265 NAL 并用 ffmpeg 无重编码 remux → MP4（要求每消息为完整访问单元）。
# 依赖：系统 ffmpeg。
# Args:
#   path (str): MCAP
#   topic (str): NAL 流话题（h264/h265）
#   mp4_out (str): 输出 MP4
#   codec (auto|h264|h265): 自动或指定
#   start/end (str|None): 时间窗
#   fps (int): 输入帧率提示
# Returns:
#   dict{frames, codec, mp4, raw}
@mcp.tool()
def mcap_video_preview(
    path: str,
    topic: str,
    mp4_out: str,
    codec: Literal["auto", "h264", "h265"] = "auto",
    start: Optional[str] = None,
    end: Optional[str] = None,
    fps: int = 30,
) -> Dict[str, Any]:
    """Concatenate H264/H265 NAL units then **remux** to MP4 (no re-encode). Requires ffmpeg."""
    try:
        subprocess.run(["ffmpeg", "-version"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
    except Exception:
        raise RuntimeError("ffmpeg not found in PATH")

    file = _ensure_under_allowlist(Path(path))
    mp4_path = _ensure_under_allowlist(Path(mp4_out))
    raw_ext = ".h264" if codec in ("auto", "h264") else ".h265"
    raw_path = mp4_path.with_suffix(raw_ext)

    start_ns = _ns(_parse_time(start)) if start else None
    end_ns = _ns(_parse_time(end)) if end else None

    first_payload: Optional[bytes] = None
    count = 0
    with open(file, "rb") as f, open(raw_path, "wb") as raw:
        reader = make_reader(f)
        for schema, ch, msg in reader.iter_messages(topics=[topic]):
            if start_ns and msg.log_time < start_ns:
                continue
            if end_ns and msg.log_time > end_ns:
                continue
            if first_payload is None:
                first_payload = msg.data
            raw.write(msg.data)
            count += 1

    detected = None
    if codec == "auto" and first_payload:
        if b"\x00\x00\x00\x01\x67" in first_payload or b"\x00\x00\x01\x67" in first_payload:
            detected = "h264"
        elif b"\x00\x00\x00\x01\x40" in first_payload or b"\x00\x00\x01\x40" in first_payload:
            detected = "h265"
    use_codec = codec if codec != "auto" else (detected or "h264")

    inp_format = "h264" if use_codec == "h264" else "hevc"
    cmd = ["ffmpeg", "-y", "-fflags", "+genpts", "-r", str(fps), "-f", inp_format, "-i", str(raw_path), "-c", "copy", str(mp4_path)]
    result = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if result.returncode != 0:
        raise RuntimeError(f"ffmpeg failed: {result.stderr.splitlines()[-1] if result.stderr else 'unknown error'}")

    return {"frames": count, "codec": use_codec, "mp4": str(mp4_path), "raw": str(raw_path)}


# -----------------------------
# CSV -> Plotly HTML (report)
# -----------------------------
# Tool: csv_to_plotly_html
# 摘要：将 CSV 渲染为独立 Plotly HTML；支持与 PNG 同款高亮（spans/boxes/points）。
# Args:
#   csv_path (str): 含 x_col 及数值列的 CSV
#   html_out (str): 输出 HTML 路径
#   x_col (str): X 轴列，默认 t_iso
#   y_cols (List[str]|None): 要绘制的列（缺省自动找数值列）
#   title (str|None): 标题
#   highlight_spans/boxes/points: 同 mcap_timeseries
# Returns:
#   dict{html, series}
@mcp.tool()
def csv_to_plotly_html(
    csv_path: str,
    html_out: str,
    x_col: str = "t_iso",
    y_cols: Optional[List[str]] = None,
    title: Optional[str] = None,
    highlight_spans: Optional[List[Dict[str, str]]] = None,
    highlight_boxes: Optional[List[Dict[str, Any]]] = None,
    highlight_points: Optional[List[str]] = None,
) -> Dict[str, Any]:
    """Render CSV to a standalone Plotly HTML (supports spans/boxes/points highlights)."""
    csv_file = _ensure_under_allowlist(Path(csv_path))
    html_file = _ensure_under_allowlist(Path(html_out))

    import pandas as pd  # type: ignore
    import plotly.graph_objs as go  # type: ignore
    from plotly.offline import plot  # type: ignore

    df = pd.read_csv(csv_file)
    if y_cols is None:
        y_cols = [c for c in df.columns if c != x_col and pd.api.types.is_numeric_dtype(df[c])]
    fig = go.Figure()
    for y in y_cols:
        fig.add_trace(go.Scatter(x=df[x_col], y=df[y], mode="lines", name=y))

    shapes = []
    annotations = []
    if highlight_spans:
        for span in highlight_spans:
            s = span.get("start"); e = span.get("end")
            if s and e:
                shapes.append(dict(type="rect", xref="x", yref="paper", x0=s, x1=e, y0=0, y1=1, line=dict(width=0), fillcolor="rgba(255,165,0,0.15)"))
                if span.get("label"):
                    annotations.append(dict(x=s, y=1, xref="x", yref="paper", text=span["label"], showarrow=False, yanchor="bottom"))
    if highlight_boxes:
        for box in highlight_boxes:
            s = box.get("start"); e = box.get("end"); ymin = box.get("ymin"); ymax = box.get("ymax")
            if s and e and isinstance(ymin, (int, float)) and isinstance(ymax, (int, float)):
                shapes.append(dict(type="rect", xref="x", yref="y", x0=s, x1=e, y0=ymin, y1=ymax, line=dict(width=2), fillcolor="rgba(0,0,0,0)"))
                if box.get("label"):
                    annotations.append(dict(x=s, y=ymax, xref="x", yref="y", text=box["label"], showarrow=False, yanchor="bottom"))
    if highlight_points:
        for t in highlight_points:
            shapes.append(dict(type="line", xref="x", yref="paper", x0=t, x1=t, y0=0, y1=1, line=dict(dash="dot")))

    fig.update_layout(title=title or f"Plot of {', '.join(y_cols)} vs {x_col}", xaxis_title=x_col, yaxis_title=", ".join(y_cols), shapes=shapes, annotations=annotations)

    html_file.parent.mkdir(parents=True, exist_ok=True)
    plot(fig, filename=str(html_file), include_plotlyjs="cdn", auto_open=False)
    return {"html": str(html_file), "series": y_cols}


# -----------------------------
# Image / Video annotation via OpenCV
# -----------------------------
_DEF_COLOR = (0, 0, 255)  # BGR red


def _parse_color(c: Any) -> Tuple[int, int, int]:
    if c is None:
        return _DEF_COLOR
    if isinstance(c, (list, tuple)) and len(c) == 3:
        return int(c[0]), int(c[1]), int(c[2])
    if isinstance(c, str):
        s = c.strip()
        if s.startswith('#') and len(s) == 7:
            r = int(s[1:3], 16); g = int(s[3:5], 16); b = int(s[5:7], 16)
            return (b, g, r)
        parts = s.split(',')
        if len(parts) == 3:
            r, g, b = [int(p) for p in parts]
            return (b, g, r)
    return _DEF_COLOR


def _maybe_norm_xy(x: float, y: float, w: int, h: int, norm: bool) -> Tuple[int, int]:
    return (int(round(x * w)), int(round(y * h))) if norm else (int(round(x)), int(round(y)))


def _draw_text(img, text: str, org: Tuple[int, int], color, bg_alpha=0.4, thickness=1, font_scale=0.5):
    # Prefer Pillow (UTF-8) then fallback to OpenCV text
    if Image is not None and ImageDraw is not None:
        try:
            img_pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
            draw = ImageDraw.Draw(img_pil, 'RGBA')
            try:
                font = ImageFont.truetype("DejaVuSans.ttf", int(16 * font_scale))
            except Exception:
                font = ImageFont.load_default()
            w, h = draw.textbbox((0, 0), text, font=font)[2:]
            x, y = org
            draw.rectangle((x, y - h - 4, x + w + 4, y + 2), fill=(0, 0, 0, int(255 * bg_alpha)))
            draw.text((x + 2, y - h - 2), text, font=font, fill=(255, 255, 255, 255))
            img[:, :, :] = cv2.cvtColor(np.array(img_pil), cv2.COLOR_RGB2BGR)
            return
        except Exception:
            pass
    (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, font_scale, thickness)
    x, y = org
    cv2.rectangle(img, (x, y - th - 4), (x + tw + 4), (0, 0, 0), -1)
    cv2.putText(img, text, (x + 2, y - 2), cv2.FONT_HERSHEY_SIMPLEX, font_scale, (255, 255, 255), thickness)


def _apply_overlay(img, ov: Dict[str, Any], norm: bool):
    h, w = img.shape[:2]
    typ = (ov.get('type') or '').lower()
    color = _parse_color(ov.get('color'))
    thickness = int(ov.get('thickness') or 2)
    alpha = float(ov.get('alpha') or 0.0)
    label = ov.get('label')

    if typ == 'box':
        xywh = ov.get('xywh'); xyxy = ov.get('xyxy')
        if xywh is not None:
            x, y, rw, rh = xywh
            x, y = _maybe_norm_xy(x, y, w, h, norm)
            rw = int(round(rw * w)) if norm else int(round(rw))
            rh = int(round(rh * h)) if norm else int(round(rh))
            x2, y2 = x + rw, y + rh
        elif xyxy is not None:
            x1, y1, x2, y2 = xyxy
            x1, y1 = _maybe_norm_xy(x1, y1, w, h, norm)
            x2, y2 = _maybe_norm_xy(x2, y2, w, h, norm)
            x, y = x1, y1
        else:
            return
        if alpha > 0:
            overlay = img.copy(); import cv2
            cv2.rectangle(overlay, (x, y), (x2, y2), color, -1)
            cv2.addWeighted(overlay, alpha, img, 1 - alpha, 0, img)
        import cv2
        cv2.rectangle(img, (x, y), (x2, y2), color, thickness)
        if label:
            _draw_text(img, str(label), (x, max(0, y - 2)), color)

    elif typ == 'poly':
        pts = ov.get('points') or []
        P = []
        for px, py in pts:
            ix, iy = _maybe_norm_xy(px, py, w, h, norm)
            P.append([ix, iy])
        if not P:
            return
        P = np.array([P], dtype=np.int32)
        if alpha > 0:
            overlay = img.copy(); import cv2
            cv2.fillPoly(overlay, P, color)
            cv2.addWeighted(overlay, alpha, img, 1 - alpha, 0, img)
        import cv2
        cv2.polylines(img, P, isClosed=True, color=color, thickness=thickness)
        if label:
            _draw_text(img, str(label), (P[0][0][0], P[0][0][1]), color)

    elif typ == 'line':
        pts = ov.get('points') or []
        if len(pts) >= 2:
            x1, y1 = _maybe_norm_xy(pts[0][0], pts[0][1], w, h, norm)
            x2, y2 = _maybe_norm_xy(pts[1][0], pts[1][1], w, h, norm)
            import cv2
            cv2.line(img, (x1, y1), (x2, y2), color, thickness)

    elif typ == 'circle':
        c = ov.get('center'); r = ov.get('radius')
        if c is None or r is None:
            return
        cx, cy = _maybe_norm_xy(c[0], c[1], w, h, norm)
        rr = int(round(r * (w if norm else 1))) if norm else int(round(r))
        if alpha > 0:
            overlay = img.copy(); import cv2
            cv2.circle(overlay, (cx, cy), rr, color, -1)
            cv2.addWeighted(overlay, alpha, img, 1 - alpha, 0, img)
        import cv2
        cv2.circle(img, (cx, cy), rr, color, thickness)
        if label:
            _draw_text(img, str(label), (cx, max(0, cy - 2)), color)

    elif typ == 'text':
        txt = ov.get('text'); anchor = ov.get('anchor') or [0, 0]
        ax, ay = _maybe_norm_xy(anchor[0], anchor[1], w, h, norm)
        if txt:
            _draw_text(img, str(txt), (ax, ay), color)


# Tool: image_annotate
# 摘要：对单张图片绘制方框/多边形/圆/线/文字，支持透明填充与标签；颜色可 #RRGGBB / r,g,b / [b,g,r]。
# Args:
#   image_path (str): 输入图
#   out_path (str|None): 输出图（默认 *_annot）
#   overlays (List[dict]): 例如
#     {type: "box", xywh:[x,y,w,h], color:"#FF0000", alpha:0.2, label:"target"}
#     {type: "poly", points:[[x1,y1],[x2,y2],...], alpha:0.2}
#     {type: "circle", center:[x,y], radius:r}
#     {type: "line", points:[[x1,y1],[x2,y2]]}
#     {type: "text", text:"hello", anchor:[x,y]}
#   coords_normalized (bool): 是否将坐标按 [0,1] 解释
# Returns:
#   dict{image, size:[w,h], overlays}
@mcp.tool()
def image_annotate(
    image_path: str,
    out_path: Optional[str] = None,
    overlays: Optional[List[Dict[str, Any]]] = None,
    coords_normalized: bool = False,
) -> Dict[str, Any]:
    if cv2 is None:
        raise RuntimeError("opencv-python not installed: pip install opencv-python")
    src = _ensure_under_allowlist(Path(image_path))
    dst = _ensure_under_allowlist(Path(out_path)) if out_path else src.with_name(src.stem + "_annot" + src.suffix)
    import cv2
    img = cv2.imread(str(src), cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError(f"failed to read image: {src}")
    for ov in overlays or []:
        _apply_overlay(img, ov, coords_normalized or bool(ov.get('normalized')))
    dst.parent.mkdir(parents=True, exist_ok=True)
    ok = cv2.imwrite(str(dst), img)
    if not ok:
        raise RuntimeError("failed to write annotated image")
    h, w = img.shape[:2]
    return {"image": str(dst), "size": [w, h], "overlays": len(overlays or [])}


# Tool: video_annotate
# 摘要：对视频逐帧标注；支持 overlay 的时间段显示（start/end + time_unit）。
# Args:
#   src_path (str): 输入视频
#   dst_path (str): 输出视频
#   overlays (List[dict]): 同 image_annotate，且可附加 start/end/normalized
#   coords_normalized (bool): 全局坐标归一化
#   time_unit (sec|ms|frame): start/end 的单位
#   fps_out (float|None): 输出帧率（默认沿用输入）
#   fourcc (str): 编码四字符码（如 mp4v/avc1）
#   max_frames (int|None): 最多处理帧数
# Returns:
#   dict{video, frames, fps_in, fps_out, size:[w,h], overlays}
@mcp.tool()
def video_annotate(
    src_path: str,
    dst_path: str,
    overlays: Optional[List[Dict[str, Any]]] = None,
    coords_normalized: bool = False,
    time_unit: Literal["sec", "ms", "frame"] = "sec",
    fps_out: Optional[float] = None,
    fourcc: str = "mp4v",
    max_frames: Optional[int] = None,
) -> Dict[str, Any]:
    if cv2 is None:
        raise RuntimeError("opencv-python not installed: pip install opencv-python")
    src = _ensure_under_allowlist(Path(src_path))
    dst = _ensure_under_allowlist(Path(dst_path))
    import cv2
    cap = cv2.VideoCapture(str(src))
    if not cap.isOpened():
        raise RuntimeError(f"failed to open video: {src}")
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)); h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    if fps_out is None:
        fps_out = fps
    fourcc_val = cv2.VideoWriter_fourcc(*fourcc)
    dst.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(str(dst), fourcc_val, fps_out, (w, h))
    if not writer.isOpened():
        raise RuntimeError("failed to open VideoWriter (try 'avc1' or ensure codecs installed)")

    def to_frame_index(v: Any) -> Optional[int]:
        if v is None:
            return None
        if time_unit == 'frame':
            return int(v)
        if time_unit == 'ms':
            return int(round(float(v) * fps / 1000.0))
        return int(round(float(v) * fps))

    parsed = []
    for ov in overlays or []:
        s = to_frame_index(ov.get('start')); e = to_frame_index(ov.get('end'))
        parsed.append((s, e, ov))

    frames_written = 0; idx = 0
    while True:
        if max_frames is not None and idx >= max_frames:
            break
        ok, frame = cap.read()
        if not ok:
            break
        active = [ov for s, e, ov in parsed if (s is None or idx >= s) and (e is None or idx <= e)]
        for ov in active:
            _apply_overlay(frame, ov, coords_normalized or bool(ov.get('normalized')))
        writer.write(frame)
        idx += 1; frames_written += 1

    cap.release(); writer.release()
    return {"video": str(dst), "frames": frames_written, "fps_in": fps, "fps_out": fps_out, "size": [w, h], "overlays": len(overlays or [])}


# -----------------------------
# Live logging via foxglove-sdk (optional)
# -----------------------------
_live_thread: Optional[threading.Thread] = None


# Tool: start_live_server (optional)
# 摘要：启动本地 foxglove-sdk WebSocket 服务器；配合 log_json 做实时调试。
# Args:
#   port (int): 端口，默认 8765
# Returns:
#   dict{status, port}
@mcp.tool()
def start_live_server(port: int = 8765) -> Dict[str, Any]:
    if foxglove is None:
        raise RuntimeError("foxglove-sdk not installed: pip install foxglove-sdk")

    def _run():
        foxglove.start_server(port=port)
        while True:
            time.sleep(3600)

    global _live_thread
    if _live_thread and _live_thread.is_alive():
        return {"status": "already running"}
    _live_thread = threading.Thread(target=_run, daemon=True)
    _live_thread.start()
    return {"status": "started", "port": port}


# Tool: log_json (optional)
# 摘要：向本地 WebSocket 推送一条 JSON 数据（需先 start_live_server）。
# Args:
#   topic (str): 主题名
#   payload (dict): JSON 对象
# Returns:
#   dict{ok: true}
@mcp.tool()
def log_json(topic: str, payload: Dict[str, Any]) -> Dict[str, Any]:
    if foxglove is None:
        raise RuntimeError("foxglove-sdk not installed: pip install foxglove-sdk")
    foxglove.log(topic, payload)
    return {"ok": True}


# -----------------------------
# Entrypoint for stdio
# -----------------------------
if __name__ == "__main__":
    transport = sys.argv[1] if len(sys.argv) > 1 else "stdio"
    mcp.run(transport=transport)
