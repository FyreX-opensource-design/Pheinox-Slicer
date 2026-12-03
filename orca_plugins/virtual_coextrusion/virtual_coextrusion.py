# /// script
# requires-python = ">=3.9"
# dependencies = []
#
# [tool.orcaslicer.plugin]
# name = "Virtual Coextrusion"
# description = "Wall-shift virtual coextrusion for two or three filaments. Each layer one tool prints the wall, offset so both colors stay visible."
# author = "preFlight"
# version = "1.0.0"
# ///
"""Wall-shift virtual coextrusion for OrcaSlicer.

This is the preFlight wall-shift coextrusion pass, packaged as an OrcaSlicer
slicing-pipeline plugin. On each layer one of the chosen tools owns the wall.
The first tool stays on the original path. The second is translated by about
half a nozzle diameter along the rotation. A third is translated the same
distance perpendicular to that line. Inner walls, gap fill, and infill in the
same region move onto that layer's tool and take the same shift, so the shell
stays nested and the outer bead bonds to its own filament.

preFlight does this on painted islands inside the slicer. Orca's plugin API
exposes extrusion paths as read-only, so this plugin edits the exported G-code
at ``psGCodePostProcess``. The on-screen G-code preview is the file from before
that step. A region limit is an object name, not a paint mask: leave Objects
blank to process the whole plate, or type an object name to process only that
object. Split a painted patch into its own object when only that patch should
coextrude.

Install
-------
Copy this folder to the OrcaSlicer data directory's ``orca_plugins`` folder
(or use Plugins → Install local plugin on this file). Enable the plugin, open
its Config tab, set the tools, and add ``Virtual Coextrusion`` to the process
preset's ``slicing_pipeline_plugin`` list (Others → Slicing pipeline plugin).

Use a printer profile that already contains every tool. A prime tower gives
each tool a real toolchange and purge on every layer; a tool that would not
otherwise print that layer gets a plain ``T`` / ``M620`` change instead of the
preset's full toolchange script.

The same file can post-process a G-code from the command line::

    python virtual_coextrusion.py model.gcode config.json

``config.json`` is the capability config (see ``get_default_config``).
``python virtual_coextrusion.py --self-test`` checks the shift rules.
"""

from __future__ import annotations

import json
import math
import re
import sys
from dataclasses import dataclass, field

try:
    import orca
except ImportError:  # command-line post-process and the self-test have no host
    orca = None

MARKER = "; virtual_coextrusion applied"
OUTER_FEATURES = {"outer wall", "overhang wall"}
INNER_FEATURES = {"inner wall", "gap infill"}
INFILL_FEATURES = {
    "sparse infill",
    "internal solid infill",
    "solid infill",
    "top surface",
    "bottom surface",
}
END_MARKERS = (
    "; filament used",
    "; total filament used",
    ";end gcode",
    "; end gcode",
    ";executable_block_end",
    "; executable_block_end",
)
MOTION_RE = re.compile(r"^G0*([0123])\b", re.IGNORECASE)
AXIS_RE = re.compile(r"([A-Za-z])\s*(-?(?:\d+\.?\d*|\.\d+))")
TOOL_RE = re.compile(r"^T(\d+)\b", re.IGNORECASE)
M620_RE = re.compile(r"^M620\s+S(\d+)([A-Za-z]*)", re.IGNORECASE)
ACTIVATE_RE = re.compile(r"^ACTIVATE_EXTRUDER\s+EXTRUDER=extruder(\d+)\b", re.IGNORECASE)
TYPE_RE = re.compile(r"^;\s*(?:TYPE|FEATURE):\s*(.+?)\s*$", re.IGNORECASE)
OBJECT_START_RE = re.compile(r"^;\s*(?:start )?printing object[,:]?\s*(.+?)\s+id:", re.IGNORECASE)
OBJECT_STOP_RE = re.compile(r"^;\s*stop printing object\b", re.IGNORECASE)
NOZZLE_RE = re.compile(r"^;\s*nozzle_diameter\s*=\s*(.+)$", re.IGNORECASE)
LAYER_CHANGE_RE = re.compile(r"^;\s*(?:CHANGE_LAYER|LAYER_CHANGE)\s*$", re.IGNORECASE)
LAYER_INDEX_RE = re.compile(r"^;\s*LAYER:\s*\d+\s*$", re.IGNORECASE)


def reach_mm(nozzle_mm: float) -> float:
    """Half a nozzle diameter, clamped the way ``coex_wall_shift_mm`` clamps it."""
    return min(0.5, max(0.15, 0.5 * float(nozzle_mm)))


def wall_shift_mm(filament: int, tools: list[int], rotation_deg: float, nozzle_mm: float) -> tuple[float, float]:
    """XY offset of ``filament`` for this coextrusion set.

    Tool 0 of the set stays put. Tool 1 moves along the rotation. Tool 2 moves
    perpendicular to that line (90 degrees counterclockwise).
    """
    if len(tools) < 2 or filament == tools[0]:
        return (0.0, 0.0)
    reach = reach_mm(nozzle_mm)
    rad = math.radians(float(rotation_deg))
    along_x = math.cos(rad)
    along_y = math.sin(rad)
    if filament == tools[1]:
        return (along_x * reach, along_y * reach)
    if len(tools) >= 3 and filament == tools[2]:
        return (-along_y * reach, along_x * reach)
    return (0.0, 0.0)


def layer_tool(tools: list[int], schedule: list[int], layer_index: int) -> int:
    """Which tool owns this layer. A schedule of two or more entries wins."""
    if len(schedule) >= 2:
        return schedule[layer_index % len(schedule)]
    return tools[layer_index % len(tools)]


def _as_ints(value) -> list[int]:
    if value is None:
        return []
    if isinstance(value, str):
        parts = re.split(r"[,;\s]+", value.strip())
    elif isinstance(value, (list, tuple)):
        parts = list(value)
    else:
        parts = [value]
    out = []
    for part in parts:
        if isinstance(part, str):
            part = part.strip()
            if not part:
                continue
            part = re.sub(r"^[Tt]", "", part)
            out.append(int(part))
        else:
            out.append(int(part))
    return out


def _as_names(value) -> list[str]:
    if value is None:
        return []
    if isinstance(value, str):
        parts = value.split(",")
    elif isinstance(value, (list, tuple)):
        parts = [str(part) for part in value]
    else:
        parts = [str(value)]
    return [part.strip() for part in parts if part.strip()]


def _as_bool(value, default: bool) -> bool:
    if value is None:
        return default
    if isinstance(value, str):
        return value.strip().lower() not in ("0", "false", "no", "off", "")
    return bool(value)


def _normalize_group(raw: dict) -> dict:
    tools = _as_ints(raw.get("tools"))
    # One slot per tool, matching a preFlight coextruded swatch (2 or 3).
    if len(tools) > 3:
        tools = tools[:3]
    return {
        "tools": tools,
        "rotation_deg": float(raw.get("rotation_deg") or 0.0),
        "nozzle_mm": float(raw.get("nozzle_mm") or 0.0),
        "objects": _as_names(raw.get("objects")),
        "schedule": _as_ints(raw.get("schedule")),
        "shift_inner": _as_bool(raw.get("shift_inner"), True),
        "shift_infill": _as_bool(raw.get("shift_infill"), True),
    }


def normalize_config(config: dict | None) -> dict:
    """Accept either the flat config form or ``{"groups": [...]}``."""
    if not isinstance(config, dict):
        config = {}
    if isinstance(config.get("groups"), list):
        groups = [_normalize_group(group) for group in config["groups"] if isinstance(group, dict)]
    else:
        groups = [_normalize_group(config)]
    groups = [group for group in groups if 2 <= len(group["tools"]) <= 3]
    return {"enabled": _as_bool(config.get("enabled"), False), "groups": groups}


def fmt(number: float) -> str:
    if abs(number) < 5e-7:
        number = 0.0
    text = f"{number:.3f}".rstrip("0").rstrip(".")
    if text in ("", "-0"):
        return "0"
    return text


def feature_class(name: str) -> str:
    key = name.strip().lower()
    if key in OUTER_FEATURES:
        return "outer"
    if key in INNER_FEATURES:
        return "inner"
    if key in INFILL_FEATURES:
        return "infill"
    return "other"


def _object_allowed(name: str | None, wanted: list[str]) -> bool:
    if not wanted:
        return True
    if not name:
        return False
    return any(part in name for part in wanted)


@dataclass
class Cmd:
    raw: str
    kind: str = "other"  # other, motion, tool, m620, m621
    layer: int = -1
    tool: int = 0
    feature: str = ""
    obj: str | None = None
    wipe: bool = False
    g: int | None = None
    params: dict = field(default_factory=dict)
    had_x: bool = False
    had_y: bool = False
    had_z: bool = False
    end_x: float | None = None
    end_y: float | None = None
    end_z: float | None = None
    e_emit: float | None = None
    e_was_absolute: bool = False
    path_extrude: bool = False
    keeps_tool: bool = False
    payload: bool = False
    group: int = -1
    omit: bool = False
    rewrite: bool = False
    dx: float = 0.0
    dy: float = 0.0

    def render(self) -> str:
        if not self.rewrite or self.g is None:
            return self.raw
        letters = []
        emitted = set()

        def put(letter: str, value: float) -> None:
            letters.append(f"{letter}{fmt(value)}")
            emitted.add(letter)

        had_xy = self.had_x or self.had_y or self.g in (2, 3)
        if had_xy and self.end_x is not None and self.end_y is not None:
            put("X", self.end_x + self.dx)
            put("Y", self.end_y + self.dy)
        elif self.had_x and self.end_x is not None:
            put("X", self.end_x + self.dx)
        elif self.had_y and self.end_y is not None:
            put("Y", self.end_y + self.dy)
        if self.had_z and self.end_z is not None:
            put("Z", self.end_z)
        for letter in ("I", "J", "R"):
            if letter in self.params:
                put(letter, self.params[letter])
        if self.e_emit is not None and ("E" in self.params or self.e_was_absolute):
            put("E", self.e_emit)
        if "F" in self.params:
            put("F", self.params["F"])
        for letter, value in self.params.items():
            if letter not in emitted and letter not in "XYZIJREF":
                put(letter, value)
        comment = ""
        if ";" in self.raw:
            comment = " " + self.raw[self.raw.index(";") :].rstrip()
        body = " ".join(letters)
        return f"G{self.g} {body}{comment}".rstrip()


def _header_nozzles(lines: list[str]) -> list[float]:
    for line in lines:
        match = NOZZLE_RE.match(line.strip())
        if not match:
            continue
        nozzles = []
        for part in match.group(1).split(","):
            part = part.strip()
            if not part:
                continue
            try:
                nozzles.append(float(part))
            except ValueError:
                break
        if nozzles:
            return nozzles
    return []


def _relative_from_header(lines: list[str]) -> bool | None:
    for line in lines:
        stripped = line.strip()
        match = re.match(r"^;\s*use_relative_e_distances\s*=\s*(\d+)", stripped, re.IGNORECASE)
        if match:
            return match.group(1) != "0"
    return None


def _is_end_marker(line: str) -> bool:
    lowered = line.strip().lower()
    return any(lowered.startswith(marker) for marker in END_MARKERS)


def _parse(lines: list[str]) -> tuple[list[Cmd], str]:
    """Parse motion, tracking tool, feature, object, wipe, and extrusion deltas."""
    relative = _relative_from_header(lines)
    if relative is None:
        relative = True
    saw_absolute = False
    e_pos = 0.0
    x = y = z = None
    tool = 0
    feature = ""
    obj = None
    wipe = False
    layer = -1
    seen_layer_change = any(LAYER_CHANGE_RE.match(line.strip()) for line in lines)
    cmds: list[Cmd] = []
    footer = False

    for raw in lines:
        stripped = raw.strip()
        if footer:
            cmds.append(Cmd(raw=raw, layer=-2, tool=tool, feature=feature, obj=obj))
            continue
        if _is_end_marker(stripped):
            footer = True
            cmds.append(Cmd(raw=raw, layer=-2, tool=tool, feature=feature, obj=obj))
            continue

        if LAYER_CHANGE_RE.match(stripped) or (not seen_layer_change and LAYER_INDEX_RE.match(stripped)):
            layer += 1
            feature = ""
            obj = None
            wipe = False

        upper = stripped.upper()
        if upper.startswith("G91") and not upper.startswith("G91.1"):
            raise ValueError("Relative XYZ (G91) is not supported.")
        if upper.startswith("M82"):
            relative = False
        elif upper.startswith("M83"):
            relative = True

        if OBJECT_STOP_RE.match(stripped):
            obj = None
        else:
            started = OBJECT_START_RE.match(stripped)
            if started:
                obj = started.group(1).strip().rstrip(",")

        typed = TYPE_RE.match(stripped)
        if typed:
            feature = typed.group(1).strip()
        if stripped.upper().startswith(";WIPE_START"):
            wipe = True
        elif stripped.upper().startswith(";WIPE_END"):
            wipe = False

        cmd = Cmd(raw=raw, layer=layer, tool=tool, feature=feature, obj=obj, wipe=wipe)
        tool_match = TOOL_RE.match(stripped)
        m620 = M620_RE.match(stripped)
        activate = ACTIVATE_RE.match(stripped)
        if m620:
            tool = int(m620.group(1))
            cmd.kind = "m620"
            cmd.tool = tool
        elif upper.startswith("M621"):
            cmd.kind = "m621"
        elif tool_match and not stripped.upper().startswith("M"):
            tool = int(tool_match.group(1))
            cmd.kind = "tool"
            cmd.tool = tool
        elif activate:
            tool = int(activate.group(1))
            cmd.kind = "tool"
            cmd.tool = tool
        else:
            g92 = re.match(r"^G92\b", stripped, re.IGNORECASE)
            motion = MOTION_RE.match(stripped)
            code = stripped.split(";", 1)[0]
            axes = {match.group(1).upper(): float(match.group(2)) for match in AXIS_RE.finditer(code)}
            # The command word itself (G1, G92) matches the axis scanner. It is not an axis.
            axes.pop("G", None)
            if g92 and "E" in axes:
                e_pos = axes["E"]
            elif motion:
                cmd.kind = "motion"
                cmd.g = int(motion.group(1))
                cmd.params = axes
                cmd.had_x = "X" in axes
                cmd.had_y = "Y" in axes
                cmd.had_z = "Z" in axes
                if cmd.had_x:
                    x = axes["X"]
                if cmd.had_y:
                    y = axes["Y"]
                if cmd.had_z:
                    z = axes["Z"]
                cmd.end_x, cmd.end_y, cmd.end_z = x, y, z
                if "E" in axes:
                    if relative:
                        cmd.e_emit = axes["E"]
                    else:
                        cmd.e_emit = axes["E"] - e_pos
                        e_pos = axes["E"]
                        cmd.e_was_absolute = True
                        saw_absolute = True
                    has_xy = cmd.had_x or cmd.had_y or cmd.g in (2, 3)
                    cmd.path_extrude = has_xy and cmd.e_emit > 1e-9
                    cmd.keeps_tool = cmd.path_extrude and not wipe
        cmds.append(cmd)

    style = "t"
    joined = "\n".join(lines)
    if re.search(r"(?m)^M620\s+S\d+", joined):
        style = "bambu"
    elif re.search(r"(?m)^ACTIVATE_EXTRUDER\s", joined) and not re.search(r"(?m)^T\d+\b", joined):
        style = "klipper"
    return cmds, style, saw_absolute


def _toolchange_lines(tool: int, style: str) -> list[str]:
    if style == "bambu":
        return [f"M620 S{tool}A", f"T{tool}", f"M621 S{tool}A"]
    if style == "klipper":
        return [f"ACTIVATE_EXTRUDER EXTRUDER=extruder{tool}"]
    return [f"T{tool}"]


def _mark_payload(cmds: list[Cmd], groups: list[dict]) -> None:
    for cmd in cmds:
        if not cmd.path_extrude or cmd.wipe or cmd.layer < 0:
            continue
        kind = feature_class(cmd.feature)
        for index, group in enumerate(groups):
            if cmd.tool not in group["tools"]:
                continue
            if not _object_allowed(cmd.obj, group["objects"]):
                continue
            if kind == "outer":
                pass
            elif kind == "inner" and group["shift_inner"]:
                pass
            elif kind == "infill" and group["shift_infill"]:
                pass
            else:
                continue
            cmd.payload = True
            cmd.group = index
            break


def _runs(cmds: list[Cmd], begin: int, end: int) -> list[tuple[int, int]]:
    """Inclusive spans of payload motion that share a tool and a coextrusion set."""
    anchors = [i for i in range(begin, end) if cmds[i].payload]
    if not anchors:
        return []
    clusters: list[list[int]] = [[anchors[0]]]
    for previous, current in zip(anchors, anchors[1:]):
        same = cmds[previous].tool == cmds[current].tool and cmds[previous].group == cmds[current].group
        blocked = False
        if same:
            for index in range(previous + 1, current):
                if cmds[index].kind in ("tool", "m620", "m621") or (
                    cmds[index].path_extrude and not cmds[index].payload
                ):
                    blocked = True
                    break
        if not same or blocked:
            clusters.append([current])
        else:
            clusters[-1].append(current)

    spans = []
    for cluster in clusters:
        first = cluster[0]
        start = first
        index = first - 1
        while index >= begin:
            cmd = cmds[index]
            if cmd.kind in ("tool", "m620", "m621") or cmd.path_extrude or cmd.wipe:
                break
            if cmd.kind == "motion" or TYPE_RE.match(cmd.raw.strip()) or cmd.raw.strip().upper().startswith(";WIDTH"):
                start = index
                index -= 1
                continue
            break
        spans.append((start, cluster[-1]))
    return spans


def _nozzle_for(group: dict, tool: int, header_nozzles: list[float]) -> float:
    if group["nozzle_mm"] > 0:
        return group["nozzle_mm"]
    if not header_nozzles:
        return 0.4
    index = min(max(tool, 0), len(header_nozzles) - 1)
    return header_nozzles[index]


def _render_span(cmds: list[Cmd], start: int, end: int, dx: float, dy: float, rewrite_e: bool) -> list[str]:
    lines = []
    for index in range(start, end + 1):
        cmd = cmds[index]
        if cmd.kind == "motion" and cmd.g is not None and (dx or dy or (rewrite_e and cmd.e_was_absolute)):
            cmd.dx = dx
            cmd.dy = dy
            cmd.rewrite = True
            lines.append(cmd.render())
            cmd.rewrite = False
        else:
            lines.append(cmd.raw)
    return lines


@dataclass
class Block:
    tool: int
    change: list[int] = field(default_factory=list)
    body_start: int = 0
    body_end: int = 0  # exclusive


def _blocks(cmds: list[Cmd], begin: int, end: int) -> list[Block]:
    blocks: list[Block] = []
    current = Block(tool=cmds[begin].tool if begin < end else 0, body_start=begin, body_end=begin)
    index = begin
    while index < end:
        cmd = cmds[index]
        if cmd.kind == "m620":
            if current.body_start != index or current.change:
                current.body_end = index
                blocks.append(current)
            change = [index]
            tool = cmd.tool
            index += 1
            while index < end and cmds[index].kind != "m621":
                # A travel or extrusion belongs to the tool body, not the swap.
                if cmds[index].kind in ("motion", "m620"):
                    break
                if cmds[index].kind == "tool":
                    tool = cmds[index].tool
                change.append(index)
                index += 1
                if len(change) > 8:
                    break
            if index < end and cmds[index].kind == "m621":
                change.append(index)
                index += 1
            current = Block(tool=tool, change=change, body_start=index, body_end=index)
            continue
        if cmd.kind == "tool":
            if current.body_start != index or current.change:
                current.body_end = index
                blocks.append(current)
            current = Block(tool=cmd.tool, change=[index], body_start=index + 1, body_end=index + 1)
            index += 1
            continue
        current.body_end = index + 1
        index += 1
    current.body_end = end
    blocks.append(current)
    return blocks


def process_gcode(text: str, config: dict | None) -> tuple[str, str]:
    """Return ``(gcode, message)``. The input is unchanged when the message says it was skipped."""
    cfg = normalize_config(config)
    if not cfg["enabled"]:
        return text, "Virtual coextrusion is off. Enable it in the plugin config."
    if not cfg["groups"]:
        return text, "Virtual coextrusion skipped: set two or three tools (T0 is the first filament)."
    if MARKER in text:
        return text, "Virtual coextrusion skipped: this file was already processed."

    newline = "\r\n" if "\r\n" in text else "\n"
    lines = text.splitlines()
    try:
        cmds, style, rewrite_e = _parse(lines)
    except ValueError as exc:
        return text, f"Virtual coextrusion failed: {exc}"

    groups = cfg["groups"]
    _mark_payload(cmds, groups)
    nozzles = _header_nozzles(lines)

    layer_bounds: dict[int, list[int]] = {}
    for index, cmd in enumerate(cmds):
        if cmd.layer < 0:
            continue
        bounds = layer_bounds.setdefault(cmd.layer, [index, index + 1])
        bounds[1] = index + 1

    inserts: dict[int, list[str]] = {}
    shifted = 0
    rehomed = 0
    layers_touched = 0

    for layer_index, (begin, end) in layer_bounds.items():
        spans = _runs(cmds, begin, end)
        if not spans:
            continue
        blocks = _blocks(cmds, begin, end)
        layer_shifted = 0
        layer_rehomed = 0
        pending: dict[int, list[str]] = {}

        for start, stop in spans:
            anchor = next(i for i in range(start, stop + 1) if cmds[i].payload)
            group = groups[cmds[anchor].group]
            active = layer_tool(group["tools"], group["schedule"], layer_index)
            dx, dy = wall_shift_mm(active, group["tools"], group["rotation_deg"], _nozzle_for(group, active, nozzles))
            home = cmds[anchor].tool
            rendered = _render_span(cmds, start, stop, dx, dy, rewrite_e)
            if home == active and dx == 0.0 and dy == 0.0 and not rewrite_e:
                continue
            if home == active:
                for offset, line in enumerate(rendered):
                    target = cmds[start + offset]
                    if line != target.raw:
                        target.rewrite = True
                        target.dx = dx
                        target.dy = dy
                        layer_shifted += 1 if target.path_extrude else 0
            else:
                for index in range(start, stop + 1):
                    cmds[index].omit = True
                pending.setdefault(active, []).extend(rendered)
                layer_rehomed += sum(1 for index in range(start, stop + 1) if cmds[index].path_extrude)

        if not layer_shifted and not layer_rehomed:
            continue
        layers_touched += 1
        shifted += layer_shifted
        rehomed += layer_rehomed

        fed_blocks: set[int] = set()
        for active, rendered in pending.items():
            homes = [block for block in blocks if block.tool == active]
            if homes:
                block = homes[-1]
                fed_blocks.add(id(block))
                insert_at = block.body_end
                for index in range(block.body_start, block.body_end):
                    if cmds[index].raw.strip().upper().startswith(";WIPE_START"):
                        insert_at = index
                        break
            else:
                insert_at = end
                rendered = _toolchange_lines(active, style) + rendered
            inserts.setdefault(insert_at, []).extend(["; virtual coextrusion", *rendered])

        for block in blocks:
            alive = id(block) in fed_blocks or any(
                cmds[index].keeps_tool and not cmds[index].omit for index in range(block.body_start, block.body_end)
            )
            if alive or not block.change:
                continue
            # This tool's walls left for the layer's coextrusion tool. Drop the
            # toolchange and its wipe so the printer does not swap filament for
            # an empty visit. Temperature and other non-motion lines stay.
            for index in block.change:
                cmds[index].omit = True
            wiping = False
            for index in range(block.body_start, block.body_end):
                token = cmds[index].raw.strip().upper()
                if token.startswith(";WIPE_START"):
                    wiping = True
                if cmds[index].kind == "motion" or wiping or token.startswith(";WIPE"):
                    cmds[index].omit = True
                if token.startswith(";WIPE_END"):
                    wiping = False

    if layers_touched == 0:
        return text, "Virtual coextrusion: no matching walls found for the configured tools and objects."

    # Dropping or inserting a toolchange must not leak into the next path.
    # A wall that stayed on its original tool is printed with that tool, even
    # when the previous layer ended on the other coextrusion filament.
    restores = _restore_tools(cmds, inserts, style)

    if rewrite_e:
        for cmd in cmds:
            if cmd.e_was_absolute and cmd.kind == "motion" and not cmd.omit:
                cmd.rewrite = True
            if cmd.raw.strip().upper().startswith("M82"):
                cmd.raw = "M83 ; virtual coextrusion relative extrusion"
                cmd.rewrite = False

    out = []
    if cmds:
        out.append(cmds[0].raw)
        note = (
            f"{MARKER} tools="
            + " | ".join(",".join(str(tool) for tool in group["tools"]) for group in groups)
        )
        out.append(note)
        first = 1
    else:
        first = 0
    for index in range(first, len(cmds)):
        out.extend(inserts.get(index, []))
        out.extend(restores.get(index, []))
        cmd = cmds[index]
        if cmd.omit:
            continue
        out.append(cmd.render() if cmd.rewrite else cmd.raw)
    out.extend(inserts.get(len(cmds), []))
    rendered = newline.join(out)
    if text.endswith(("\n", "\r\n")):
        rendered += newline
    message = (
        f"Virtual coextrusion: shifted {shifted} paths, rehomed {rehomed} paths "
        f"across {layers_touched} layers."
    )
    return rendered, message


def _tool_in_line(line: str) -> int | None:
    stripped = line.strip()
    match = M620_RE.match(stripped) or TOOL_RE.match(stripped) or ACTIVATE_RE.match(stripped)
    if match is None:
        return None
    return int(match.group(1))


def _approach_start(cmds: list[Cmd], extrude_at: int) -> int:
    """Index of the travel that leads into this extrusion, so the toolchange precedes it."""
    layer = cmds[extrude_at].layer
    index = extrude_at
    while index > 0:
        prev = cmds[index - 1]
        if prev.layer != layer:
            break
        if prev.omit:
            index -= 1
            continue
        if prev.kind in ("tool", "m620", "m621") or prev.path_extrude:
            break
        if prev.kind == "motion" or prev.raw.strip().startswith(";"):
            index -= 1
            continue
        break
    return index


def _restore_tools(cmds: list[Cmd], inserts: dict[int, list[str]], style: str) -> dict[int, list[str]]:
    physical = 0
    restores: dict[int, list[str]] = {}
    for index, cmd in enumerate(cmds):
        for line in inserts.get(index, []):
            switched = _tool_in_line(line)
            if switched is not None:
                physical = switched
        if cmd.omit:
            continue
        if cmd.kind in ("tool", "m620"):
            physical = cmd.tool
            continue
        if not cmd.path_extrude or cmd.tool == physical:
            continue
        restores.setdefault(_approach_start(cmds, index), []).extend(_toolchange_lines(cmd.tool, style))
        physical = cmd.tool
    return restores


def default_config() -> dict:
    return {
        "enabled": False,
        "tools": [0, 1],
        "rotation_deg": 0.0,
        "nozzle_mm": 0.0,
        "objects": "",
        "schedule": "",
        "shift_inner": True,
        "shift_infill": True,
    }


CONFIG_UI = """<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<style>
  body { margin: 0; color: var(--orca-fg); background: var(--orca-bg);
         font-family: var(--orca-font); font-size: 13px; }
  main { padding: 16px 18px 24px; max-width: 640px; }
  h2 { font-size: 16px; margin: 0 0 8px; }
  p { color: var(--orca-muted); line-height: 1.45; margin: 0 0 12px; }
  label { display: block; margin: 12px 0 4px; }
  .check label { display: inline; margin: 0; }
  .row { display: flex; gap: 8px; align-items: center; margin: 8px 0; }
  input[type="text"], input[type="number"] {
    width: 100%; box-sizing: border-box; padding: 6px 8px;
  }
  .check { display: flex; gap: 8px; align-items: center; margin: 8px 0; }
  button { margin-top: 16px; padding: 6px 14px; }
  #status { margin-top: 10px; min-height: 1.2em; }
</style>
</head>
<body>
<main>
  <h2>Virtual coextrusion</h2>
  <p>On each layer one tool prints the walls. The first tool keeps the original
  path. The second shifts by about half a nozzle diameter along the rotation.
  A third shifts perpendicular to that line, so the colors show together on
  the surface. Inner walls and infill follow that tool unless you turn them off.</p>
  <p>Objects limits the pass to G-code object names that contain the text
  (comma-separated). Leave it blank for the whole plate. A prime tower lets
  every tool purge on the layers it takes over.</p>
  <div class="check"><input id="enabled" type="checkbox"><label for="enabled">Enable</label></div>
  <label for="tools">Tools, 0-based (T0 is the first filament). Two or three.</label>
  <input id="tools" type="text" placeholder="0, 1">
  <label for="rotation">Rotation (degrees)</label>
  <input id="rotation" type="number" step="1" value="0">
  <label for="nozzle">Nozzle diameter (mm). 0 uses the G-code header, then 0.4.</label>
  <input id="nozzle" type="number" step="0.05" value="0">
  <label for="objects">Objects</label>
  <input id="objects" type="text" placeholder="optional object name">
  <label for="schedule">Layer schedule. Blank alternates the tools in order.</label>
  <input id="schedule" type="text" placeholder="0, 0, 1">
  <div class="check"><input id="inner" type="checkbox" checked><label for="inner">Move inner walls and gap fill onto the layer tool</label></div>
  <div class="check"><input id="infill" type="checkbox" checked><label for="infill">Move infill onto the layer tool</label></div>
  <button id="save" type="button">Save</button>
  <div id="status"></div>
</main>
<script>
  function parseList(text) {
    return text.split(/[,;\\s]+/).map(function (part) {
      return part.trim().replace(/^[Tt]/, "");
    }).filter(Boolean).map(function (part) { return parseInt(part, 10); })
      .filter(function (n) { return !isNaN(n); });
  }
  function load() {
    var cfg = (window.orca && window.orca.getConfig && window.orca.getConfig()) || {};
    if (typeof cfg === "string") {
      try { cfg = JSON.parse(cfg); } catch (e) { cfg = {}; }
    }
    document.getElementById("enabled").checked = !!cfg.enabled;
    var tools = cfg.tools;
    document.getElementById("tools").value = Array.isArray(tools) ? tools.join(", ") : (tools || "0, 1");
    document.getElementById("rotation").value = cfg.rotation_deg || 0;
    document.getElementById("nozzle").value = cfg.nozzle_mm || 0;
    var objects = cfg.objects;
    document.getElementById("objects").value = Array.isArray(objects) ? objects.join(", ") : (objects || "");
    var schedule = cfg.schedule;
    document.getElementById("schedule").value = Array.isArray(schedule) ? schedule.join(", ") : (schedule || "");
    document.getElementById("inner").checked = cfg.shift_inner !== false;
    document.getElementById("infill").checked = cfg.shift_infill !== false;
  }
  function save() {
    var config = {
      enabled: document.getElementById("enabled").checked,
      tools: parseList(document.getElementById("tools").value),
      rotation_deg: parseFloat(document.getElementById("rotation").value) || 0,
      nozzle_mm: parseFloat(document.getElementById("nozzle").value) || 0,
      objects: document.getElementById("objects").value.trim(),
      schedule: parseList(document.getElementById("schedule").value),
      shift_inner: document.getElementById("inner").checked,
      shift_infill: document.getElementById("infill").checked
    };
    if (config.enabled && (config.tools.length < 2 || config.tools.length > 3)) {
      document.getElementById("status").textContent = "Enter two or three tools.";
      return;
    }
    window.orca.saveConfig(config);
    document.getElementById("status").textContent = "Saved.";
  }
  document.getElementById("save").onclick = save;
  load();
</script>
</body>
</html>
"""


if orca is not None:

    class VirtualCoextrusion(orca.slicing.SlicingPipelineCapabilityBase):
        def get_name(self):
            return "Virtual Coextrusion"

        def get_default_config(self):
            return default_config()

        def has_config_ui(self):
            return True

        def get_config_ui(self):
            return CONFIG_UI

        def execute(self, ctx):
            if ctx.step != orca.slicing.Step.psGCodePostProcess:
                return orca.ExecutionResult.success()
            path = getattr(ctx, "gcode_path", None)
            if not path:
                return orca.ExecutionResult.skipped("No G-code path.")
            try:
                if ctx.cancelled():
                    return orca.ExecutionResult.skipped("Cancelled.")
            except Exception:
                pass
            try:
                with open(path, "r", encoding="utf-8", errors="replace") as handle:
                    original = handle.read()
            except OSError as exc:
                return orca.ExecutionResult.failure(
                    orca.PluginResult.RecoverableError, f"Could not read G-code: {exc}"
                )
            try:
                stored = self.get_config() or "{}"
                if not isinstance(stored, str):
                    stored = json.dumps(stored)
                stored = json.loads(stored)
            except (json.JSONDecodeError, TypeError) as exc:
                return orca.ExecutionResult.failure(
                    orca.PluginResult.RecoverableError, f"Plugin config is not valid JSON: {exc}"
                )
            merged = default_config()
            if isinstance(stored, dict):
                merged.update(stored)
            try:
                updated, message = process_gcode(original, merged)
            except Exception as exc:  # a bad file should fail the export, not crash the slicer
                return orca.ExecutionResult.failure(orca.PluginResult.RecoverableError, str(exc))
            if message.startswith("Virtual coextrusion failed"):
                return orca.ExecutionResult.failure(orca.PluginResult.RecoverableError, message)
            if updated == original:
                return orca.ExecutionResult.success(message)
            try:
                with open(path, "w", encoding="utf-8", newline="") as handle:
                    handle.write(updated)
            except OSError as exc:
                return orca.ExecutionResult.failure(
                    orca.PluginResult.RecoverableError, f"Could not write G-code: {exc}"
                )
            return orca.ExecutionResult.success(message)

    @orca.plugin
    class VirtualCoextrusionPlugin(orca.base):
        def register_capabilities(self):
            orca.register_capability(VirtualCoextrusion)


def _self_test() -> None:
    def xy_of(line: str) -> tuple[float, float] | None:
        code = line.split(";", 1)[0]
        axes = {m.group(1).upper(): float(m.group(2)) for m in AXIS_RE.finditer(code)}
        if "X" in axes and "Y" in axes:
            return (axes["X"], axes["Y"])
        return None

    base = "\n".join(
        [
            "; header",
            "; nozzle_diameter = 0.4,0.4,0.4",
            "M83",
            ";LAYER_CHANGE",
            ";Z:0.2",
            "; printing object Body id:0 copy 0",
            ";TYPE:Outer wall",
            "G1 F3000",
            "G1 X10 Y10 Z0.2",
            "G1 X20 Y10 E1.0",
            "G1 Y20 E1.0",
            ";TYPE:Inner wall",
            "G1 X12 Y12 F9000",
            "G1 X18 Y12 E0.5",
            ";TYPE:Sparse infill",
            "G1 X14 Y14 E0.2",
            ";TYPE:Bridge",
            "G1 X15 Y15 E0.2",
            ";TYPE:Support",
            "G1 X1 Y1 F9000",
            "G1 X2 Y1 E0.3",
            "; stop printing object Body id:0 copy 0",
            "T1",
            "; printing object Body id:0 copy 0",
            ";TYPE:Outer wall",
            "G1 X30 Y10 F9000",
            "G1 X40 Y10 E1.0",
            ";TYPE:Prime tower",
            "G1 X0 Y0 F9000",
            "G1 X1 Y0 E0.2",
            "; stop printing object Body id:0 copy 0",
            ";LAYER_CHANGE",
            ";Z:0.4",
            "; printing object Body id:0 copy 0",
            ";TYPE:Outer wall",
            "G1 X10 Y10 Z0.4",
            "G1 X20 Y10 E1.0",
            "G1 Y20 E1.0",
            "T1",
            ";TYPE:Outer wall",
            "G1 X30 Y10 F9000",
            "G1 X40 Y10 E1.0",
            ";TYPE:Overhang wall",
            "G1 X40 Y20 E0.4",
            "; stop printing object Body id:0 copy 0",
            ";LAYER_CHANGE",
            ";Z:0.6",
            "; printing object Body id:0 copy 0",
            ";TYPE:Outer wall",
            "G1 X10 Y10 Z0.6",
            "G1 X20 Y10 E1.0",
            "T2",
            ";TYPE:Outer wall",
            "G1 X50 Y10 F9000",
            "G1 X60 Y10 E1.0",
            "; stop printing object Body id:0 copy 0",
            "; filament used [cm] = 1",
            "M84",
            "",
        ]
    )

    # Layer 0 stays with T0 unshifted, and T1's wall joins it. The prime tower stays on T1.
    out, message = process_gcode(
        base, {"enabled": True, "tools": [0, 1], "rotation_deg": 0, "nozzle_mm": 0.4, "shift_infill": True}
    )
    assert MARKER in out, message
    layer0, layer1, layer2 = out.split(";LAYER_CHANGE")[1:]
    # Bridge, support, and the prime tower are not coextrusion paths.
    assert "X15 Y15 E0.2" in layer0 or "X15 Y15 E0.2" in layer0.replace("  ", " ")
    assert "X2 Y1 E0.3" in layer0
    assert "X1 Y0 E0.2" in layer0
    assert "T1" in layer0  # prime tower keeps the second tool
    # T1's outer wall was rehomed onto T0, still unshifted because T0 is the first tool.
    before_t1 = layer0.split("T1", 1)[0]
    assert "X40 Y10" in before_t1
    assert "X18 Y12" in before_t1  # inner wall stayed with the layer tool
    assert "X14 Y14" in before_t1

    # Layer 1 is T1's turn: everything shifts +0.2 mm in X (half of a 0.4 mm nozzle).
    assert "T1" in layer1
    assert "X10.2 Y10" in layer1
    assert "X20.2 Y10" in layer1
    assert "X30.2 Y10" in layer1
    assert "X40.2 Y10" in layer1
    assert "X40.2 Y20" in layer1  # overhang wall is an outer wall
    # The modal Y-only move must carry the shifted X, or it would inherit the wrong position.
    assert "X20.2 Y20" in layer1
    t0_part = layer1.split("T1", 1)[0]
    assert "X10 Y10" not in t0_part
    assert "rehomed" in message

    # A third tool on layer 2 shifts perpendicular to the rotation: +Y, not +X.
    tri, tri_message = process_gcode(
        base,
        {"enabled": True, "tools": [0, 1, 2], "rotation_deg": 0, "nozzle_mm": 0.4, "shift_inner": False, "shift_infill": False},
    )
    tri2 = tri.split(";LAYER_CHANGE")[3]
    assert "X10 Y10.2" in tri2, tri_message
    assert "X60 Y10.2" in tri2
    # Inner walls were left on their original tool and original path.
    tri0 = tri.split(";LAYER_CHANGE")[1]
    assert "X18 Y12 E0.5" in tri0

    # Rotation 90 points tool 1's shift along +Y.
    turned, _ = process_gcode(base, {"enabled": True, "tools": [0, 1], "rotation_deg": 90, "nozzle_mm": 0.4})
    turned1 = turned.split(";LAYER_CHANGE")[2]
    assert "X10 Y10.2" in turned1
    assert "X40 Y10.2" in turned1

    # Object filter leaves other names alone. Schedule holds tool 0 for two layers.
    named = "\n".join(
        [
            "M83",
            ";LAYER_CHANGE",
            "; printing object Keep id:0 copy 0",
            ";TYPE:Outer wall",
            "G1 X5 Y5",
            "G1 X6 Y5 E0.2",
            "; stop printing object Keep id:0 copy 0",
            "; printing object Other id:1 copy 0",
            ";TYPE:Outer wall",
            "G1 X7 Y7",
            "G1 X8 Y7 E0.2",
            "; stop printing object Other id:1 copy 0",
            ";LAYER_CHANGE",
            "; printing object Keep id:0 copy 0",
            ";TYPE:Outer wall",
            "G1 X5 Y5",
            "G1 X6 Y5 E0.2",
            "; stop printing object Keep id:0 copy 0",
            ";LAYER_CHANGE",
            "; printing object Keep id:0 copy 0",
            ";TYPE:Outer wall",
            "G1 X5 Y5",
            "G1 X6 Y5 E0.2",
            "; stop printing object Keep id:0 copy 0",
            "",
        ]
    )
    held, _ = process_gcode(
        named,
        {"enabled": True, "tools": [0, 1], "schedule": [0, 0, 1], "objects": "Keep", "nozzle_mm": 0.4},
    )
    held_layers = held.split(";LAYER_CHANGE")
    assert "X8 Y7 E0.2" in held_layers[1]
    assert "T1" not in held_layers[1]
    assert "T1" not in held_layers[2]
    assert "X5.2 Y5" in held_layers[3]
    assert "T1" in held_layers[3]

    # A single-tool file still has to hand the nozzle back. Layer 0 stays on
    # T0, layer 1 moves to T1, and layer 2 is T0 again rather than staying on T1.
    single = "\n".join(
        [
            "M83",
            ";LAYER_CHANGE",
            ";TYPE:Outer wall",
            "G1 X0 Y0",
            "G1 X10 Y0 E1",
            ";LAYER_CHANGE",
            ";TYPE:Outer wall",
            "G1 X0 Y0",
            "G1 X10 Y0 E1",
            ";LAYER_CHANGE",
            ";TYPE:Outer wall",
            "G1 X0 Y0",
            "G1 X10 Y0 E1",
            "",
        ]
    )
    handed, _ = process_gcode(single, {"enabled": True, "tools": [0, 1], "nozzle_mm": 0.4})
    handed_layers = handed.split(";LAYER_CHANGE")
    assert "T1" not in handed_layers[1]
    assert "X10 Y0 E1" in handed_layers[1]
    assert "T1" in handed_layers[2]
    assert "G1 X0.2 Y0" in handed_layers[2].splitlines()
    assert "G1 X10.2 Y0 E1" in handed_layers[2].splitlines()
    # T0 is restored at the end of T1's layer, before the next layer change.
    assert handed_layers[2].index("T1") < handed_layers[2].index("T0")
    assert "X10 Y0 E1" in handed_layers[3]
    assert "X10.2" not in handed_layers[3]
    for line in handed.splitlines():
        assert not re.search(r"\bG\d.*\bG\d", line.split(";", 1)[0]), line

    arc = "\n".join(
        [
            "M83",
            ";LAYER_CHANGE",
            ";TYPE:Outer wall",
            "G1 X10 Y10",
            "G2 X20 Y10 I5 J0 E1",
            ";LAYER_CHANGE",
            ";TYPE:Outer wall",
            "G1 X10 Y10",
            "G2 X20 Y10 I5 J0 E1",
            "",
        ]
    )
    arc_out, _ = process_gcode(arc, {"enabled": True, "tools": [0, 1], "nozzle_mm": 0.4, "shift_inner": False})
    assert "G2 X20.2 Y10 I5 J0 E1" in arc_out.splitlines()

    g91, g91_message = process_gcode("G91\nG1 X1\n", {"enabled": True, "tools": [0, 1]})
    assert g91.startswith("G91")
    assert "failed" in g91_message

    absolute = "\n".join(
        [
            "M82",
            ";LAYER_CHANGE",
            ";TYPE:Outer wall",
            "G1 X0 Y0 F3000",
            "G1 X10 Y0 E1.0",
            "G1 X10 Y10 E2.5",
            "T1",
            ";TYPE:Outer wall",
            "G1 X20 Y0 F3000",
            "G1 X30 Y0 E4.0",
            ";LAYER_CHANGE",
            ";TYPE:Outer wall",
            "G92 E0",
            "G1 X0 Y0",
            "G1 X10 Y0 E1.5",
            "",
        ]
    )
    abs_out, _ = process_gcode(absolute, {"enabled": True, "tools": [0, 1], "nozzle_mm": 0.4})
    assert "M83" in abs_out
    assert "M82" not in abs_out.splitlines()[0]
    abs_layer0 = abs_out.split(";LAYER_CHANGE")[1]
    assert "E1.5" in abs_layer0  # 2.5 - 1.0
    assert "E1" in abs_layer0 or "E1.0" in abs_layer0
    # The moved T1 segment was E4.0 after E2.5, so its delta is 1.5, and it sits on T0.
    assert "T1" not in abs_layer0
    assert "X30 Y0 E1.5" in abs_layer0

    # A second pass must not shift the paths again.
    again, again_message = process_gcode(out, {"enabled": True, "tools": [0, 1], "nozzle_mm": 0.4})
    assert again == out
    assert "already processed" in again_message

    off, off_message = process_gcode(base, {"enabled": False, "tools": [0, 1]})
    assert off == base
    assert "off" in off_message

    missing, missing_message = process_gcode(base, {"enabled": True, "tools": [0]})
    assert missing == base
    assert "two or three" in missing_message

    # Reach clamps: a 0.2 mm nozzle still shifts 0.15 mm, a 2 mm nozzle stops at 0.5 mm.
    assert reach_mm(0.2) == 0.15
    assert reach_mm(0.4) == 0.2
    assert abs(reach_mm(2.0) - 0.5) < 1e-9
    assert wall_shift_mm(0, [0, 1, 2], 0, 0.4) == (0.0, 0.0)
    dx, dy = wall_shift_mm(2, [0, 1, 2], 0, 0.4)
    assert abs(dx) < 1e-9 and abs(dy - 0.2) < 1e-9

    # Bambu toolchanges are reused, and an emptied M620 block is removed.
    bambu = "\n".join(
        [
            "M83",
            ";LAYER_CHANGE",
            "M620 S0A",
            "T0",
            "M621 S0A",
            ";TYPE:Outer wall",
            "G1 X10 Y10",
            "G1 X20 Y10 E1",
            "M620 S1A",
            "T1",
            "M621 S1A",
            ";TYPE:Outer wall",
            "G1 X30 Y10",
            "G1 X40 Y10 E1",
            ";LAYER_CHANGE",
            "M620 S0A",
            "T0",
            "M621 S0A",
            ";TYPE:Outer wall",
            "G1 X10 Y10",
            "G1 X20 Y10 E1",
            "M620 S1A",
            "T1",
            "M621 S1A",
            ";TYPE:Outer wall",
            "G1 X30 Y10",
            "G1 X40 Y10 E1",
            "",
        ]
    )
    bambu_out, _ = process_gcode(bambu, {"enabled": True, "tools": [0, 1], "nozzle_mm": 0.4})
    b0, b1 = bambu_out.split(";LAYER_CHANGE")[1:]
    assert "M620 S1A" not in b0
    assert "X40 Y10" in b0.split("M620 S0A", 1)[-1]
    assert "M620 S1A" in b1
    assert "X10.2 Y10" in b1
    assert "M620 S0A" not in b1

    print("virtual coextrusion self-test ok")
    print(message)


def main(argv: list[str]) -> int:
    if len(argv) >= 2 and argv[1] == "--self-test":
        _self_test()
        return 0
    if len(argv) < 2:
        print("usage: virtual_coextrusion.py <gcode> [config.json] | --self-test", file=sys.stderr)
        return 2
    config = {"enabled": True, "tools": [0, 1]}
    if len(argv) >= 3:
        with open(argv[2], "r", encoding="utf-8") as handle:
            config = json.load(handle)
    with open(argv[1], "r", encoding="utf-8", errors="replace") as handle:
        original = handle.read()
    updated, message = process_gcode(original, config)
    if updated != original:
        with open(argv[1], "w", encoding="utf-8", newline="") as handle:
            handle.write(updated)
    print(message)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main(sys.argv))
    except AssertionError:
        raise
    except Exception as exc:
        print(f"virtual coextrusion failed: {exc}", file=sys.stderr)
        raise
