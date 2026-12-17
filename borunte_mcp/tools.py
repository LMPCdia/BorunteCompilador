"""
Herramientas del servidor MCP de BorunteDSL (ver docs/MCP.md).

Cada función trabaja sobre archivos del disco (programa .src/.dat, respaldos
del pad, celdas .cell.json) y devuelve un dict serializable. No guardan estado
entre llamadas: el estado es el disco. El servidor (`borunte_mcp/server.py`)
solo las registra; los tests las llaman directo.

Reglas que se respetan acá:
- Nada habla con el robot: no hay Modbus (CLAUDE.md, regla 5).
- Antes de modificar un archivo se guarda una copia en `.mcp_bak/` al lado.
- Una edición que deja el programa sin compilar se deshace y es un error.
- El espejo (`mirror_proc`) no adivina: si un punto no se alcanza, no escribe nada.
"""

from __future__ import annotations

import math
import re
import shutil
import time
from pathlib import Path

import numpy as np

from compiler import program_files as pf
from compiler.codegen import CompileError
from compiler.pad_codegen import PadOptions
from pad.backup import PadBackup
from pad.listing import list_backup
from sim.kinematics import RobotModel, matrix_to_pose, pose_matrix
from sim.scene import Layout, LayoutObject

POINT_RE = re.compile(
    r'^(?P<indent>\s*)POINT\s+(?P<name>\w+)\s*=\s*(?P<kind>WORLD|JOINT)\((?P<values>[^)]*)\)'
    r'(?:\s+AS\s+"(?P<as>[^"]*)")?(?P<rest>.*)$')
ANY_POINT_RE = re.compile(r"^\s*POINT\s+(\w+)\s*=")
PROC_RE = re.compile(r"^\s*PROC\s+(\w+)\s*\(")
MOVE_RE = re.compile(r"^(?P<indent>\s*)(?P<kind>MOVEJ|MOVEL)\s+(?P<point>\w+)(?P<rest>.*)$")
MAX_TEXT_LINES = 400


class ToolError(Exception):
    """Lo pedido no se puede hacer: el mensaje dice por qué."""


# --- archivos -------------------------------------------------------------------------------


def _src(path: str) -> Path:
    p = Path(path)
    if p.suffix.lower() == pf.DAT_SUFFIX:
        p = p.with_suffix(pf.SRC_SUFFIX)
    if not p.exists():
        raise ToolError(f"No existe {p}")
    return p


def _backup_file(path: Path) -> None:
    if path.exists():
        folder = path.parent / ".mcp_bak"
        folder.mkdir(exist_ok=True)
        shutil.copy2(path, folder / f"{path.name}.{time.strftime('%Y%m%d-%H%M%S')}")


def _load(src_path: str) -> pf.ProgramSources:
    try:
        return pf.load(_src(src_path))
    except UnicodeDecodeError as e:
        raise ToolError(f"El programa no está en UTF-8: {e}") from None


def _errors(sources: pf.ProgramSources) -> list[str]:
    """Errores de compilación (vacío = compila)."""
    try:
        pf.check(sources)
        pf.compile_pad(sources, PadOptions(allow_unverified=True))
    except CompileError as e:
        return [str(e)]
    except Exception as e:  # noqa: BLE001 — errores del parser, etc.
        return [f"{type(e).__name__}: {e}"]
    return []


def _write_checked(src_path: Path, sources: pf.ProgramSources, original: pf.ProgramSources) -> None:
    """Guarda; si el resultado no compila, vuelve al original y es error."""
    problems = _errors(sources)
    if problems:
        raise ToolError("El cambio deja el programa sin compilar (no se guardó): " + problems[0])
    for p in pf.paths_for(src_path)[:2]:
        _backup_file(p)
    pf.save(sources, src_path, write_config=False)


def _replace(sources: pf.ProgramSources, src: str | None = None, dat: str | None = None):
    return pf.ProgramSources(
        pf.SourceFile(sources.src.name, sources.src.text if src is None else src),
        pf.SourceFile(sources.dat.name if sources.dat else "", sources.dat.text if dat is None
                      else dat) if (sources.dat or dat is not None) else None,
        sources.config, fnc=sources.fnc)


# --- programa: importar, leer ------------------------------------------------------------------


def import_backup(zip_path: str, out_dir: str) -> dict:
    """Respaldo del pad (HCBackupRobot_*.zip) -> .src + .dat (+ .fnc) en out_dir."""
    from compiler.pad_import import compare, import_backup as do_import, rebuild

    backup = PadBackup.read(zip_path)
    imported = do_import(backup, Path(zip_path).name)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    src = out / f"{backup.name}.src"
    for p in pf.paths_for(src)[:2]:
        _backup_file(p)
    written = pf.save(imported.sources, src)
    diffs = compare(backup, rebuild(imported, backup.name))
    return {"src": str(src), "written": [str(p) for p in written], "actions": imported.actions,
            "points": imported.points, "warnings": list(imported.warnings),
            "round_trip": "idéntico" if not diffs else f"{len(diffs)} diferencias"}


def _procs(text: str) -> list[dict]:
    out, current = [], None
    for i, line in enumerate(text.splitlines(), 1):
        m = PROC_RE.match(line)
        if m:
            current = {"name": m.group(1), "start": i, "coords": set(), "tools": set(), "moves": 0}
            alias = re.search(r'AS\s+"([^"]*)"', line)
            current["as"] = alias.group(1) if alias else ""
        elif current is not None:
            s = line.strip()
            if s.startswith("ENDPROC"):
                current["end"] = i
                current["coords"] = sorted(current["coords"])
                current["tools"] = sorted(current["tools"])
                out.append(current)
                current = None
                continue
            for word, key in (("COORD", "coords"), ("TOOL", "tools")):
                current[key].update(int(n) for n in re.findall(rf"\b{word}\s+(\d+)", s))
            if MOVE_RE.match(line):
                current["moves"] += 1
    return out


def program_summary(src_path: str) -> dict:
    """PROCs (líneas, COORD/TOOL que usan, movimientos), programa principal y cantidad de puntos."""
    sources = _load(src_path)
    procs = _procs(sources.src.text)
    inside = set()
    for p in procs:
        inside.update(range(p["start"], p["end"] + 1))
    main = [f"{i}: {line.strip()}" for i, line in enumerate(sources.src.text.splitlines(), 1)
            if i not in inside and line.strip() and not line.strip().startswith(";")]
    points = _points(sources)
    return {"src": sources.src.name, "dat": sources.dat.name if sources.dat else None,
            "procs": procs, "main": main, "points": len(points),
            "errors": _errors(sources)}


def read_file(src_path: str, which: str = "src", start_line: int = 1,
              max_lines: int = 200) -> dict:
    """Texto del .src, .dat o config.dat con número de línea."""
    sources = _load(src_path)
    f = {"src": sources.src, "dat": sources.dat, "config": sources.config}.get(which)
    if f is None:
        raise ToolError(f"which tiene que ser src, dat o config (no {which!r})")
    lines = f.text.splitlines()
    start = max(1, start_line)
    end = min(len(lines), start - 1 + min(max_lines, MAX_TEXT_LINES))
    body = "\n".join(f"{i}: {lines[i - 1]}" for i in range(start, end + 1))
    return {"file": f.name, "total_lines": len(lines), "from": start, "to": end, "text": body}


# --- puntos ----------------------------------------------------------------------------------


def _points(sources: pf.ProgramSources) -> dict[str, dict]:
    out = {}
    for f in (sources.config, sources.dat):
        if f is None:
            continue
        for i, line in enumerate(f.text.splitlines(), 1):
            m = POINT_RE.match(line)
            if m:
                out[m.group("name")] = {
                    "name": m.group("name"), "kind": m.group("kind"),
                    "values": [float(v) for v in m.group("values").split(",")],
                    "as": m.group("as") or "", "file": f.name, "line": i}
            elif ANY_POINT_RE.match(line):
                name = ANY_POINT_RE.match(line).group(1)
                out[name] = {"name": name, "kind": "expr", "values": [], "as": "",
                             "file": f.name, "line": i, "text": line.strip()}
    return out


def _uses(src_text: str) -> dict[str, list[str]]:
    uses: dict[str, list[str]] = {}
    current = "(principal)"
    for line in src_text.splitlines():
        m = PROC_RE.match(line)
        if m:
            current = m.group(1)
            continue
        if line.strip().startswith("ENDPROC"):
            current = "(principal)"
            continue
        mv = MOVE_RE.match(line)
        if mv:
            uses.setdefault(mv.group("point"), [])
            if current not in uses[mv.group("point")]:
                uses[mv.group("point")].append(current)
    return uses


def list_points(src_path: str, name_contains: str = "", proc: str = "") -> dict:
    """Puntos del .dat/config.dat con tipo, valores, nombre en el pad (AS) y en qué PROC se usan."""
    sources = _load(src_path)
    uses = _uses(sources.src.text)
    rows = []
    for name, p in _points(sources).items():
        if name_contains and name_contains.lower() not in name.lower():
            continue
        if proc and proc not in uses.get(name, []):
            continue
        rows.append({**p, "used_in": uses.get(name, [])})
    return {"count": len(rows), "points": rows}


def _fmt(values: list[float]) -> str:
    return ", ".join(f"{v:.3f}".rstrip("0").rstrip(".") if "." in f"{v:.3f}" else f"{v}"
                     for v in values)


def _point_line(name: str, kind: str, values: list[float], as_name: str = "") -> str:
    line = f"POINT {name} = {kind}({_fmt(values)})"
    return line + (f' AS "{as_name}"' if as_name else "")


def set_point(src_path: str, name: str, kind: str, values: list[float], as_name: str | None = None,
              create: bool = False) -> dict:
    """Cambia (o con create=True agrega) un punto WORLD/JOINT del .dat. Valida que compile."""
    kind = kind.upper()
    if kind not in ("WORLD", "JOINT") or len(values) != 6:
        raise ToolError("kind WORLD o JOINT y 6 valores (X,Y,Z,U,V,W o J1..J6)")
    if not all(math.isfinite(v) for v in values):
        raise ToolError("Valores no finitos")
    path = _src(src_path)
    sources = _load(src_path)
    if sources.dat is None:
        raise ToolError("El programa no tiene .dat (es de un solo archivo)")
    existing = _points(sources).get(name)
    lines = sources.dat.text.splitlines()
    if existing:
        if existing["kind"] == "expr" or existing["file"] != sources.dat.name:
            raise ToolError(f"{name} no es un WORLD/JOINT editable del .dat ({existing['file']})")
        keep_as = existing["as"] if as_name is None else as_name
        lines[existing["line"] - 1] = _point_line(name, kind, values, keep_as)
        action = "modificado"
    else:
        if not create:
            raise ToolError(f"No existe el punto {name} (usá create=True para agregarlo)")
        if not re.fullmatch(r"[A-Za-z_]\w*", name):
            raise ToolError(f"Nombre de punto inválido: {name!r}")
        lines.append(_point_line(name, kind, values, as_name or ""))
        action = "agregado"
    new = _replace(sources, dat="\n".join(lines) + "\n")
    _write_checked(path, new, sources)
    return {"point": name, "action": action, "line": _point_line(name, kind, values,
                                                                  as_name or (existing or {}).get("as", ""))}


def delete_point(src_path: str, name: str) -> dict:
    """Borra un punto del .dat si ningún movimiento lo usa."""
    path = _src(src_path)
    sources = _load(src_path)
    existing = _points(sources).get(name)
    if not existing or existing["file"] != (sources.dat.name if sources.dat else None):
        raise ToolError(f"No hay un punto {name} en el .dat")
    used = _uses(sources.src.text).get(name)
    if used:
        raise ToolError(f"{name} se usa en {', '.join(used)}: primero sacá esos movimientos")
    lines = sources.dat.text.splitlines()
    del lines[existing["line"] - 1]
    _write_checked(path, _replace(sources, dat="\n".join(lines) + "\n"), sources)
    return {"point": name, "action": "borrado"}


def edit_text(src_path: str, old_text: str, new_text: str, which: str = "src") -> dict:
    """Reemplaza un texto exacto (que aparezca una sola vez) en el .src o el .dat. Valida que compile."""
    path = _src(src_path)
    sources = _load(src_path)
    target = sources.src if which == "src" else sources.dat
    if target is None or which not in ("src", "dat"):
        raise ToolError("which tiene que ser src o dat")
    count = target.text.count(old_text)
    if count != 1:
        raise ToolError(f"El texto a reemplazar aparece {count} veces en {target.name} (tiene que ser 1)")
    text = target.text.replace(old_text, new_text)
    new = _replace(sources, src=text) if which == "src" else _replace(sources, dat=text)
    _write_checked(path, new, sources)
    return {"file": target.name, "action": "reemplazado"}


def check_program(src_path: str) -> dict:
    """Compila sin escribir nada: errores (archivo y línea) y avisos."""
    sources = _load(src_path)
    try:
        warnings = pf.check(sources)
        _backup, more = pf.compile_pad(sources, PadOptions())
        return {"ok": True, "errors": [], "warnings": warnings + list(more)}
    except CompileError as e:
        strict = str(e)
    except Exception as e:  # noqa: BLE001
        return {"ok": False, "errors": [f"{type(e).__name__}: {e}"], "warnings": []}
    # ¿Compila con lo no verificado? Así se distingue "error" de "sin confirmar".
    relaxed = _errors(sources)
    return {"ok": False, "errors": [strict],
            "note": "compila con allow_unverified" if not relaxed else ""}


def compile_to_pad(src_path: str, out_dir: str, allow_unverified: bool = False,
                   program_name: str = "") -> dict:
    """Compila y escribe el respaldo del pad (HCBackupRobot_*.zip) en out_dir."""
    sources = _load(src_path)
    name = program_name or re.sub(r"[^A-Za-z0-9_.\-]", "_", _src(src_path).stem)
    try:
        backup, warnings = pf.compile_pad(
            sources, PadOptions(program_name=name, allow_unverified=allow_unverified))
    except CompileError as e:
        raise ToolError(f"No compila: {e}") from None
    Path(out_dir).mkdir(parents=True, exist_ok=True)
    path = backup.write(out_dir)
    return {"zip": str(path), "program": name, "warnings": list(warnings),
            "actions": len(backup.act.main) + sum(len(m.actions) for m in backup.act.modules)}


def backup_listing(zip_path: str, start_line: int = 1, max_lines: int = 200) -> dict:
    """Listado legible de un respaldo del pad."""
    lines = list_backup(PadBackup.read(zip_path))
    start = max(1, start_line)
    end = min(len(lines), start - 1 + min(max_lines, MAX_TEXT_LINES))
    return {"total_lines": len(lines), "text": "\n".join(lines[start - 1:end])}


# --- celda (simulador) -----------------------------------------------------------------------


def _cell(cell_path: str) -> Layout:
    p = Path(cell_path)
    return Layout.load(p) if p.exists() else Layout()


def _save_cell(cell: Layout, cell_path: str) -> None:
    _backup_file(Path(cell_path))
    cell.save(cell_path)


def frame_from_points(po: list[float], px: list[float], py: list[float]) -> dict:
    """Sistema de coordenadas del pad a partir de sus 3 puntos (Po, Px, Py) -> X,Y,Z,U,V,W."""
    Po, Px, Py = (np.array(v, float) for v in (po, px, py))
    ex = Px - Po
    vy = Py - Po
    if np.linalg.norm(ex) < 1 or np.linalg.norm(vy) < 1:
        raise ToolError("Puntos demasiado juntos")
    ex /= np.linalg.norm(ex)
    ey = vy - ex * (vy @ ex)
    if np.linalg.norm(ey) < 1e-6:
        raise ToolError("Px y Py están alineados con Po")
    ey /= np.linalg.norm(ey)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = ex, ey, np.cross(ex, ey), Po
    return {"pose": [round(v, 4) for v in matrix_to_pose(m.tolist())]}


def cell_info(cell_path: str) -> dict:
    """Robot, sistemas de coordenadas, herramientas y piezas de una celda .cell.json."""
    cell = _cell(cell_path)
    return {"exists": Path(cell_path).exists(), "model": cell.model,
            "robot_base": cell.robot_base, "frames": cell.frames, "tools": cell.tools,
            "tool_mesh": cell.tool_mesh, "collisions": cell.collisions,
            "objects": [{"name": o.name, "path": o.path, "x": o.x, "y": o.y, "z": o.z,
                         "rx": o.rx, "ry": o.ry, "rz": o.rz, "workpiece": o.workpiece,
                         "machined": o.machined} for o in cell.objects]}


def cell_set_frame(cell_path: str, number: int, pose: list[float] | None = None,
                   po: list[float] | None = None, px: list[float] | None = None,
                   py: list[float] | None = None) -> dict:
    """Carga un sistema de coordenadas (COORD n) en la celda: pose X,Y,Z,U,V,W o los 3 puntos del pad."""
    if pose is None:
        if not (po and px and py):
            raise ToolError("Pasá pose (6 valores) o los 3 puntos po, px, py")
        pose = frame_from_points(po, px, py)["pose"]
    if len(pose) != 6:
        raise ToolError("pose: 6 valores")
    cell = _cell(cell_path)
    cell.frames[int(number)] = [float(v) for v in pose]
    _save_cell(cell, cell_path)
    return {"frame": int(number), "pose": cell.frames[int(number)]}


def cell_set_tool(cell_path: str, number: int, pose: list[float]) -> dict:
    """Carga una herramienta (TOOL n) en la celda: X,Y,Z,U,V,W de la punta respecto de la brida."""
    if len(pose) != 6:
        raise ToolError("pose: 6 valores")
    cell = _cell(cell_path)
    cell.tools[int(number)] = [float(v) for v in pose]
    _save_cell(cell, cell_path)
    return {"tool": int(number), "pose": cell.tools[int(number)]}


def cell_set_object(cell_path: str, name: str, mesh_path: str = "", x: float | None = None,
                    y: float | None = None, z: float | None = None, rx: float | None = None,
                    ry: float | None = None, rz: float | None = None, color: str = "",
                    workpiece: bool | None = None) -> dict:
    """Agrega o mueve una pieza de la celda (STEP/STL/OBJ en mm). Con mesh_path nuevo la crea."""
    cell = _cell(cell_path)
    obj = next((o for o in cell.objects if o.name == name), None)
    if obj is None:
        if not mesh_path:
            raise ToolError(f"No hay una pieza {name!r}: pasá mesh_path para agregarla")
        if not Path(mesh_path).exists():
            raise ToolError(f"No existe {mesh_path}")
        obj = LayoutObject(name=name, path=str(Path(mesh_path)))
        cell.objects.append(obj)
    elif mesh_path:
        obj.path = str(Path(mesh_path))
    for key, value in (("x", x), ("y", y), ("z", z), ("rx", rx), ("ry", ry), ("rz", rz)):
        if value is not None:
            setattr(obj, key, float(value))
    if color:
        obj.color = color
    if workpiece is not None:
        obj.workpiece = bool(workpiece)
    _save_cell(cell, cell_path)
    return cell_info(cell_path)


def cell_remove_object(cell_path: str, name: str) -> dict:
    """Saca una pieza de la celda."""
    cell = _cell(cell_path)
    before = len(cell.objects)
    cell.objects = [o for o in cell.objects if o.name != name]
    if len(cell.objects) == before:
        raise ToolError(f"No hay una pieza {name!r}")
    _save_cell(cell, cell_path)
    return {"removed": name}


# --- simular ---------------------------------------------------------------------------------


def _only_proc(sources: pf.ProgramSources, proc: str) -> pf.ProgramSources:
    """El mismo programa, pero el principal solo llama a `proc`."""
    keep, inside, found = [], False, False
    for line in sources.src.text.splitlines():
        m = PROC_RE.match(line)
        if m:
            inside = True
            found = found or m.group(1) == proc
        if inside or not line.strip() or line.strip().startswith(";"):
            keep.append(line)
        if inside and line.strip().startswith("ENDPROC"):
            inside = False
    if not found:
        raise ToolError(f"No hay un PROC {proc}")
    keep.append(f"{proc}()")
    return _replace(sources, src="\n".join(keep) + "\n")


def _inputs_to_points(inputs: dict | None) -> dict[int, bool]:
    """Nombres de entrada ('X032') -> número de punto del pad (X032 no es 32: lo mapea
    io_point). Un número suelto se usa tal cual."""
    from compiler.pad_codegen import io_point

    out: dict[int, bool] = {}
    for k, v in (inputs or {}).items():
        key = str(k).strip().upper()
        out[io_point(key, "X") if key[:1] == "X" else int(re.sub(r"\D", "", key))] = bool(v)
    return out


def simulate(program_path: str, cell_path: str = "", proc: str = "",
             inputs: dict[str, bool] | None = None, collisions: bool = False,
             max_issues: int = 40) -> dict:
    """Simula un programa (.src) o un respaldo (.zip) con la celda: alcance, límites, saltos y
    (opcional) choques. Con proc, simula solo ese PROC."""
    from sim.pad_sim import simulate as run

    cell = _cell(cell_path) if cell_path else Layout()
    model = RobotModel.load(cell.model)
    if program_path.lower().endswith(".zip"):
        if proc:
            raise ToolError("proc solo con un .src (un respaldo se simula entero)")
        backup = PadBackup.read(program_path)
    else:
        sources = _load(program_path)
        if proc:
            sources = _only_proc(sources, proc)
        try:
            backup, _w = pf.compile_pad(sources, PadOptions(allow_unverified=True))
        except CompileError as e:
            raise ToolError(f"No compila: {e}") from None
    result = run(backup, model, _inputs_to_points(inputs), tools=cell.tools, frames=cell.frames)
    notes = []
    if collisions:
        from sim.check import check_collisions

        notes = check_collisions(result, model, cell)
    issues = [{"severity": i.severity, "where": i.where, "message": i.message}
              for i in result.issues]
    errors = [i for i in issues if i["severity"] == "error"]
    return {"ok": result.ok, "moves": result.total_moves, "skipped": result.skipped_moves,
            "unreachable": result.failed_moves, "missing_frames": result.missing_frames,
            "missing_tools": result.missing_tools, "complete": result.complete,
            "time_s": round(result.total_time_s, 1), "errors": len(errors),
            "issues": (errors + [i for i in issues if i["severity"] != "error"])[:max_issues],
            "notes": notes}


# --- espejo ----------------------------------------------------------------------------------


def _mirror(m: np.ndarray, plane_y: float, dx: float, dz: float, roll_deg: float,
            dy: float = 0.0) -> np.ndarray:
    """Pose espejada: posición reflejada en el plano Y = plane_y y corrida dx, dz; el eje de la
    herramienta (Z) reflejado, X invertido para que siga siendo una rotación, y un giro
    `roll_deg` alrededor del eje de la herramienta."""
    out = np.eye(4)
    reflect = np.diag([1.0, -1.0, 1.0])
    c, s = math.cos(math.radians(roll_deg)), math.sin(math.radians(roll_deg))
    roll = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    out[:3, :3] = reflect @ m[:3, :3] @ np.diag([-1.0, 1.0, 1.0]) @ roll
    x, y, z = m[:3, 3]
    out[:3, 3] = (x + dx, 2 * plane_y - y + dy, z + dz)
    return out


ROLL_STEPS = [0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180]


def _reach(model: RobotModel, flange: np.ndarray, seeds: list[list[float]]) -> list[float] | None:
    for s in seeds:
        q = model.ik(flange.tolist(), s, max_iter=150)
        if q is not None:
            q = model.wrap_into_limits(q, s)
            if not model.out_of_limits(q):
                return q
    return None


def mirror_proc(src_path: str, proc: str, new_proc: str, cell_path: str, plane_y: float,
                dx: float = 0.0, dz: float = 0.0, roll_deg: float = 0.0, suffix: str = "_D",
                out_src_path: str = "", dy: float = 0.0, roll_search: bool = True) -> dict:
    """Copia un PROC espejado a la otra mesa: cada punto pasa a coordenadas de base (con el
    COORD y el TOOL de ese movimiento y los valores de la celda), se refleja en el plano
    Y = plane_y (más dx, dy, dz y roll_deg alrededor del eje de la herramienta) y se guarda como
    WORLD/JOINT nuevo con `suffix`. El PROC nuevo usa COORD 0. Escribe un programa NUEVO
    (out_src_path, por defecto <nombre>_espejo.src). Con roll_search, un punto WORLD que no se
    alcanza prueba otros giros alrededor del eje de la herramienta (no cambia dónde suelda, solo
    cómo queda la muñeca). Si igual un punto no se alcanza, no escribe nada."""
    sources = _load(src_path)
    cell = _cell(cell_path)
    model = RobotModel.load(cell.model)
    frames = {0: np.eye(4), **{k: np.array(pose_matrix(*v)) for k, v in cell.frames.items()}}
    tools = {0: np.eye(4), **{k: np.array(pose_matrix(*v)) for k, v in cell.tools.items()}}
    points = _points(sources)

    lines = sources.src.text.splitlines()
    start = next((i for i, line in enumerate(lines)
                  if (m := PROC_RE.match(line)) and m.group(1) == proc), None)
    if start is None:
        raise ToolError(f"No hay un PROC {proc}")
    end = next(i for i in range(start, len(lines)) if lines[i].strip().startswith("ENDPROC"))
    if any((m := PROC_RE.match(line)) and m.group(1) == new_proc for line in lines):
        raise ToolError(f"Ya existe un PROC {new_proc}")

    coord, tool = 0, 0
    new_body, new_points, done, unreachable = [f"PROC {new_proc}()"], [], {}, []
    rolled: dict[str, float] = {}
    seed: list[float] | None = None
    for line in lines[start + 1:end]:
        s = line.strip()
        m = re.match(r"COORD\s+(\d+)$", s)
        if m:
            coord = int(m.group(1))
            new_body.append(re.sub(r"COORD\s+\d+", "COORD 0", line))
            continue
        m = re.match(r"TOOL\s+(\d+)$", s)
        if m:
            tool = int(m.group(1))
            new_body.append(line)
            continue
        mv = MOVE_RE.match(line)
        if not mv:
            new_body.append(line)
            continue
        name, rest = mv.group("point"), mv.group("rest")
        c = int(re.search(r"\bCOORD\s+(\d+)", rest).group(1)) if re.search(r"\bCOORD\s+\d+", rest) else coord
        t = int(re.search(r"\bTOOL\s+(\d+)", rest).group(1)) if re.search(r"\bTOOL\s+\d+", rest) else tool
        rest = re.sub(r"\s+COORD\s+\d+", "", rest)
        p = points.get(name)
        if p is None or p["kind"] == "expr":
            raise ToolError(f"{name}: solo se espejan puntos WORLD/JOINT literales")
        if c not in frames:
            raise ToolError(f"La celda no tiene el sistema COORD {c} (cell_set_frame)")
        if t not in tools:
            raise ToolError(f"La celda no tiene la herramienta TOOL {t} (cell_set_tool)")
        new_name = name + suffix
        key = (name, c, t)
        if key not in done:
            if p["kind"] == "WORLD":
                base = frames[c] @ np.array(pose_matrix(*p["values"]))
                q, mirrored = None, None
                for extra in (ROLL_STEPS if roll_search else [0]):
                    candidate = _mirror(base, plane_y, dx, dz, roll_deg + extra, dy)
                    a = math.degrees(math.atan2(candidate[1, 3], candidate[0, 3]))
                    seeds = ([seed] if seed else []) + [[a, j2, j3, 0, j5, 0] for j2, j3 in
                                                       ((0, 0), (30, -20), (50, -40))
                                                       for j5 in (-60, -90, 60)]
                    q = _reach(model, candidate @ np.linalg.inv(tools[t]), seeds)
                    if q is not None:
                        mirrored = candidate
                        if extra:
                            rolled[name] = roll_deg + extra
                        break
                if q is None:
                    unreachable.append(name)
                    mirrored = _mirror(base, plane_y, dx, dz, roll_deg, dy)
                else:
                    seed = q
                values = list(matrix_to_pose(mirrored.tolist()))
                kind = "WORLD"
            else:
                q0 = p["values"]
                tcp = np.array(model.fk(q0)) @ tools[t]
                mirrored = _mirror(tcp, plane_y, dx, dz, roll_deg, dy)
                flange = mirrored @ np.linalg.inv(tools[t])
                guess = [-q0[0], q0[1], q0[2], -q0[3], q0[4], -q0[5]]
                q = model.ik(flange.tolist(), guess, max_iter=200)
                if q is not None:
                    q = model.wrap_into_limits(q, guess)
                if q is None or model.out_of_limits(q):
                    unreachable.append(name)
                    q = guess
                else:
                    seed = q
                values, kind = q, "JOINT"
            if new_name in points or any(n == new_name for n, *_ in new_points):
                raise ToolError(f"Ya existe un punto {new_name}: usá otro suffix")
            label = (p["as"] or name) + suffix
            new_points.append((new_name, kind, values, label))
            done[key] = new_name
        new_body.append(f"{mv.group('indent')}{mv.group('kind')} {done[key]}{rest}")
    new_body.append("ENDPROC")

    if unreachable:
        raise ToolError(f"El robot no alcanza {len(unreachable)} puntos espejados "
                        f"({', '.join(unreachable[:8])}): no se escribió nada")

    dat_text = (sources.dat.text.rstrip("\n") + "\n\n; --- " + new_proc
                + f": espejo de {proc} (plano Y={plane_y:g}, dx={dx:g}, dy={dy:g}, dz={dz:g}, "
                f"giro {roll_deg:g}°). SIN PROBAR EN EL ROBOT.\n"
                + "\n".join(_point_line(n, k, v, a) for n, k, v, a in new_points) + "\n")
    src_lines = lines[:]
    insert_at = end + 1
    src_text = "\n".join(src_lines[:insert_at] + [""] + new_body + src_lines[insert_at:]) + "\n"

    out = Path(out_src_path) if out_src_path else _src(src_path).with_name(
        _src(src_path).stem + "_espejo" + pf.SRC_SUFFIX)
    new_sources = pf.ProgramSources(pf.SourceFile(out.name, src_text),
                                    pf.SourceFile(out.with_suffix(pf.DAT_SUFFIX).name, dat_text),
                                    sources.config, fnc=sources.fnc)
    problems = _errors(new_sources)
    if problems:
        raise ToolError("El programa espejado no compila (no se guardó): " + problems[0])
    for p in pf.paths_for(out)[:2]:
        _backup_file(p)
    pf.save(new_sources, out, write_config=False)
    return {"src": str(out), "proc": new_proc, "points": len(new_points),
            "moves": sum(1 for line in new_body if MOVE_RE.match(line)),
            "rolled": rolled,
            "note": "Puntos en base (COORD 0). Probar sin torcha y a velocidad baja."}


def point_in_base(src_path: str, point: str, cell_path: str, coord: int = 0, tool: int = 0) -> dict:
    """Pose de la punta en coordenadas de base para un punto WORLD guardado en COORD n
    (o, si es JOINT, la cinemática directa con TOOL n)."""
    sources = _load(src_path)
    p = _points(sources).get(point)
    if p is None or p["kind"] == "expr":
        raise ToolError(f"No hay un punto WORLD/JOINT {point}")
    cell = _cell(cell_path)
    if p["kind"] == "WORLD":
        frame = np.eye(4) if coord == 0 else np.array(pose_matrix(*cell.frames[coord]))
        m = frame @ np.array(pose_matrix(*p["values"]))
    else:
        model = RobotModel.load(cell.model)
        t = np.eye(4) if tool == 0 else np.array(pose_matrix(*cell.tools[tool]))
        m = np.array(model.fk(p["values"])) @ t
    return {"point": point, "base": [round(v, 3) for v in matrix_to_pose(m.tolist())]}
