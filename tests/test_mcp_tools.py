"""
Servidor MCP (borunte_mcp): las herramientas sobre archivos de verdad.
"""

import asyncio

import numpy as np
import pytest

from borunte_mcp import tools
from sim.kinematics import RobotModel, matrix_to_pose, pose_matrix
from sim.meshes import box, write_stl

MODEL = RobotModel.load("BRTIRUS1510A")
Q_START = [-30.0, 10.0, 10.0, 0.0, -60.0, 0.0]


def world(q):
    """WORLD de la brida en la pose q: un punto que el robot alcanza seguro."""
    return [round(v, 3) for v in matrix_to_pose(MODEL.fk(q))]


def fmt(values):
    return ", ".join(f"{v:g}" for v in values)


@pytest.fixture
def program(tmp_path):
    src = tmp_path / "prueba.src"
    src.write_text("PROC Izq()\n    COORD 0\n    MOVEJ inicio SPEED 20\n"
                   "    MOVEL pa SPEED 10\n    MOVEL pb SPEED 10\nENDPROC\n\nIzq()\n",
                   encoding="utf-8")
    (tmp_path / "prueba.dat").write_text(
        f"POINT inicio = JOINT({fmt(Q_START)})\n"
        f"POINT pa = WORLD({fmt(world([-35, 15, 5, 0, -60, 0]))})\n"
        f"POINT pb = WORLD({fmt(world([-25, 15, 5, 0, -60, 0]))}) AS \"P-b\"\n"
        "POINT suelto = WORLD(500, 0, 400, 180, 0, 180)\n", encoding="utf-8")
    cell = tmp_path / "celda.cell.json"
    tools.cell_set_tool(str(cell), 2, [0, 0, 0, 0, 0, 0])
    return str(src), str(cell)


def test_summary_and_points(program):
    src, _cell = program
    summary = tools.program_summary(src)
    assert [p["name"] for p in summary["procs"]] == ["Izq"]
    assert summary["procs"][0]["moves"] == 3 and summary["procs"][0]["coords"] == [0]
    assert any("Izq()" in line for line in summary["main"])
    assert summary["errors"] == []
    points = {p["name"]: p for p in tools.list_points(src)["points"]}
    assert points["pb"]["as"] == "P-b" and points["pa"]["used_in"] == ["Izq"]
    assert tools.list_points(src, proc="Izq")["count"] == 3


def test_set_point_modifies_and_keeps_a_copy(program, tmp_path):
    src, _cell = program
    tools.set_point(src, "suelto", "WORLD", [510, 0, 400, 180, 0, 180])
    text = (tmp_path / "prueba.dat").read_text(encoding="utf-8")
    assert "POINT suelto = WORLD(510, 0, 400, 180, 0, 180)" in text
    assert list((tmp_path / ".mcp_bak").glob("prueba.dat.*"))
    assert 'AS "P-b"' in text          # los demás puntos quedan como estaban


def test_create_and_delete_points(program):
    src, _cell = program
    with pytest.raises(tools.ToolError, match="create=True"):
        tools.set_point(src, "nuevo", "WORLD", [1, 2, 3, 0, 0, 0])
    tools.set_point(src, "nuevo", "JOINT", [0, 0, 0, 0, -90, 0], as_name="Nuevo", create=True)
    assert tools.list_points(src, name_contains="nuevo")["count"] == 1
    tools.delete_point(src, "nuevo")
    with pytest.raises(tools.ToolError, match="se usa en Izq"):
        tools.delete_point(src, "pa")


def test_edit_that_breaks_the_program_is_refused(program, tmp_path):
    src, _cell = program
    before = (tmp_path / "prueba.src").read_text(encoding="utf-8")
    with pytest.raises(tools.ToolError, match="sin compilar"):
        tools.edit_text(src, "MOVEL pb SPEED 10", "MOVEL pb SPEED 500")
    assert (tmp_path / "prueba.src").read_text(encoding="utf-8") == before
    tools.edit_text(src, "MOVEL pb SPEED 10", "MOVEL pb SPEED 15")
    assert "MOVEL pb SPEED 15" in (tmp_path / "prueba.src").read_text(encoding="utf-8")
    with pytest.raises(tools.ToolError, match="aparece 0 veces"):
        tools.edit_text(src, "no existe", "x")


def test_check_compile_and_list(program, tmp_path):
    src, _cell = program
    assert tools.check_program(src)["ok"]
    out = tools.compile_to_pad(src, str(tmp_path / "pad"))
    assert out["zip"].endswith(".zip") and out["actions"] > 0
    assert "Izq" in tools.backup_listing(out["zip"])["text"]
    back = tools.import_backup(out["zip"], str(tmp_path / "importado"))
    assert back["round_trip"] == "idéntico"


def test_simulate_one_proc(program):
    src, cell = program
    result = tools.simulate(src, cell, proc="Izq")
    assert result["ok"] and result["unreachable"] == 0 and result["moves"] == 3
    with pytest.raises(tools.ToolError, match="No hay un PROC"):
        tools.simulate(src, cell, proc="Otra")


def test_frame_from_points():
    pose = tools.frame_from_points([100, 200, 300], [100, 300, 300], [0, 200, 300])["pose"]
    m = np.array(pose_matrix(*pose))
    assert m[:3, 3] == pytest.approx([100, 200, 300])
    assert m[:3, 0] == pytest.approx([0, 1, 0], abs=1e-6)     # X hacia Px
    assert m[:3, 1] == pytest.approx([-1, 0, 0], abs=1e-6)    # Y hacia Py


def test_cell_objects(program, tmp_path):
    _src, cell = program
    stl = tmp_path / "mesa.stl"
    write_stl(box((0, 0, 0), (100, 100, 10)), stl)
    tools.cell_set_object(cell, "Mesa", str(stl), x=600, z=200)
    tools.cell_set_object(cell, "Mesa", rz=90)
    obj = tools.cell_info(cell)["objects"][0]
    assert (obj["x"], obj["z"], obj["rz"]) == (600, 200, 90)
    tools.cell_set_frame(cell, 3, po=[0, 0, 0], px=[100, 0, 0], py=[0, 100, 0])
    assert tools.cell_info(cell)["frames"][3] == pytest.approx([0, 0, 0, 0, 0, 0], abs=1e-6)
    tools.cell_remove_object(cell, "Mesa")
    assert tools.cell_info(cell)["objects"] == []


def test_mirror_proc_reflects_and_simulates(program):
    src, cell = program
    out = tools.mirror_proc(src, "Izq", "Der", cell, plane_y=0.0)
    assert out["points"] == 3 and out["moves"] == 3
    points = {p["name"]: p for p in tools.list_points(out["src"])["points"]}
    for name in ("pa", "pb"):
        a, b = points[name]["values"], points[name + "_D"]["values"]
        assert (b[0], b[1], b[2]) == pytest.approx((a[0], -a[1], a[2]), abs=0.01)
    assert points["inicio_D"]["kind"] == "JOINT"
    assert tools.simulate(out["src"], cell, proc="Der")["ok"]
    # Espejar dos veces vuelve al original (posición y orientación).
    back = tools.mirror_proc(out["src"], "Der", "Izq2", cell, plane_y=0.0, suffix="_E",
                             out_src_path=out["src"].replace("_espejo", "_vuelta"))
    again = {p["name"]: p for p in tools.list_points(back["src"])["points"]}
    m1 = np.array(pose_matrix(*points["pa"]["values"]))
    m2 = np.array(pose_matrix(*again["pa_D_E"]["values"]))
    assert m2 == pytest.approx(m1, abs=1e-3)


def test_mirror_out_of_reach_writes_nothing(program, tmp_path):
    src, cell = program
    with pytest.raises(tools.ToolError, match="no alcanza"):
        tools.mirror_proc(src, "Izq", "Lejos", cell, plane_y=3000.0)
    assert not (tmp_path / "prueba_espejo.src").exists()


def test_simulate_honors_input_branching(tmp_path):
    from compiler.pad_codegen import io_point

    # 'X030' es el punto que diga io_point, NO 30 (el bug que tenía la herramienta).
    assert tools._inputs_to_points({"X030": True}) == {io_point("X030", "X"): True}

    src = tmp_path / "ramas.src"
    src.write_text(
        "PROC A()\n    MOVEJ inicio SPEED 20\nENDPROC\n"
        "PROC B()\n    MOVEJ inicio SPEED 20\n    MOVEJ inicio SPEED 20\n    MOVEJ inicio SPEED 20\nENDPROC\n\n"
        "IF X030 == 1 GOTO usarB\n"
        "A() THEN GOTO fin\n"
        "LABEL usarB 1\n"
        "B() THEN GOTO fin\n"
        "LABEL fin 0\n", encoding="utf-8")
    (tmp_path / "ramas.dat").write_text(f"POINT inicio = JOINT({fmt(Q_START)})\n", encoding="utf-8")
    cell = str(tmp_path / "c.cell.json")
    tools.cell_set_tool(cell, 2, [0, 0, 0, 0, 0, 0])

    apagada = tools.simulate(str(src), cell)                         # X030 off -> A
    encendida = tools.simulate(str(src), cell, inputs={"X030": True})  # X030 on  -> B
    assert encendida["moves"] > apagada["moves"]


def test_server_registers_the_tools():
    server = pytest.importorskip("borunte_mcp.server")
    names = {t.name for t in asyncio.run(server.server.list_tools())}
    assert {"import_backup", "set_point", "simulate", "mirror_proc", "compile_to_pad"} <= names
