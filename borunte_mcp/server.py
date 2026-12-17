"""
Servidor MCP de BorunteDSL (stdio). Registra las funciones de
`borunte_mcp/tools.py` como herramientas. Arranca con:

    venv/Scripts/python.exe -m borunte_mcp

Ver docs/MCP.md.
"""

from __future__ import annotations

import sys
from pathlib import Path

# Que ande lanzado desde cualquier carpeta: el proyecto tiene que estar en sys.path.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from mcp.server.mcpserver import MCPServer  # noqa: E402

from borunte_mcp import tools  # noqa: E402

INSTRUCTIONS = """\
BorunteDSL: lenguaje tipo KRL que compila a respaldos del pad de robots Borunte
(HCBackupRobot_*.zip), con simulador cinemático. El estado vive en el disco:
programa = <nombre>.src (lógica) + <nombre>.dat (POINT) + config.dat; celda del
simulador = <nombre>.cell.json (robot, COORD, TOOL, piezas).
Flujo típico: import_backup -> program_summary/list_points -> set_point/edit_text
-> check_program -> simulate (con la celda) -> compile_to_pad.
Nada de esto está probado en el robot real: un programa nuevo se prueba sin
herramienta y a velocidad baja. Las ediciones que no compilan se rechazan y antes
de cada cambio queda una copia en .mcp_bak/."""

server = MCPServer("borunte-dsl", instructions=INSTRUCTIONS)

for fn in (tools.import_backup, tools.program_summary, tools.read_file, tools.list_points,
           tools.set_point, tools.delete_point, tools.edit_text, tools.check_program,
           tools.compile_to_pad, tools.backup_listing, tools.frame_from_points,
           tools.cell_info, tools.cell_set_frame, tools.cell_set_tool, tools.cell_set_object,
           tools.cell_remove_object, tools.simulate, tools.point_in_base, tools.mirror_proc):
    server.tool()(fn)


def main() -> None:
    server.run("stdio")


if __name__ == "__main__":
    main()
