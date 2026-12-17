# Servidor MCP de BorunteDSL

`borunte_mcp/` expone el compilador, el formato del pad y el simulador como herramientas
MCP. Con eso Claude Code (o cualquier cliente MCP) puede importar un respaldo, leer y editar
el programa, simular con la celda y exportar al pad sin pasar por la GUI.

- Lógica: `borunte_mcp/tools.py` (funciones puras sobre archivos; las prueba
  `tests/test_mcp_tools.py`).
- Servidor: `borunte_mcp/server.py` (stdio, SDK `mcp` 2.x, clase `MCPServer`).
- Arranque: `venv/Scripts/python.exe -m borunte_mcp`.
- Registro para Claude Code: `.mcp.json` en la raíz del proyecto. La próxima sesión pide
  aprobarlo una vez; después aparecen las herramientas `borunte-dsl`.
- Dependencia nueva: `mcp>=2.3` (en `requirements.txt`). La app y el `.exe` no la usan.

## Herramientas

| Herramienta | Qué hace |
|---|---|
| `import_backup` | `HCBackupRobot_*.zip` -> `.src` + `.dat` (+ `.fnc`), con ida y vuelta verificada |
| `program_summary` | PROCs (líneas, COORD/TOOL que usan, movimientos), programa principal, errores |
| `read_file` | Texto del `.src`, `.dat` o `config.dat` con número de línea |
| `list_points` | Puntos con tipo, valores, nombre en el pad (`AS`) y en qué PROC se usan |
| `set_point` | Modifica o agrega (`create=True`) un punto WORLD/JOINT |
| `delete_point` | Borra un punto que ningún movimiento usa |
| `edit_text` | Reemplaza un texto exacto (una sola aparición) en el `.src` o el `.dat` |
| `check_program` | Compila sin escribir: errores con archivo y línea, avisos |
| `compile_to_pad` | Escribe el respaldo del pad (`allow_unverified` apagado por defecto) |
| `backup_listing` | Listado legible de un respaldo |
| `frame_from_points` | Po, Px, Py del pad -> X, Y, Z, U, V, W |
| `cell_info`, `cell_set_frame`, `cell_set_tool`, `cell_set_object`, `cell_remove_object` | La celda del simulador (`.cell.json`): COORD, TOOL, piezas STEP/STL/OBJ |
| `simulate` | Simula un `.src` (o un PROC solo) o un `.zip` con la celda: alcance, límites, saltos y choques |
| `point_in_base` | Pose de la punta en coordenadas de base de un punto guardado en COORD n |
| `mirror_proc` | Copia un PROC espejado a la otra mesa (ver abajo) |

## Reglas que cumple

- **No habla con el robot.** No hay Modbus. `comms/robot_client.py` sigue siendo la única puerta
  (CLAUDE.md, regla 5).
- **Ninguna edición deja el programa sin compilar.** Si el resultado no compila, no se guarda y
  vuelve un error.
- **Antes de modificar un archivo**, queda una copia con fecha en `.mcp_bak/` al lado.
- **`compile_to_pad`** respeta `PadOptions.allow_unverified` (apagado por defecto), igual que la
  GUI.

## `mirror_proc`: una función a la otra mesa

Cada punto del PROC pasa a coordenadas de base, con el COORD y el TOOL de ese movimiento y los
valores cargados en la celda. Después se refleja en el plano `Y = plane_y` y se corre `dx`,
`dy`, `dz`. El eje de la herramienta se refleja, X se invierte para que siga siendo una rotación
válida y se agrega `roll_deg` alrededor del eje de la herramienta.

El resultado se guarda como puntos nuevos con `suffix`, en coordenadas de base (`COORD 0`), en
un programa **nuevo** (`<nombre>_espejo.src`). El original no se toca.

- `roll_search`: si un punto WORLD no se alcanza, prueba otros giros alrededor del eje de la
  torcha. No cambia dónde suelda, solo cómo queda la muñeca. Devuelve en `rolled` qué puntos
  cambiaron.
- Los puntos JOINT (`MOVEJ`) se espejan con la cinemática directa e inversa del modelo, desde la
  semilla `(-J1, J2, J3, -J4, J5, -J6)`.
- Si un punto no se alcanza con ningún giro, **no escribe nada** y devuelve cuáles fallaron.

Los parámetros del espejo no se adivinan: se miden con puntos que ya estén enseñados en las dos
mesas, en coordenadas de base. El caso Aberturas San Lorenzo está en la sección siguiente.

## Caso Aberturas San Lorenzo (diciembre 2026)

- **Celda:** `Aberturas San Lorenzo\CeldaAberturas.cell.json` tiene COORD 1 y 3 y TOOL 2 del
  pad, la mesa izquierda (`Mesa San Lorenzo.stp`) y la derecha (`… DER (espejo).stl`).
  - La mesa izquierda está ubicada por un ajuste rígido de las intersecciones varilla-travesaño
    del CAD con las soldaduras enseñadas de `MesaIzqReja1M`: 7,9 mm de error medio y 3,2° de
    inclinación respecto de la base.
- **Espejo medido** con tres puntos de `MesaDerechaReja1M` guardados en `COORD 0`:
  - Parámetros: plano Y = 49,4, dx = 48,8, dz = 16,4, giro 54°.
  - Residuo: 2 a 4 mm en posición y 5° a 6° en el eje de la torcha.
- **Puntos de la mesa derecha en `COORD 1`:** en el respaldo del 2/12 no coinciden con la base 1
  grabada el 16/12. Quedan girados unos 90° y unos 450 mm más abajo. No correr esas funciones
  con la base 1 actual sin revisarlas.
- **Sin confirmar:** todo esto salió del modelo, no del robot.
