"""
System prompt assembly for a real LLM-backed :class:`~mission_planner.llm_provider.LLMProvider`.

Single responsibility: turn the instruction vocabulary in :mod:`mission_planner.schema`
into the text a future LLM provider sends as its ``system`` prompt, so the vocabulary
is defined exactly once (in ``schema.py``) and never drifts between "what the schema
accepts" and "what the prompt tells the model exists" (DIP: this module depends on
``schema.py``, never the other way around).

Nothing in this module performs any I/O or network call -- it is deterministic string
assembly, which is what makes it trivial to unit test (see ``tests/test_prompt.py``).
Not currently invoked by :class:`~mission_planner.llm_provider.RuleBasedLLMProvider`
(which does not call an LLM), but is the piece a future real ``LLMProvider``
implementation is expected to reuse -- see ``README.md``, "Adding a real LLM provider".
"""
from __future__ import annotations

from .schema import (
    IMPLEMENTED_TYPES,
    MAX_ABS_COORD_M,
    MAX_GOTO_DELTA_M,
    MAX_HOLD_SECONDS,
    MAX_TAKEOFF_ALTITUDE_M,
    MAX_WAYPOINTS_PER_SEQUENCE,
    RESERVED_TYPES,
    InstructionType,
)

#: Human-readable param schema per implemented instruction type, used only to render
#: the prompt -- not consulted by schema.py's actual validation, which is the source
#: of truth for what is accepted.
_IMPLEMENTED_PARAM_DOCS: dict[InstructionType, str] = {
    InstructionType.TAKEOFF: f'{{"altitude_m": number in (0, {MAX_TAKEOFF_ALTITUDE_M}]}}',
    InstructionType.LAND: "{}",
    InstructionType.GOTO: (
        '{"dx_m": number, "dy_m": number, "dz_m": number} '
        f"(all three keys required, each within +/-{MAX_GOTO_DELTA_M}m; "
        "+dx = forward, +dy = left, +dz = up, relative to the drone's current position)"
    ),
    InstructionType.NAV_TO_POINT: (
        '{"x_m": number, "y_m": number, "z_m": number} '
        f"(all three keys required, each within +/-{MAX_ABS_COORD_M}m; "
        "an absolute local-frame point, e.g. from a map click -- not relative to the "
        "drone's current position, unlike GOTO)"
    ),
    InstructionType.SCAN: "{}",
    InstructionType.SCAN_AREA: (
        '{"vertices": [{"x_m": number, "y_m": number}, ...], "altitude_m": number} '
        "(at least 3 vertices -- a polygon; scans that area while watching for a "
        "DETECT_OBJECT target, if one is also planned)"
    ),
    InstructionType.TRACK: "{}",
    InstructionType.KAMIKAZE: "{}",
    InstructionType.DETECT_OBJECT: '{"target_class": string} (e.g. "person" -- what to look for while scanning)',
    InstructionType.HOLD: (
        f'{{"duration_s": number in (0, {MAX_HOLD_SECONDS}]}} '
        "(block for that many seconds, holding the current position)"
    ),
    InstructionType.WAYPOINT_SEQUENCE: (
        '{"points": [{"x_m": number, "y_m": number, "z_m": number}, ...] '
        f'(2-{MAX_WAYPOINTS_PER_SEQUENCE} points), "arrival_tolerance_m": number, '
        '"per_point_timeout_s": number} '
        "(fly to each point in order, waiting to arrive before advancing)"
    ),
    InstructionType.CLARIFY: "{}  (use this when the command is not understood; put the question in `reply`)",
}

_FEW_SHOT_EXAMPLES: tuple[tuple[str, str], ...] = (
    (
        "kalkis yap",
        '{"instructions": [{"type": "TAKEOFF", "params": {"altitude_m": 5.0}}], '
        '"reply": "Anlasildi komutanim, 5 metre irtifaya kalkis yapiliyor."}',
    ),
    (
        "take off and move 10 meters forward",
        '{"instructions": ['
        '{"type": "TAKEOFF", "params": {"altitude_m": 5.0}}, '
        '{"type": "GOTO", "params": {"dx_m": 10.0, "dy_m": 0.0, "dz_m": 0.0}}], '
        '"reply": "Understood, taking off to 5 meters and moving 10 meters forward."}',
    ),
    (
        "5 metre saga git",
        '{"instructions": [{"type": "GOTO", "params": {"dx_m": 0.0, "dy_m": -5.0, "dz_m": 0.0}}], '
        '"reply": "Anlasildi, 5 metre saga hareket ediliyor."}',
    ),
    (
        "tara",
        '{"instructions": [{"type": "SCAN", "params": {}}], '
        '"reply": "Tarama gorevi baslatiliyor."}',
    ),
    (
        "asdkfj qwerty nonsense",
        '{"instructions": [{"type": "CLARIFY", "params": {}}], '
        '"reply": "Komutu anlayamadim, lutfen tekrar ifade eder misiniz?"}',
    ),
)


def build_instruction_catalog() -> str:
    """Render the implemented + reserved instruction vocabulary as prompt text."""
    lines = ["Implemented instructions (you may use these; the executor will act on them):"]
    for instr_type in InstructionType:
        if instr_type not in IMPLEMENTED_TYPES:
            continue
        lines.append(f"  - {instr_type.value}: params={_IMPLEMENTED_PARAM_DOCS[instr_type]}")

    lines.append(
        "\nReserved instructions (valid JSON to emit if truly relevant, but the drone "
        "cannot execute them yet -- prefer CLARIFY over these unless the operator is "
        "clearly asking for one of them):"
    )
    for instr_type in InstructionType:
        if instr_type not in RESERVED_TYPES:
            continue
        lines.append(f"  - {instr_type.value}")

    return "\n".join(lines)


def build_system_prompt() -> str:
    """Build the full system prompt for a real LLM-backed provider.

    Deterministic given the fixed vocabulary in ``schema.py`` -- calling this twice
    returns identical text.
    """
    examples = "\n".join(f'Operator: "{cmd}"\nJSON: {plan}' for cmd, plan in _FEW_SHOT_EXAMPLES)

    return (
        "You are the mission planner for an autonomous UAV ground control station. "
        "The operator will type a free-text flight command in Turkish or English. "
        "Translate it into a JSON mission plan and nothing else -- no markdown code "
        "fences, no commentary outside the JSON object.\n\n"
        "Output format (exact top-level shape):\n"
        '{"instructions": [{"type": "<INSTRUCTION_TYPE>", "params": {...}}, ...], '
        '"reply": "<short operator-facing acknowledgement, in the same language the '
        'operator used>"}\n\n'
        f"{build_instruction_catalog()}\n\n"
        "If the command is unclear, ambiguous, or requests something outside the "
        "instructions above, respond with a single CLARIFY instruction and put your "
        "clarifying question in `reply` -- never guess at a flight command.\n\n"
        "Examples:\n"
        f"{examples}\n"
    )
