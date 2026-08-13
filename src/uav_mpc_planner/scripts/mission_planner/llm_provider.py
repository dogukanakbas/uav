"""
:class:`LLMProvider` is the single seam this whole subsystem is built around: "given
free text, return plan JSON text" (see ``schema.py`` for the wire format). Everything
above this line (:mod:`mission_planner.planner`) only ever talks to the abstraction;
everything below it is swappable.

Only one concrete provider ships today: :class:`RuleBasedLLMProvider`, a deterministic,
offline, bilingual (Turkish/English) command interpreter. No real LLM vendor/SDK is
wired in yet -- that choice was deliberately deferred (see ``README.md``, "Adding a
real LLM provider") rather than guessed at. When a vendor is chosen, it becomes a new
class here implementing the same one-method contract; nothing in ``planner.py``,
``executor.py``, or ``schema.py`` needs to change.
"""
from __future__ import annotations

import abc
import json
import re
from typing import Sequence

from .schema import DEFAULT_TAKEOFF_ALTITUDE_M

__all__ = [
    "LLMProviderError",
    "LLMProvider",
    "RuleBasedLLMProvider",
    "FallbackChainLLMProvider",
]


class LLMProviderError(RuntimeError):
    """Raised when a provider cannot produce plan JSON (network failure, bad
    credentials, model refusal, timeout, etc.). Implementations must translate their
    own exception types into this one rather than letting them leak to callers --
    that is what lets :class:`FallbackChainLLMProvider` and
    :class:`~mission_planner.planner.MissionPlanner` handle every provider uniformly
    (Liskov substitutability)."""


class LLMProvider(abc.ABC):
    """Turns operator free text into raw plan JSON text.

    Implementations are not required to produce *valid* plan JSON (that is
    :func:`mission_planner.schema.parse_plan`'s job downstream) -- they are only
    required to either return text or raise :class:`LLMProviderError`.
    """

    @abc.abstractmethod
    def generate_plan_json(self, command_text: str) -> str:
        raise NotImplementedError


# --------------------------------------------------------------------------------
# RuleBasedLLMProvider: deterministic, offline, bilingual stand-in for a real LLM.
# --------------------------------------------------------------------------------

_TURKISH_CHARS = "ığşöçü"
_TURKISH_WORDS = (
    "kalkış", "kalkis", "kalk", "ileri", "geri", "sola", "sağa", "saga", "tara",
    "devriye", "takip", "metre", "iniş", "inis", "yüksel", "yuksel", "alçal",
    "alcal", "aşağı", "asagi", "yukarı", "yukari", "saldır", "saldir",
)

_TAKEOFF_KEYWORDS = ("kalkış", "kalkis", "kalk", "takeoff", "take off")

# (instruction type, keywords) in priority order -- checked top to bottom, first
# match wins. These are mutually exclusive flight *modes*, so only one should apply
# per command.
_MODE_KEYWORDS: tuple[tuple[str, tuple[str, ...]], ...] = (
    ("KAMIKAZE", ("kamikaze", "saldır", "saldir", "attack", "strike")),
    ("SCAN", ("tara", "devriye", "scan", "scanning", "patrol", "patrolling")),
    ("TRACK", ("takip", "track", "follow")),
    ("LAND", ("iniş", "inis", "land", "landing", "in")),
)

# axis + sign applied to the nearest number found in the text, relative to the
# drone's current position -- same convention as the pre-existing GOTO handling in
# gcs_server_node.py: +dx forward, +dy left, +dz up.
#: Both diacritic ("sağa") and plain-ASCII ("saga") spellings are recognized --
#: typing Turkish without a Turkish keyboard layout (dropping ı/ğ/ş/ö/ç/ü) is common.
#:
#: Deliberately NOT included: bare English "up"/"down". They collide with extremely
#: common phrasing that has nothing to do with altitude ("wake up", "slow down",
#: "shut down", ...) and a false-positive altitude change is a worse failure mode
#: than requiring a slightly more explicit verb. "ascend"/"climb"/"descend"/"lower"
#: (and "go up"/"go down") are unambiguous enough to keep.
_DIRECTION_KEYWORDS: dict[str, tuple[str, float]] = {
    "ileri": ("dx_m", 1.0), "forward": ("dx_m", 1.0), "ahead": ("dx_m", 1.0),
    "geri": ("dx_m", -1.0), "back": ("dx_m", -1.0), "backward": ("dx_m", -1.0),
    "sola": ("dy_m", 1.0), "sol": ("dy_m", 1.0), "left": ("dy_m", 1.0),
    "sağa": ("dy_m", -1.0), "sağ": ("dy_m", -1.0),
    "saga": ("dy_m", -1.0), "sag": ("dy_m", -1.0), "right": ("dy_m", -1.0),
    "yukarı": ("dz_m", 1.0), "yukari": ("dz_m", 1.0),
    "yüksel": ("dz_m", 1.0), "yuksel": ("dz_m", 1.0),
    "ascend": ("dz_m", 1.0), "climb": ("dz_m", 1.0), "go up": ("dz_m", 1.0),
    "aşağı": ("dz_m", -1.0), "asagi": ("dz_m", -1.0),
    "alçal": ("dz_m", -1.0), "alcal": ("dz_m", -1.0),
    "descend": ("dz_m", -1.0), "lower": ("dz_m", -1.0), "go down": ("dz_m", -1.0),
}

_NUMBER_RE = re.compile(r"\d+(?:[.,]\d+)?")
_DIRECTION_RE = re.compile(
    "|".join(r"\b%s\b" % re.escape(k) for k in sorted(_DIRECTION_KEYWORDS, key=len, reverse=True))
)

_REPLY_TEMPLATES: dict[tuple[str, str], str] = {
    ("tr", "TAKEOFF"): "Kalkış yapılıyor.",
    ("en", "TAKEOFF"): "Taking off.",
    ("tr", "GOTO"): "Hedef konuma hareket ediliyor.",
    ("en", "GOTO"): "Moving to the requested position.",
    ("tr", "SCAN"): "Tarama görevi başlatılıyor.",
    ("en", "SCAN"): "Starting scan mission.",
    ("tr", "TRACK"): "Takip modu aktif.",
    ("en", "TRACK"): "Track mode engaged.",
    ("tr", "KAMIKAZE"): "KAMİKAZE görevi onaylandı.",
    ("en", "KAMIKAZE"): "KAMIKAZE mission engaged.",
    ("tr", "LAND"): "İniş yapılıyor.",
    ("en", "LAND"): "Landing.",
    ("tr", "CLARIFY"): "Komutu anlayamadım, lütfen tekrar ifade eder misiniz?",
    ("en", "CLARIFY"): "I didn't understand that command, could you rephrase it?",
}


def _matches_any(lower_text: str, keywords: Sequence[str]) -> bool:
    return any(re.search(r"\b%s\b" % re.escape(kw), lower_text) for kw in keywords)


def _detect_language(text: str) -> str:
    lower = text.lower()
    if any(ch in lower for ch in _TURKISH_CHARS) or any(w in lower for w in _TURKISH_WORDS):
        return "tr"
    return "en"


def _extract_goto_params(lower_text: str) -> dict[str, float] | None:
    """Pair each direction keyword with the nearest number in the text, so both
    "10 metre ileri" and "go forward 10 meters" (direction/number in either order)
    resolve to the same delta."""
    numbers = [(m.start(), float(m.group().replace(",", "."))) for m in _NUMBER_RE.finditer(lower_text)]
    if not numbers:
        return None

    params = {"dx_m": 0.0, "dy_m": 0.0, "dz_m": 0.0}
    found = False
    for match in _DIRECTION_RE.finditer(lower_text):
        axis, sign = _DIRECTION_KEYWORDS[match.group()]
        nearest_value = min(numbers, key=lambda n: abs(n[0] - match.start()))[1]
        params[axis] = sign * nearest_value
        found = True

    return params if found else None


class RuleBasedLLMProvider(LLMProvider):
    """Deterministic bilingual (TR/EN) keyword-and-regex command interpreter.

    This is the direct, restructured descendant of the original Turkish-only
    ``handle_chat_command`` keyword matching: same instruction vocabulary and GOTO
    sign convention, extended with English equivalents and refactored to emit plan
    JSON instead of firing ROS calls directly. It never performs I/O, so it never
    raises :class:`LLMProviderError` in practice -- it always produces *some* plan
    (falling back to CLARIFY), which is what makes it safe as the default provider
    and as the last link in a :class:`FallbackChainLLMProvider`.
    """

    def generate_plan_json(self, command_text: str) -> str:
        text = command_text.strip()
        lower = text.lower()
        lang = _detect_language(text)

        instructions: list[dict] = []

        if _matches_any(lower, _TAKEOFF_KEYWORDS):
            instructions.append({"type": "TAKEOFF", "params": {"altitude_m": DEFAULT_TAKEOFF_ALTITUDE_M}})

        goto_params = _extract_goto_params(lower)
        if goto_params is not None:
            instructions.append({"type": "GOTO", "params": goto_params})

        for instr_name, keywords in _MODE_KEYWORDS:
            if _matches_any(lower, keywords):
                instructions.append({"type": instr_name, "params": {}})
                break

        if not instructions:
            instructions = [{"type": "CLARIFY", "params": {}}]

        reply = " ".join(dict.fromkeys(_REPLY_TEMPLATES[(lang, i["type"])] for i in instructions))
        return json.dumps({"instructions": instructions, "reply": reply}, ensure_ascii=False)


class FallbackChainLLMProvider(LLMProvider):
    """Composite provider: tries each provider in order, falling back to the next
    on :class:`LLMProviderError` (e.g. a real LLM provider's network failure falling
    back to :class:`RuleBasedLLMProvider`). Raises the *last* provider's error only
    if every provider in the chain fails."""

    def __init__(self, providers: Sequence[LLMProvider]) -> None:
        if not providers:
            raise ValueError("FallbackChainLLMProvider requires at least one provider")
        self._providers = tuple(providers)

    def generate_plan_json(self, command_text: str) -> str:
        last_error: LLMProviderError | None = None
        for provider in self._providers:
            try:
                return provider.generate_plan_json(command_text)
            except LLMProviderError as exc:
                last_error = exc
        assert last_error is not None  # non-empty _providers guarantees at least one attempt
        raise last_error
