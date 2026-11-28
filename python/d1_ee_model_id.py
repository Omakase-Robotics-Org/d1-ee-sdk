"""The end-effector model id ``<maker>/<model>``, in Python.

The same rules as the Rust crate ``d1fw-ee-model-id`` of this repository,
held to the same fixture files (``crates/d1fw-ee-model-id/tests/fixtures/``).
One file, standard library only: a Python consumer copies it, or puts this
directory on its path.

A model id names one end-effector model: what a provider's descriptor
announces as ``model``. Its grammar is ``<maker>/<model>``, each segment
``[a-z0-9][a-z0-9-]*``, at most 64 bytes in all. Ids published before the
grammar are in :data:`ALIASES`; :func:`parse` accepts them for one major
release of the SDK, :func:`validate` does not.

The one derivation is :func:`module_name`, the module path under a package
that holds one module per maker and model (manipulation-kit's
``end_effectors``). Provider ids and a recording's robot type are not derived
from a model id here.
"""

from __future__ import annotations

import re
from typing import NamedTuple

__all__ = ["ALIASES", "MAX_LEN", "ModelId", "module_name", "parse", "validate"]

MAX_LEN = 64
"""The longest model id, in bytes: the descriptor's ``model`` field."""

ALIASES: dict[str, str] = {
    # The stock gripper's two hardware revisions, published by the provider
    # d1-firmware.end-effector.damiao.custom before the grammar.
    "damiao-v1.1": "damiao/v1-1",
    "damiao-v1.2": "damiao/v1-2",
    # ROBOTERA XHAND1 Lite as manipulation-kit and dexhand-driver spelled it
    # before the grammar; the provider has announced robotera/xhand1-lite.
    "robotera/xhand1_lite": "robotera/xhand1-lite",
}
"""Ids outside the grammar still accepted by :func:`parse`: alias -> canonical."""

_SEGMENT = "[a-z0-9][a-z0-9-]*"
_GRAMMAR = re.compile(rf"({_SEGMENT})/({_SEGMENT})")


class ModelId(NamedTuple):
    """A model id in the grammar."""

    id: str
    maker: str
    model: str
    alias: str | None
    """The alias the id was parsed from, when it was one."""

    def module_name(self) -> str:
        """The two segments joined by ``.``, each ``-`` replaced by ``_``."""
        return f"{self.maker}.{self.model}".replace("-", "_")

    def __str__(self) -> str:
        return self.id


def _strict(model_id: str) -> re.Match[str]:
    if not isinstance(model_id, str):
        raise TypeError(f"end-effector model id must be a str, not {type(model_id).__name__}")
    size = len(model_id.encode("utf-8"))
    match = _GRAMMAR.fullmatch(model_id) if 0 < size <= MAX_LEN else None
    if match is None:
        raise ValueError(
            f"end-effector model id {model_id!r} is not <maker>/<model> with each segment "
            f"[a-z0-9][a-z0-9-]*, at most {MAX_LEN} bytes"
        )
    return match


def validate(model_id: str) -> None:
    """Raise :class:`ValueError` unless ``model_id`` is in the grammar (an alias is refused)."""
    _strict(model_id)


def parse(model_id: str) -> ModelId:
    """An id in the grammar, or an alias of :data:`ALIASES` resolved to its id.

    Raises :class:`ValueError` when ``model_id`` is neither.
    """
    canonical = ALIASES.get(model_id, model_id)
    match = _strict(canonical)
    alias = model_id if canonical != model_id else None
    return ModelId(canonical, match.group(1), match.group(2), alias)


def module_name(model_id: str) -> str:
    """The module path of the model ``model_id`` names: ``robotera/xhand1-lite`` -> ``robotera.xhand1_lite``.

    An alias is resolved first. Raises :class:`ValueError` when ``model_id``
    is neither an id in the grammar nor an alias.
    """
    return parse(model_id).module_name()
