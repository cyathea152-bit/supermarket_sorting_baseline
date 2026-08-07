"""Auditable public-model support matrix for the nine configured kinds."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Iterable


@dataclass(frozen=True)
class ProductSupport:
    kind: str
    weight: str | None
    perception_available: bool
    perception_validated: bool = False
    precision_status: str = "UNTESTED"
    notes: str = ""


class PerceptionSupportMatrix:
    def __init__(self, entries: Iterable[ProductSupport]) -> None:
        self._entries = {entry.kind: entry for entry in entries}
        if not self._entries:
            raise ValueError("support matrix cannot be empty")

    def get(self, kind: str) -> ProductSupport:
        try:
            return self._entries[kind]
        except KeyError as exc:
            raise KeyError(kind) from exc

    @property
    def entries(self) -> tuple[ProductSupport, ...]:
        return tuple(self._entries.values())

    @property
    def available_kinds(self) -> frozenset[str]:
        return frozenset(entry.kind for entry in self._entries.values() if entry.perception_available)

    def mark_validated(self, kind: str, *, precision_status: str = "VALIDATED") -> "PerceptionSupportMatrix":
        updated = []
        for entry in self.entries:
            if entry.kind == kind:
                if not entry.perception_available:
                    raise ValueError("a missing model cannot be marked validated")
                updated.append(
                    ProductSupport(
                        kind=entry.kind,
                        weight=entry.weight,
                        perception_available=True,
                        perception_validated=True,
                        precision_status=precision_status,
                        notes=entry.notes,
                    )
                )
            else:
                updated.append(entry)
        return PerceptionSupportMatrix(updated)


def inspect_public_models(
    kinds: Iterable[str], *, weights_dir: str | Path
) -> PerceptionSupportMatrix:
    """Report only files visible in the participant workspace.

    A kind is available only when ``<kind>.pt`` exists. No Server topic or
    simulator truth is inspected here.
    """

    root = Path(weights_dir)
    entries = []
    for kind in kinds:
        path = root / f"{kind}.pt"
        available = path.is_file()
        entries.append(
            ProductSupport(
                kind=kind,
                weight=str(path) if available else None,
                perception_available=available,
                notes=("public weight present" if available else "no public model file"),
            )
        )
    return PerceptionSupportMatrix(entries)
