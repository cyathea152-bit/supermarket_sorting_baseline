"""Validated semantic product catalogue loaded from configuration."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

import yaml


class UnknownProductError(LookupError):
    """Raised when a product kind is not present in the catalogue."""


@dataclass(frozen=True)
class ProductDefinition:
    id: str
    name: str
    category: str
    detection_class: str
    grasp_profile: str

    def __post_init__(self) -> None:
        for field_name in ("id", "name", "category", "detection_class", "grasp_profile"):
            value = getattr(self, field_name)
            if not isinstance(value, str) or not value.strip():
                raise ValueError(f"product {field_name} must be a non-empty string")


class ProductDatabase:
    def __init__(self, products: Mapping[str, ProductDefinition]) -> None:
        self._products = dict(products)
        if not self._products:
            raise ValueError("product database cannot be empty")
        if any(key != value.id for key, value in self._products.items()):
            raise ValueError("product mapping key must match product id")

    @classmethod
    def load(cls, path: str | Path | None = None) -> "ProductDatabase":
        config_path = (
            Path(path)
            if path is not None
            else Path(__file__).resolve().parents[2] / "config" / "products.yaml"
        )
        try:
            payload = yaml.safe_load(config_path.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError) as exc:
            raise ValueError(f"failed to load product database: {exc}") from exc
        if not isinstance(payload, dict) or not isinstance(payload.get("products"), dict):
            raise ValueError("products.yaml must contain a products mapping")
        products: dict[str, ProductDefinition] = {}
        for product_id, raw in payload["products"].items():
            if not isinstance(product_id, str) or not isinstance(raw, dict):
                raise ValueError("each product entry must be a mapping")
            products[product_id] = cls._parse_product(product_id, raw)
        return cls(products)

    @staticmethod
    def _parse_product(product_id: str, raw: Mapping[str, Any]) -> ProductDefinition:
        required = ("id", "name", "category", "detection_class", "grasp_profile")
        missing = [field for field in required if field not in raw]
        if missing:
            raise ValueError(f"product {product_id} missing fields: {', '.join(missing)}")
        return ProductDefinition(**{field: raw[field] for field in required})

    def get(self, product_id: str) -> ProductDefinition:
        try:
            return self._products[product_id]
        except KeyError as exc:
            raise UnknownProductError(product_id) from exc

    def __contains__(self, product_id: object) -> bool:
        return product_id in self._products

    def __len__(self) -> int:
        return len(self._products)

    @property
    def products(self) -> tuple[ProductDefinition, ...]:
        return tuple(self._products.values())
