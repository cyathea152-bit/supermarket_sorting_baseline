import pytest

from core.task import ProductDatabase, UnknownProductError
from core.task_message import SUPPORTED_KINDS


def test_product_database_load():
    database = ProductDatabase.load()
    assert len(database) == 9
    assert {product.id for product in database.products} == set(SUPPORTED_KINDS)
    assert database.get("kele").detection_class == "kele"
    assert database.get("kele").grasp_profile


def test_unknown_product_rejected():
    database = ProductDatabase.load()
    with pytest.raises(UnknownProductError):
        database.get("not_a_product")
