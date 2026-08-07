from core.task_message import SUPPORTED_KINDS
from manipulation import GraspProfileDatabase, ValidationStatus


def test_all_nine_products_have_profiles():
    database = GraspProfileDatabase.load()
    assert {profile.kind for profile in database.profiles} == set(SUPPORTED_KINDS)
    for profile in database.profiles:
        assert profile.allowed_layers == (1, 2, 3)
        assert profile.allowed_columns == (1, 2, 3)


def test_unvalidated_profile_is_not_production_ready():
    database = GraspProfileDatabase.load()
    assert database.get("kele").validation_status is ValidationStatus.EXPERIMENTAL
    assert not database.get("kele").production_ready
    for kind in set(SUPPORTED_KINDS) - {"kele"}:
        assert database.get(kind).validation_status is ValidationStatus.UNTESTED
        assert not database.get(kind).production_ready
