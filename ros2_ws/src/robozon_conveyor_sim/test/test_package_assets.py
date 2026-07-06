from pathlib import Path


def test_supplied_stl_assets_are_available():
    stl_dir = Path(__file__).resolve().parents[1] / "models" / "test_objects" / "Stl"
    expected = [
        "Бутылка.stl",
        "Короб 300х200х200.stl",
        "Короб 400х400х300.stl",
        "Цилиндр.stl",
    ]

    missing = [name for name in expected if not (stl_dir / name).exists()]
    assert not missing
