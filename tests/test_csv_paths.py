"""Tests for per-test CSV path allocation (never overwrite old data)."""

from datetime import datetime

from litearm_force_accuracy import csv_paths


def test_new_csv_path_uses_timestamp(tmp_path) -> None:
    p = csv_paths.new_csv_path(str(tmp_path), datetime(2026, 12, 9, 14, 3, 55))
    assert p == str(tmp_path / "ee_force_20261209_140355.csv")


def test_claim_path_accepts_free_path(tmp_path) -> None:
    path = str(tmp_path / "test.csv")
    reserved: set[str] = set()
    assert csv_paths.claim_path(path, reserved) == path
    assert path in reserved


def test_claim_path_suffixes_existing_file(tmp_path) -> None:
    path = tmp_path / "test.csv"
    path.write_text("old data", encoding="utf-8")
    reserved: set[str] = set()
    claimed = csv_paths.claim_path(str(path), reserved)
    assert claimed == str(tmp_path / "test_2.csv")
    assert path.read_text(encoding="utf-8") == "old data"


def test_claim_path_suffixes_reserved_path_without_file(tmp_path) -> None:
    """同一秒内连续开始两次测试: 第一次文件还没落盘也不能重名。"""
    path = str(tmp_path / "test.csv")
    reserved: set[str] = set()
    first = csv_paths.claim_path(path, reserved)
    second = csv_paths.claim_path(path, reserved)
    assert first == path
    assert second == str(tmp_path / "test_2.csv")
    assert first != second


def test_claim_path_skips_occupied_suffixes(tmp_path) -> None:
    (tmp_path / "test.csv").write_text("a", encoding="utf-8")
    (tmp_path / "test_2.csv").write_text("b", encoding="utf-8")
    reserved: set[str] = set()
    claimed = csv_paths.claim_path(str(tmp_path / "test.csv"), reserved)
    assert claimed == str(tmp_path / "test_3.csv")
