from scripts.check_release import check


def test_workflow_requires_sop():
    assert check(set(), ["scripts/setup.sh"])
    assert not check(set(), ["scripts/setup.sh", "docs/SOP.md"])


def test_docs_require_both_languages_and_tracked_links(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    doc = tmp_path / "example.md"
    doc.write_text("English only")
    assert check({"example.md"}, [])
    doc.write_text("English 中文 [missing](runs/absent.csv)")
    assert check({"example.md"}, [])
    doc.write_text("English 中文 [file](example.md)")
    assert not check({"example.md"}, [])
