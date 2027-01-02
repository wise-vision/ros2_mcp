#
#  Copyright (C) 2026 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
import copy
import fnmatch
import hashlib
import importlib.util
import json
import pathlib
import subprocess
from types import SimpleNamespace

import pytest

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
SCRIPT = REPO_ROOT / "scripts" / "gen_tool_docs.py"

_spec = importlib.util.spec_from_file_location("gen_tool_docs", SCRIPT)
gen = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gen)

PROVENANCE = {"release": "9999", "package_version": "9999", "git_describe": "t-0-gabc", "source_sha": "a" * 40}


def _handler(name, description, schema, ui_only=False):
    h = SimpleNamespace(name=name, ui_only=ui_only, description=description, schema=schema)
    h.get_tool_description = lambda: SimpleNamespace(
        name=h.name, description=h.description, inputSchema=copy.deepcopy(h.schema)
    )
    return h


def _fake_registry():
    return {
        "ros2_topic_publish": _handler(
            "ros2_topic_publish",
            "Publish a message | to a topic.\nSecond line.",
            {
                "type": "object",
                "properties": {
                    "topic_name": {"type": "string", "description": "Topic"},
                    "message": {"type": "object"},
                    "count": {"type": "integer", "default": 1},
                },
                "required": ["topic_name", "message"],
            },
        ),
        "ros2_topic_list": _handler("ros2_topic_list", "List topics.", {"type": "object", "properties": {}}),
        "ros2_stream_stop": _handler(
            "ros2_stream_stop",
            "Stop a stream.",
            {"type": "object", "properties": {"ids": {"type": "array", "items": {"type": "string"}}}},
            ui_only=True,
        ),
    }


def _run(registry, out_dir, *extra, provenance=PROVENANCE, is_mutating=lambda n: n == "ros2_topic_publish"):
    return gen.main(["--out-dir", str(out_dir), *extra], registry=registry, provenance=provenance, is_mutating=is_mutating)


def _sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


@pytest.fixture
def committed(tmp_path):
    out = tmp_path / "generated"
    assert _run(_fake_registry(), out) == 0
    return out


def test_json_shape_sorted_and_stable(committed):
    raw = (committed / "tools.json").read_text(encoding="utf-8")
    assert raw.endswith("}\n")
    data = json.loads(raw)
    assert list(data.keys()) == ["provenance", "tools"] and data["provenance"] == PROVENANCE
    names = [t["name"] for t in data["tools"]]
    assert names == sorted(names) == ["ros2_stream_stop", "ros2_topic_list", "ros2_topic_publish"]
    for t in data["tools"]:
        assert list(t.keys()) == ["name", "description", "input_schema", "mutating"]
    by = {t["name"]: t for t in data["tools"]}
    assert by["ros2_topic_publish"]["mutating"] is True and by["ros2_topic_list"]["mutating"] is False
    assert raw == json.dumps(data, indent=2, ensure_ascii=False) + "\n"


def test_mutating_unknown_without_tool_safety(tmp_path):
    out = tmp_path / "g"
    assert _run(_fake_registry(), out, is_mutating=None) == 0
    data = json.loads((out / "tools.json").read_text())
    assert {t["mutating"] for t in data["tools"]} == {"unknown"}


def test_markdown_frontmatter_table_sections_and_badge(committed):
    md = (committed / "tools.md").read_text(encoding="utf-8")
    assert md.startswith("---\ntitle: Tool reference\n")
    assert md.endswith("\n") and not md.endswith("\n\n")
    assert "| Tool | Mutates robot state | Summary |" in md
    for name in ("ros2_stream_stop", "ros2_topic_list", "ros2_topic_publish"):
        assert f"## `{name}`" in md
    pub = md.split("## `ros2_topic_publish`")[1]
    assert "⚠ mutates robot state" in pub
    assert "⚠ mutates robot state" not in md.split("## `ros2_topic_list`")[1].split("## `")[0]
    assert "| `topic_name` | string | yes | Topic |" in pub
    assert "| `count` | integer | no | default: `1` |" in pub
    assert "Publish a message \\| to a topic." in md and "array<string>" in md
    assert PROVENANCE["source_sha"][:7] in md and f"release `{PROVENANCE['release']}`" in md


def test_byte_deterministic_across_two_runs(tmp_path):
    a, b = tmp_path / "a", tmp_path / "b"
    assert _run(_fake_registry(), a) == 0
    assert _run(dict(reversed(list(_fake_registry().items()))), b) == 0
    for f in ("tools.json", "tools.md"):
        assert _sha(a / f) == _sha(b / f)


def test_check_unchanged_registry_exits_0(committed):
    assert _run(_fake_registry(), committed, "--check") == 0


@pytest.mark.parametrize(
    "mutate",
    [
        lambda r: r.__setitem__("ros2_new_tool", _handler("ros2_new_tool", "New.", {"type": "object", "properties": {}})),
        lambda r: r.pop("ros2_topic_list"),
        lambda r: (h := r.pop("ros2_topic_list"), setattr(h, "name", "ros2_topics_list"), r.__setitem__(h.name, h)),
        lambda r: r["ros2_topic_publish"].schema["properties"].__setitem__("qos", {"type": "string"}),
        lambda r: setattr(r["ros2_topic_list"], "description", "List ROS 2 topics."),
    ],
    ids=["added", "removed", "renamed", "schema", "description"],
)
def test_check_red_proofs_exit_1(committed, capsys, mutate):
    reg = _fake_registry()
    mutate(reg)
    assert _run(reg, committed, "--check") == 1
    out = capsys.readouterr().out
    assert "--- a/" in out and "+++ b/" in out


def test_check_does_not_write(committed):
    before = (committed / "tools.json").read_bytes()
    reg = _fake_registry()
    reg["ros2_new_tool"] = _handler("ros2_new_tool", "New.", {"type": "object", "properties": {}})
    _run(reg, committed, "--check")
    assert (committed / "tools.json").read_bytes() == before


def test_check_ignores_provenance_unless_strict(committed):
    newer = dict(PROVENANCE, release="9998", git_describe="t-5-gdef", source_sha="b" * 40)
    assert _run(_fake_registry(), committed, "--check", provenance=newer) == 0
    assert _run(_fake_registry(), committed, "--check", "--strict-provenance", provenance=newer) == 1
    assert _run(_fake_registry(), committed, "--check", "--strict-provenance") == 0


def test_check_missing_committed_files_exits_1(tmp_path):
    assert _run(_fake_registry(), tmp_path / "nothing", "--check") == 1


def test_compute_provenance_reads_pyproject():
    prov = gen.compute_provenance(REPO_ROOT)
    assert list(prov.keys()) == ["release", "package_version", "git_describe", "source_sha"]
    assert prov["package_version"] != "unknown"
    assert len(prov["source_sha"]) == 40 or prov["source_sha"] == "unknown"


def _git(repo, *args):
    return subprocess.run(
        [
            "git", "-C", str(repo), "-c", "user.name=t", "-c", "user.email=t@t",
            "-c", "commit.gpgsign=false", "-c", "tag.gpgsign=false", *args,
        ],
        check=True, capture_output=True, text=True,
    ).stdout.strip()


def _commit(repo, path, text, msg):
    p = repo / path
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(text, encoding="utf-8")
    _git(repo, "add", "-A")
    _git(repo, "commit", "-q", "-m", msg)
    return _git(repo, "rev-parse", "HEAD")


def _repo(tmp_path, version):
    repo = tmp_path / "repo"
    repo.mkdir()
    _git(repo, "init", "-q", "-b", "main")
    _commit(repo, "pyproject.toml", f'[project]\nname = "x"\nversion = "{version}"\n', "init")
    return repo


def _history(tmp_path, version):
    repo = _repo(tmp_path, version)
    _commit(repo, "server/a.py", "a = 1\n", "server a")
    _git(repo, "tag", "2606")
    src = _commit(repo, "server/a.py", "a = 2\n", "server b")
    _commit(repo, "docs/x.md", "docs\n", "docs only")
    _git(repo, "tag", "not-a-release")
    _git(repo, "tag", "2610")
    return repo, src


def test_provenance_head_at_release_tag_names_the_tag(tmp_path):
    repo, src = _history(tmp_path, "0.1.0")
    prov = gen.compute_provenance(repo)
    assert prov["release"] == "2610" and prov["source_sha"] == src
    assert prov["git_describe"].startswith("2606-1-g")


def test_provenance_tag_wins_over_stale_pyproject_version(tmp_path):
    repo, _ = _history(tmp_path, "2606")
    assert gen.compute_provenance(repo)["release"] == "2610"


def test_provenance_between_releases_uses_package_release_version(tmp_path):
    repo, _ = _history(tmp_path, "2610")
    newer = _commit(repo, "server/a.py", "a = 3\n", "server c")
    prov = gen.compute_provenance(repo)
    assert (prov["release"], prov["package_version"], prov["source_sha"]) == ("2610", "2610", newer)


def test_provenance_release_prep_before_tag_is_stable_across_tagging(tmp_path):
    repo, _ = _history(tmp_path, "2610")
    _commit(repo, "pyproject.toml", '[project]\nname = "x"\nversion = "2611"\n', "release prep")
    before = gen.compute_provenance(repo)
    _git(repo, "tag", "2611")
    assert before["release"] == "2611" and gen.compute_provenance(repo) == before


def test_provenance_non_release_version_falls_back_to_nearest_release_tag(tmp_path):
    repo, _ = _history(tmp_path, "0.1.0")
    _commit(repo, "server/a.py", "a = 3\n", "server c")
    assert gen.compute_provenance(repo)["release"] == "2610"


def test_provenance_same_month_release_tag(tmp_path):
    repo, _ = _history(tmp_path, "0.1.0")
    _commit(repo, "server/a.py", "a = 3\n", "server c")
    _git(repo, "tag", "2610.1")
    assert gen.compute_provenance(repo)["release"] == "2610.1"
    _commit(repo, "server/a.py", "a = 4\n", "server d")
    prov = gen.compute_provenance(repo)
    assert prov["release"] == "2610.1" and prov["git_describe"].startswith("2610.1-1-g")


def test_provenance_describe_never_names_a_non_release_tag(tmp_path):
    repo, _ = _history(tmp_path, "0.1.0")
    _commit(repo, "server/a.py", "a = 3\n", "server c")
    _git(repo, "tag", "2610.10-rc1")
    _commit(repo, "server/a.py", "a = 4\n", "server d")
    prov = gen.compute_provenance(repo)
    assert prov["release"] == "2610" and prov["git_describe"].startswith("2610-"), prov["git_describe"]


def test_describe_globs_accept_exactly_the_release_tags():
    for tag in ["2610", "2610.1", "2610.99", "2610.0", "2610.01", "2610.100", "2610.rc1", "2610.10-rc1", "v2610"]:
        assert any(fnmatch.fnmatchcase(tag, g) for g in gen.RELEASE_GLOBS) == bool(gen.RELEASE_RE.match(tag)), tag


def test_release_fallback_ignores_tags_head_does_not_contain(tmp_path):
    repo, _ = _history(tmp_path, "0.1.0")
    _git(repo, "checkout", "-q", "-b", "side")
    _commit(repo, "server/a.py", "a = 9\n", "side work")
    _git(repo, "tag", "2611")
    _git(repo, "checkout", "-q", "main")
    _commit(repo, "server/a.py", "a = 3\n", "after 2610")
    assert gen.resolve_release(repo, "0.1.0") == "2610"


def test_provenance_picks_highest_release_at_head_numerically(tmp_path):
    repo, _ = _history(tmp_path, "0.1.0")
    _git(repo, "tag", "2610.2")
    _git(repo, "tag", "2610.10")
    assert gen.compute_provenance(repo)["release"] == "2610.10"


def test_provenance_without_any_release(tmp_path):
    repo = _repo(tmp_path, "0.1.0")
    _commit(repo, "server/a.py", "a = 1\n", "server a")
    _git(repo, "tag", "v-something")
    assert gen.compute_provenance(repo)["release"] == "unreleased"


def test_markdown_provenance_line_names_release_not_package_version(tmp_path):
    prov = {"release": "2610", "package_version": "2610", "git_describe": "2610", "source_sha": "c" * 40}
    assert _run(_fake_registry(), tmp_path, provenance=prov) == 0
    md = (tmp_path / "tools.md").read_text(encoding="utf-8")
    line = next(l for l in md.split("\n") if l.startswith("Generated from ROS2 MCP"))
    assert line == "Generated from ROS2 MCP release `2610` (source commit `ccccccc`)."
    assert "package version" not in md


def test_enumeration_equals_real_handler_registry():
    pytest.importorskip("rclpy")
    registry = gen.load_registry()
    import server.server as srv  # noqa: E402  (after load_registry sets env/path)

    tools = gen.collect_tools(registry, is_mutating=None)
    assert [t["name"] for t in tools] == sorted(srv.all_tool_handlers().keys())
    assert len(tools) >= 20
    assert all(t["description"] and t["input_schema"].get("type") == "object" for t in tools)


def test_real_registry_byte_deterministic(tmp_path):
    pytest.importorskip("rclpy")
    reg = gen.load_registry()
    a, b = tmp_path / "a", tmp_path / "b"
    assert gen.main(["--out-dir", str(a)], registry=reg, provenance=PROVENANCE) == 0
    assert gen.main(["--out-dir", str(b)], registry=gen.load_registry(), provenance=PROVENANCE) == 0
    for f in ("tools.json", "tools.md"):
        assert _sha(a / f) == _sha(b / f)
