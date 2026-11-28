"""d1_ee_model_id against the fixtures the Rust crate d1fw-ee-model-id is held to.

Run from the repository root: ``python3 -m unittest discover -s python -v``.
"""

from __future__ import annotations

import unittest
from pathlib import Path

import d1_ee_model_id as m

FIXTURES = (
    Path(__file__).resolve().parent.parent / "crates" / "d1fw-ee-model-id" / "tests" / "fixtures"
)


def cases(name: str) -> list[tuple[str, str]]:
    """Each non-comment line as (first word, everything after the first space)."""
    out = []
    for line in (FIXTURES / name).read_text(encoding="utf-8").splitlines():
        if line.startswith("#"):
            continue
        head, _, rest = line.partition(" ")
        out.append((head, rest))
    return out


class Fixtures(unittest.TestCase):
    def test_validate_gives_every_verdict_of_model_id_txt(self) -> None:
        rows = cases("model-id.txt")
        self.assertGreater(len(rows), 40)
        for verdict, model_id in rows:
            with self.subTest(model_id=model_id):
                if verdict == "accept":
                    m.validate(model_id)
                elif verdict == "refuse":
                    with self.assertRaises(ValueError):
                        m.validate(model_id)
                else:
                    self.fail(f"unknown verdict {verdict!r}")

    def test_parse_accepts_every_accepted_id_unchanged(self) -> None:
        for verdict, model_id in cases("model-id.txt"):
            with self.subTest(model_id=model_id):
                if verdict == "accept":
                    parsed = m.parse(model_id)
                    self.assertEqual(parsed.id, model_id)
                    self.assertIsNone(parsed.alias)
                elif model_id not in m.ALIASES:
                    with self.assertRaises(ValueError):
                        m.parse(model_id)

    def test_the_alias_table_equals_aliases_txt_and_each_alias_parses_to_its_id(self) -> None:
        fixture = cases("aliases.txt")
        self.assertEqual(list(m.ALIASES.items()), fixture)
        for old, new in fixture:
            parsed = m.parse(old)
            self.assertEqual(parsed.id, new)
            self.assertEqual(parsed.alias, old)
            with self.assertRaises(ValueError):
                m.validate(old)
            m.validate(new)

    def test_module_name_gives_every_case_of_module_name_txt(self) -> None:
        rows = cases("module-name.txt")
        self.assertGreater(len(rows), 10)
        for left, right in rows:
            with self.subTest(case=left):
                if left == "refuse":
                    with self.assertRaises(ValueError):
                        m.module_name(right)
                else:
                    self.assertEqual(m.module_name(left), right)


class Parts(unittest.TestCase):
    def test_the_parts_of_an_id(self) -> None:
        parsed = m.parse("robotera/xhand1-lite")
        self.assertEqual((parsed.maker, parsed.model), ("robotera", "xhand1-lite"))
        self.assertEqual(str(parsed), "robotera/xhand1-lite")

    def test_a_non_string_is_a_type_error(self) -> None:
        with self.assertRaises(TypeError):
            m.validate(None)  # type: ignore[arg-type]


if __name__ == "__main__":
    unittest.main()
