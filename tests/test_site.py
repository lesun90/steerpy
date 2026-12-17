"""The web page and the Python folder must agree."""

import pathlib
import re
import unittest

ROOT = pathlib.Path(__file__).resolve().parent.parent
PAGE = (ROOT / "index.html").read_text(encoding="utf-8")
# alternative code kept for reference; the page does not offer it
EXAMPLES = {"modules/controller/controller_pure_pursuit.py", "modules/planner/planner_lattice.py"}
SCRIPTS = {p.name: p.read_text(encoding="utf-8") for p in (ROOT / "web" / "js").glob("*.js")}


class SiteTest(unittest.TestCase):
    def test_every_python_file_is_loaded_by_the_page(self):
        listed = re.findall(r"^  '(.+\.py)',$", SCRIPTS["python-files.js"], re.M)
        src = ROOT / "src"
        present = {p.relative_to(src).as_posix() for p in src.rglob("*.py")}
        self.assertEqual(set(listed), present - EXAMPLES)

    def test_every_element_the_scripts_use_is_on_the_page(self):
        ids = set(re.findall(r'\bid="(\w+)"', PAGE))
        used = set()
        for name, text in SCRIPTS.items():
            used.update(re.findall(r"\$\('(\w+)'\)", text))
        for group in re.findall(r"(?:pane|editor|lines|error|run|reset|import|export): '(\w+)'", SCRIPTS["reader-files.js"]):
            used.add(group)
        self.assertEqual(used - ids, set())

    def test_scripts_import_only_files_that_exist(self):
        for name, text in SCRIPTS.items():
            for target in re.findall(r"from '\./(.+?)'", text):
                self.assertIn(target, SCRIPTS, name)


if __name__ == "__main__":
    unittest.main()
