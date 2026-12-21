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
        self.assertEqual(len(ids), len(re.findall(r'\bid="', PAGE)), "an ID is used twice")
        used = set()
        for name, text in SCRIPTS.items():
            used.update(re.findall(r"\$\('(\w+)'\)", text))
        used.update(re.findall(r"click\('(\w+)'", SCRIPTS["main.js"]))
        used.update(re.findall(r"^  (\w+): \['\w+', \d\]", SCRIPTS["settings.js"], re.M))
        self.assertEqual(used - ids, set())

    def test_every_picture_symbol_exists(self):
        symbols = set(re.findall(r'<symbol id="(\w+)"', PAGE))
        used = set(re.findall(r'href="#(icon\w+)"', PAGE))
        for text in SCRIPTS.values():
            used.update(re.findall(r"'#?(icon\w+)'", text))
        self.assertEqual(used, symbols)

    def test_scripts_import_only_files_that_exist(self):
        vendor = ROOT / "web" / "vendor" / "three"
        for name, text in SCRIPTS.items():
            for target in re.findall(r"(?:from |import\()'\./(.+?)'", text):
                self.assertIn(target, SCRIPTS, name)
            for target in re.findall(r"from 'three/(addons/.+?)'", text):
                self.assertTrue((vendor / target).is_file(), f"{name}: {target}")
        for path in vendor.rglob("*.js"):
            for target in re.findall(r"^(?:import|export|\}) .*?from '(\.{1,2}/.+?)'", path.read_text(encoding="utf-8"), re.M):
                self.assertTrue((path.parent / target).is_file(), f"{path.name}: {target}")

    def test_3d_loads_only_when_it_is_wanted(self):
        """Nothing that the page needs to start may import three.js."""
        needed, todo = set(), ["main.js"]
        while todo:
            name = todo.pop()
            if name not in needed:
                needed.add(name)
                todo += re.findall(r"^(?:import|export|\}) .*?from '\./(.+?)'", SCRIPTS[name], re.M)
        self.assertEqual([name for name in needed if "from 'three" in SCRIPTS[name]], [])
        self.assertEqual(set(SCRIPTS) - needed - {"sim-worker.js"}, {"scene3d.js", "shown-pose.js", "landscape3d.js", "obstacles3d.js", "movers3d.js", "car3d.js", "ground.js"})


if __name__ == "__main__":
    unittest.main()
