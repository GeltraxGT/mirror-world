"""Slice C tests: the web demo is self-contained and honestly labelled."""

import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
WEB = ROOT / "web"


def read(path):
    return Path(path).read_text(encoding="utf-8")


class DemoFilesTest(unittest.TestCase):
    def test_web_files_exist(self):
        for name in ("index.html", "mirror.js", "style.css", "favicon.svg"):
            self.assertTrue((WEB / name).is_file(), f"web/{name} missing")

    def test_no_external_resources(self):
        # The SVG xmlns is a namespace identifier, never fetched; it is the
        # only permitted URL-shaped string. Everything else must be local.
        xmlns = 'xmlns="http://www.w3.org/2000/svg"'
        for path in sorted(WEB.iterdir()):
            if not path.is_file():
                continue
            text = read(path).replace(xmlns, "")
            self.assertNotIn("http://", text, f"{path.name} references http://")
            self.assertNotIn("https://", text, f"{path.name} references https://")
            self.assertNotIn("//cdn", text, f"{path.name} references a CDN")
            for attr in re.findall(r'(?:src|href)\s*=\s*"([^"]+)"', text):
                self.assertFalse(
                    attr.startswith(("http:", "https:", "//")),
                    f"{path.name} loads external resource {attr}",
                )

    def test_simulation_label_present(self):
        html = read(WEB / "index.html").lower()
        self.assertIn("in-browser simulation", html)
        self.assertIn("no real equipment is connected", html)

    def test_root_redirects_to_web(self):
        root = read(ROOT / "index.html")
        self.assertIn("url=web/", root)

    def test_favicon_referenced_relatively(self):
        html = read(WEB / "index.html")
        self.assertIn('rel="icon" href="favicon.svg"', html)

    def test_fault_buttons_present(self):
        html = read(WEB / "index.html")
        for fault in ("leak", "pump_degraded", "heater_stuck", "sensor_drift"):
            self.assertIn(f'data-fault="{fault}"', html)
        self.assertIn('id="fault-heal"', html)

    def test_whatif_hooks_present(self):
        html = read(WEB / "index.html")
        self.assertIn('id="whatif-risky"', html)
        self.assertIn('id="whatif-safe"', html)
        self.assertIn('id="whatif-result"', html)
        js = read(WEB / "mirror.js")
        self.assertIn("function whatIf(", js)
        self.assertIn("runWhatIf", js)

    def test_transport_and_accessibility_hooks(self):
        html = read(WEB / "index.html")
        for hook in ("btn-play", "btn-step", "btn-reset", "alarm-banner",
                     "loading", "real-liquid", "twin-liquid"):
            self.assertIn(f'id="{hook}"', html)
        js = read(WEB / "mirror.js")
        self.assertIn("prefers-reduced-motion", js)
        self.assertIn("keydown", js)
        self.assertIn("__mirror", js)

    def test_core_rules_mirrored_in_js(self):
        js = read(WEB / "mirror.js")
        # Complementary filter, hysteresis thresholds, safe bounds.
        self.assertIn("0.65 * predicted", js)
        self.assertIn("0.35 * obs", js)
        self.assertIn("ALARM_THRESHOLD = 3.0", js)
        self.assertIn("ALARM_WINDOW = 5", js)
        for bound in ("levelMin: 100", "levelMax: 950",
                      "tempMax: 85", "pressureMax: 200"):
            self.assertIn(bound, js)


if __name__ == "__main__":
    unittest.main()
