# SPDX-License-Identifier: Apache-2.0
"""Offline catalog checks use real local products and prebuilt DTBs."""
import json
from pathlib import Path
import tempfile
import unittest

from families import BOARDS, ROOT, inspect, write_catalog


def catalog_data(page):
    marker = '<script type="application/json" id="data">'
    return json.loads(page.split(marker, 1)[1].split('</script>', 1)[0])


class CatalogTests(unittest.TestCase):
    def test_select_compare_and_preserve_file(self):
        rows = inspect(ROOT, soc="mt6750")
        with tempfile.TemporaryDirectory() as work:
            dest = Path(work) / "boards.html"
            write_catalog(ROOT, rows, dest, "ru")
            original = dest.read_text(encoding="utf-8")
            self.assertNotIn("@CATALOG@", original)
            data = catalog_data(original)
            self.assertEqual(data["language"], "ru")
            items = {card["board"]: card for card in data["boards"]}
            self.assertEqual(set(items), {b for b, (_, chip) in BOARDS.items() if chip == "mt6750"})
            m6, m6t = items["m6"], items["m6t"]
            self.assertEqual(m6["kernel"], m6t["kernel"])
            self.assertNotEqual(m6["dtb"], m6t["dtb"])
            self.assertTrue(m6["release"].startswith("6.18.54-remeizu-"))
            self.assertEqual([m6["height"], m6t["height"]], [1280, 1440])
            self.assertEqual([m6["limits"]["recovery"], m6t["limits"]["recovery"]], [32, 64])
            with self.assertRaises(FileExistsError):
                write_catalog(ROOT, rows, dest)
            self.assertEqual(dest.read_text(encoding="utf-8"), original)

    def test_model_text_round_trips_as_data(self):
        row = dict(inspect(ROOT, soc="mt6737m")[0], model="Meizu Test </script> & display")
        with tempfile.TemporaryDirectory() as work:
            dest = Path(work) / "boards.html"
            write_catalog(ROOT, [row], dest)
            page = dest.read_text(encoding="utf-8")
            self.assertNotIn("Test </script>", page)
            self.assertEqual(catalog_data(page)["boards"][0]["model"], "Test </script> & display")
