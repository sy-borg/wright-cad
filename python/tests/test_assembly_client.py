"""Payload-shape regressions for the M19 client methods.

No server is needed: a fake transport records the JSON line each call sends,
so the tests pin the wire names and the tuple/dict sugar.

    .venv/bin/python -m unittest discover -s python/tests
"""
import json
import unittest

from wright import Wright


class _RecordingTransport:
    def __init__(self) -> None:
        self.sent: list[str] = []
        self.closed = False

    def send(self, line: str) -> None:
        self.sent.append(line)

    def recv(self, rid: int, timeout: float = 30.0) -> dict:
        return {"jsonrpc": "2.0", "id": rid, "result": {"ok": {}}}

    def close(self) -> None:
        self.closed = True


class AssemblyClientTests(unittest.TestCase):
    def setUp(self) -> None:
        self.transport = _RecordingTransport()
        self.cad = Wright(self.transport)

    def last(self) -> dict:
        return json.loads(self.transport.sent[-1])

    def test_import_part_uses_the_reserved_from_key(self) -> None:
        self.cad.import_part(2, from_doc=1, name="plate")
        msg = self.last()
        self.assertEqual(msg["method"], "import_part")
        self.assertEqual(msg["params"]["from"], 1)
        self.assertIsNone(msg["params"]["path"])
        self.assertEqual(msg["params"]["name"], "plate")

    def test_mate_accepts_pairs_and_dicts(self) -> None:
        self.cad.mate(3, "distance", (1, "top"), {"instance": 2, "connector": "bottom"}, offset=5)
        params = self.last()["params"]
        self.assertEqual(params["kind"], "distance")
        self.assertEqual(params["a"], {"instance": 1, "connector": "top"})
        self.assertEqual(params["b"], {"instance": 2, "connector": "bottom"})
        self.assertEqual(params["offset"], 5)

    def test_export_drawing_normalizes_views_and_annotations(self) -> None:
        self.cad.export_drawing(
            4,
            "/tmp/out.svg",
            views=["front", {"kind": "iso", "at": [10, 20]}],
            annotations=[("NOTE", (5, 6)), {"text": "B", "at": [7, 8]}],
            scale=2,
        )
        params = self.last()["params"]
        self.assertEqual(params["format"], "svg")
        self.assertEqual(
            params["views"],
            [{"view": "front"}, {"view": "iso", "at": [10, 20]}],
        )
        self.assertEqual(
            params["annotations"],
            [{"text": "NOTE", "at": [5, 6]}, {"text": "B", "at": [7, 8]}],
        )
        self.assertEqual(params["scale"], 2)

    def test_export_drawing_m29_options_pass_through(self) -> None:
        self.cad.export_drawing(
            4,
            "/tmp/out.pdf",
            format="pdf",
            views=[
                {
                    "view": "section",
                    "section": {"origin": [0, 0, 0], "normal": [0, 1, 0]},
                },
                {
                    "view": "detail",
                    "detail": {"view": "top", "center": [10, 0, 2], "radius": 5},
                },
            ],
            annotations=[
                {
                    "text": "BORE",
                    "at": [4, 5],
                    "leader": [8, 9],
                    "tolerance": {"upper": 0.05},
                    "frame": {"symbol": "position", "tolerance": 0.05, "datums": ["A"]},
                }
            ],
            revisions=[{"rev": "A", "description": "Initial", "date": "2026-01-01"}],
            sheets=[
                {
                    "title": "sheet one",
                    "views": [{"kind": "front"}],
                    "annotations": [("NOTE", (1, 2))],
                }
            ],
        )
        params = self.last()["params"]
        self.assertEqual(params["format"], "pdf")
        self.assertEqual(params["views"][0]["section"]["normal"], [0, 1, 0])
        self.assertEqual(params["views"][1]["detail"]["radius"], 5)
        self.assertEqual(params["annotations"][0]["tolerance"], {"upper": 0.05})
        self.assertEqual(params["annotations"][0]["frame"]["datums"], ["A"])
        self.assertEqual(params["revisions"][0]["rev"], "A")
        self.assertEqual(params["sheets"][0]["views"], [{"view": "front"}])
        self.assertEqual(params["sheets"][0]["annotations"], [{"text": "NOTE", "at": [1, 2]}])

    def test_add_mate_uses_the_shared_ref_sugar(self) -> None:
        self.cad.add_mate(
            3,
            "gear",
            (1, "axis"),
            {"instance": 2, "connector": "axis"},
            ratio=-3,
        )
        msg = self.last()
        self.assertEqual(msg["method"], "add_mate")
        params = msg["params"]
        self.assertEqual(params["kind"], "gear")
        self.assertEqual(params["a"], {"instance": 1, "connector": "axis"})
        self.assertEqual(params["b"], {"instance": 2, "connector": "axis"})
        self.assertEqual(params["ratio"], -3)
        self.assertIsNone(params["pitch_radius"])
        self.assertIsNone(params["profile"])

    def test_add_instance_carries_color_and_material(self) -> None:
        self.cad.add_instance(
            2,
            "plate",
            "base",
            color=(1, 0, 0, 1),
            material="petg",
        )
        params = self.last()["params"]
        self.assertEqual(params["color"], [1, 0, 0, 1])
        self.assertEqual(params["material"], "petg")

    def test_refresh_part_uses_the_reserved_from_key(self) -> None:
        self.cad.refresh_part(2, "plate", from_doc=1)
        msg = self.last()
        self.assertEqual(msg["method"], "refresh_part")
        self.assertEqual(msg["params"]["name"], "plate")
        self.assertEqual(msg["params"]["from"], 1)
        self.assertIsNone(msg["params"]["path"])

    def test_explode_forwards_the_layout(self) -> None:
        self.cad.explode(2, distance=30, direction=(0, 0, 1), instances=[1, 2])
        params = self.last()["params"]
        self.assertEqual(params["distance"], 30)
        self.assertEqual(params["direction"], [0, 0, 1])
        self.assertEqual(params["instances"], [1, 2])


if __name__ == "__main__":
    unittest.main()
