"""Payload-shape regressions for the M26 variants, expressions and datum methods.

No server is needed: a fake transport records the JSON line each call sends.

    .venv/bin/python -m unittest discover -s python/tests
"""
import json
import unittest

from wright import Wright


class _RecordingTransport:
    def __init__(self) -> None:
        self.sent: list[str] = []

    def send(self, line: str) -> None:
        self.sent.append(line)

    def recv(self, rid: int, timeout: float = 30.0) -> dict:
        return {"jsonrpc": "2.0", "id": rid, "result": {"ok": {}}}

    def close(self) -> None:
        pass


class VariantsClientTests(unittest.TestCase):
    def setUp(self) -> None:
        self.transport = _RecordingTransport()
        self.cad = Wright(self.transport)

    def last(self) -> dict:
        return json.loads(self.transport.sent[-1])

    def test_set_parameter_forwards_ranges_and_derived(self) -> None:
        self.cad.set_parameter(
            1, "w", 10, min=0, max=100, step=0.5, unit="mm", derived=False
        )
        msg = self.last()
        self.assertEqual(msg["method"], "set_parameter")
        self.assertEqual(
            {k: msg["params"][k] for k in ("min", "max", "step", "unit", "derived")},
            {"min": 0, "max": 100, "step": 0.5, "unit": "mm", "derived": False},
        )

        self.cad.set_parameter(1, "area", "w*h", derived=True, unit="mm^2")
        msg = self.last()
        self.assertEqual(msg["params"]["value"], "w*h")
        self.assertTrue(msg["params"]["derived"])

    def test_config_methods_forward_rows_and_diff(self) -> None:
        self.cad.set_config(
            1, "L", overrides={"w": 100, "h": "w/2"}, suppressed=[2], description="large"
        )
        msg = self.last()
        self.assertEqual(msg["method"], "set_config")
        self.assertEqual(msg["params"]["overrides"], {"w": 100, "h": "w/2"})
        self.assertEqual(msg["params"]["suppressed"], [2])

        self.cad.apply_config(1, "L")
        self.assertEqual(self.last()["params"]["name"], "L")
        self.cad.apply_config(1)
        self.assertIsNone(self.last()["params"]["name"])

        self.cad.diff_configs(1, "L", a="S")
        self.assertEqual(self.last()["params"], {"doc": 1, "a": "S", "b": "L"})

    def test_set_datum_builds_each_wire_shape(self) -> None:
        self.cad.set_datum(
            1, "deck", "plane", origin=(0, 0, "h"), normal=(0, 0, 1), x_axis=(1, 0, 0)
        )
        msg = self.last()
        self.assertEqual(msg["method"], "set_datum")
        self.assertEqual(
            msg["params"]["datum"],
            {
                "kind": "plane",
                "origin": [0, 0, "h"],
                "normal": [0, 0, 1],
                "x_axis": [1, 0, 0],
            },
        )

        self.cad.set_datum(1, "pin", "axis", origin=(0, 0, 0), direction=(0, 0, 1))
        self.assertEqual(self.last()["params"]["datum"]["kind"], "axis")
        self.cad.set_datum(1, "origin", "point", position=(1, 2, 3))
        self.assertEqual(self.last()["params"]["datum"]["position"], [1, 2, 3])

        with self.assertRaises(ValueError):
            self.cad.set_datum(1, "bad", "plane", origin=(0, 0, 0))

    def test_named_datum_plane_sugar(self) -> None:
        self.cad.add_sketch(1, "badge", plane={"named": "deck"})
        msg = self.last()
        self.assertEqual(msg["params"]["plane"], {"named": {"name": "deck"}})

        self.cad.section(1, entity=1, plane={"named": {"name": "deck"}})
        self.assertEqual(
            self.last()["params"]["plane"], {"named": {"name": "deck"}}
        )

    def test_exports_forward_the_variant(self) -> None:
        self.cad.export_stl(1, "/tmp/a.stl", config="L")
        self.assertEqual(self.last()["params"]["config"], "L")
        self.cad.export_3mf(1, "/tmp/a.3mf", config="S")
        self.assertEqual(self.last()["params"]["config"], "S")
        self.cad.export_step(1, "/tmp/a.step", config="M")
        self.assertEqual(self.last()["params"]["config"], "M")
        self.cad.export_drawing(1, "/tmp/a.svg", config="L")
        self.assertEqual(self.last()["params"]["config"], "L")

    def test_mate_accepts_a_named_datum(self) -> None:
        self.cad.mate(1, "coincident", "socket", (2, "bottom"))
        msg = self.last()
        self.assertEqual(msg["params"]["a"], {"datum": "socket"})
        self.assertEqual(msg["params"]["b"], {"instance": 2, "connector": "bottom"})


if __name__ == "__main__":
    unittest.main()
