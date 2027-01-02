"""Payload-shape regressions for the M30 interoperability export methods."""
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


class InteropClientTests(unittest.TestCase):
    def setUp(self) -> None:
        self.transport = _RecordingTransport()
        self.cad = Wright(self.transport)

    def last(self) -> dict:
        return json.loads(self.transport.sent[-1])

    def test_new_export_methods_forward_selection_and_config(self) -> None:
        for method, path in [
            ("export_gltf", "/tmp/a.gltf"),
            ("export_glb", "/tmp/a.glb"),
            ("export_obj", "/tmp/a.obj"),
            ("export_ply", "/tmp/a.ply"),
        ]:
            getattr(self.cad, method)(1, path, entities=[2, 3], config="L")
            msg = self.last()
            self.assertEqual(msg["method"], method)
            self.assertEqual(
                msg["params"],
                {"doc": 1, "path": path, "entities": [2, 3], "config": "L"},
            )

    def test_gltf_binary_and_format_route_to_glb(self) -> None:
        self.cad.export_gltf(1, "/tmp/a.bin", binary=True)
        self.assertEqual(self.last()["method"], "export_glb")
        self.cad.export_gltf(1, "/tmp/a.bin", format="glb")
        self.assertEqual(self.last()["method"], "export_glb")
        self.cad.export_gltf(1, "/tmp/a.gltf")
        self.assertEqual(self.last()["method"], "export_gltf")

    def test_guide_lists_and_aliases_new_commands(self) -> None:
        from wright import guide

        for name in ("export_gltf", "export_glb", "export_obj", "export_ply"):
            self.assertIn(name, guide.COMMANDS)
        self.assertEqual(guide.suggest_command("gltf"), "export_gltf")
        self.assertEqual(guide.suggest_command("ply"), "export_ply")


if __name__ == "__main__":
    unittest.main()
