"""Client wire regressions for the projected get_scene parameters."""
import json
import unittest

from wright import Wright


class _RecordingTransport:
    def __init__(self) -> None:
        self.sent: list[str] = []

    def send(self, line: str) -> None:
        self.sent.append(line)

    def recv(self, rid: int, timeout: float = 30.0) -> dict:
        return {"jsonrpc": "2.0", "id": rid, "result": {"scene": {"doc": 1, "entities": []}}}

    def close(self) -> None:
        pass


class SceneClientTests(unittest.TestCase):
    def test_get_scene_forwards_mesh_and_hidden_projection_flags(self) -> None:
        transport = _RecordingTransport()
        cad = Wright(transport)
        cad.get_scene(1, meshes=False, include_hidden=False)
        request = json.loads(transport.sent[-1])
        self.assertEqual(request["method"], "get_scene")
        self.assertEqual(
            request["params"],
            {"doc": 1, "include_meshes": False, "include_hidden": False},
        )

    def test_get_scene_defaults_to_full_scene(self) -> None:
        transport = _RecordingTransport()
        cad = Wright(transport)
        cad.get_scene(2)
        request = json.loads(transport.sent[-1])
        self.assertEqual(
            request["params"],
            {"doc": 2, "include_meshes": True, "include_hidden": True},
        )

    def test_get_scene_forwards_since_for_deltas(self) -> None:
        transport = _RecordingTransport()
        cad = Wright(transport)
        cad.get_scene(1, since=7)
        request = json.loads(transport.sent[-1])
        self.assertEqual(
            request["params"],
            {
                "doc": 1,
                "include_meshes": True,
                "include_hidden": True,
                "since": 7,
            },
        )


if __name__ == "__main__":
    unittest.main()
