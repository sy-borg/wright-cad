"""Hosted-workspace reporting and local preview mirroring in MCP tool results.

A hosted engine's project root can differ from the MCP process/shell cwd.
Tool results must surface `workspace_root` so relative render/export paths
are unambiguous before the agent writes files. Render previews must also land
somewhere the shell workflow can open them, reported as `local_saved_to`.
"""
import base64
import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from wright.mcp_server import McpServer, SCENE_BBOX_NOTE

PNG_B64 = base64.b64encode(b"\x89PNG\r\n\x1a\npreview").decode("ascii")


class _WorkspaceCad:
    def __init__(self, root: str | None) -> None:
        self.shared = True
        self.generation = 0
        self.root = root
        self.calls: list[str] = []
        self.requests: list[tuple[str, dict | None]] = []
        self.render_without_path = False

    def call(self, method: str, params: dict | None = None) -> dict:
        self.calls.append(method)
        self.requests.append((method, dict(params or {})))
        if method == "initialize":
            info = {"result": "initialized", "protocol_version": 1, "server": "wright"}
            if self.root is not None:
                info["workspace_root"] = self.root
            return info
        if method == "add_box":
            return {"result": "entity_created", "doc": 1, "entity": 1, "mesh": {}}
        if method == "list_documents":
            return {"result": "documents", "docs": []}
        if method == "get_scene":
            entity = {
                "id": 1,
                "name": "body",
                "translation": [0, 0, 0],
                "rotation_deg": [0, 0, 0],
                "scale": [1, 1, 1],
                "world_bbox": {"min": [0, 0, 0], "max": [10, 20, 30]},
                "color": [0.8, 0.8, 0.8, 1],
            }
            if params.get("include_meshes", True):
                entity["mesh"] = {
                    "positions": [[0, 0, 0], [10, 20, 30]],
                    "indices": [0, 1, 0],
                }
            else:
                entity["mesh_stats"] = {
                    "verts": 2,
                    "tris": 1,
                    "local_bbox": {"min": [0, 0, 0], "max": [10, 20, 30]},
                }
            return {"result": "scene", "doc": 1, "entities": [entity]}
        if method == "get_parameters":
            return {"result": "parameters", "params": {}}
        if method == "render_offscreen":
            rendered = {
                "result": "rendered",
                "doc": 1,
                "width": 4,
                "height": 4,
                "png_base64": PNG_B64,
            }
            if not self.render_without_path:
                rendered["path"] = f"{self.root}/renders/part.png"
            return rendered
        if method == "batch":
            return {
                "result": "batch_executed",
                "commands": 1,
                "atomic": False,
                "results": [self.call("render_offscreen", {"doc": 1, "path": "renders/part.png"})],
            }
        raise AssertionError(f"unexpected method {method}")


class McpWorkspaceTest(unittest.TestCase):
    def setUp(self) -> None:
        self.preview_dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.preview_dir.cleanup)
        self.env = mock.patch.dict(os.environ, {"WRIGHT_PREVIEW_DIR": self.preview_dir.name})
        self.env.start()
        self.addCleanup(self.env.stop)

    def test_execute_reports_workspace_root_once(self) -> None:
        server = McpServer()
        cad = _WorkspaceCad("/project")
        server._cad = cad
        result = server._tool_execute({"commands": [{"method": "add_box", "doc": 1}]})
        payload = json.loads(result["content"][0]["text"])
        self.assertEqual(payload["workspace_root"], "/project")
        # Cached per attachment.
        server._tool_execute({"commands": [{"method": "add_box", "doc": 1}]})
        self.assertEqual(cad.calls.count("initialize"), 1)

    def test_render_metadata_reports_root_saved_path_and_local_mirror(self) -> None:
        server = McpServer()
        server._cad = _WorkspaceCad("/project")
        result = server._tool_render({"doc": 1, "path": "renders/part.png"})
        meta = json.loads(result["content"][1]["text"])
        self.assertEqual(meta["workspace_root"], "/project")
        self.assertEqual(meta["saved_to"], "/project/renders/part.png")
        expected = Path(self.preview_dir.name) / "renders" / "part.png"
        self.assertEqual(meta["local_saved_to"], str(expected.resolve()))
        self.assertEqual(expected.read_bytes(), base64.b64decode(PNG_B64))

    def test_render_local_path_writes_host_copy_without_sending_it(self) -> None:
        server = McpServer()
        cad = _WorkspaceCad("/project")
        cad.render_without_path = True
        server._cad = cad
        local = Path(self.preview_dir.name) / "absolute" / "view.png"
        result = server._tool_render({"doc": 1, "local_path": str(local)})
        meta = json.loads(result["content"][1]["text"])
        self.assertEqual(meta["local_saved_to"], str(local.resolve()))
        self.assertEqual(local.read_bytes(), base64.b64decode(PNG_B64))
        render_params = [p for m, p in cad.requests if m == "render_offscreen"][-1]
        self.assertNotIn("local_path", render_params)
        self.assertNotIn("path", render_params)

    def test_render_forwards_entities_and_poses(self) -> None:
        server = McpServer()
        cad = _WorkspaceCad("/project")
        cad.render_without_path = True
        server._cad = cad
        server._tool_render(
            {
                "doc": 1,
                "entities": [2],
                "poses": {"2": {"translation": [0, 0, 5]}},
            }
        )
        render_params = [p for m, p in cad.requests if m == "render_offscreen"][-1]
        self.assertEqual(render_params["entities"], [2])
        self.assertEqual(render_params["poses"], {"2": {"translation": [0, 0, 5]}})

    def test_local_mirror_rejects_parent_escape_but_still_returns_image(self) -> None:
        server = McpServer()
        server._cad = _WorkspaceCad("/project")
        result = server._tool_render({"doc": 1, "path": "../escape.png"})
        self.assertEqual(result["content"][0]["type"], "image")
        meta = json.loads(result["content"][1]["text"])
        self.assertNotIn("local_saved_to", meta)
        self.assertIn("local_save_error", meta)
        self.assertFalse(
            (Path(self.preview_dir.name).parent / "escape.png").exists()
        )

    def test_execute_render_mirrors_saved_preview_locally(self) -> None:
        server = McpServer()
        server._cad = _WorkspaceCad("/project")
        result = server._tool_execute(
            {"commands": [{"method": "render_offscreen", "doc": 1, "path": "renders/part.png"}]}
        )
        payload = json.loads(result["content"][0]["text"])
        rendered = payload["results"][0]["result"]
        expected = Path(self.preview_dir.name) / "renders" / "part.png"
        self.assertEqual(rendered["local_saved_to"], str(expected.resolve()))
        self.assertEqual(expected.read_bytes(), base64.b64decode(PNG_B64))
        self.assertIn("png_base64", rendered)  # summarized as a pointer, not data

    def test_execute_nested_batch_render_mirrors_locally(self) -> None:
        server = McpServer()
        server._cad = _WorkspaceCad("/project")
        result = server._tool_execute(
            {
                "commands": [
                    {
                        "method": "batch",
                        "commands": [
                            {"method": "render_offscreen", "doc": 1, "path": "renders/part.png"}
                        ],
                    }
                ]
            }
        )
        payload = json.loads(result["content"][0]["text"])

        def find_local(value):
            if isinstance(value, dict):
                if "local_saved_to" in value:
                    return value["local_saved_to"]
                for item in value.values():
                    found = find_local(item)
                    if found is not None:
                        return found
            elif isinstance(value, list):
                for item in value:
                    found = find_local(item)
                    if found is not None:
                        return found
            return None

        expected = Path(self.preview_dir.name) / "renders" / "part.png"
        self.assertEqual(find_local(payload), str(expected.resolve()))
        self.assertTrue(expected.is_file())

    def test_scene_reports_workspace_root(self) -> None:
        server = McpServer()
        server._cad = _WorkspaceCad("/project")
        result = server._tool_scene({"doc": 1})
        payload = json.loads(result["content"][0]["text"])
        self.assertEqual(payload["workspace_root"], "/project")
        self.assertIn("world_bbox", payload["bbox_note"])
        self.assertIn("local_bbox", payload["bbox_note"])
        self.assertIn("recenter", payload["bbox_note"])

    def test_scene_explains_local_vs_world_bbox_for_recentered_results(self) -> None:
        class _SceneCad:
            shared = False
            generation = 0

            def call(self, method: str, params: dict | None = None) -> dict:
                if method == "get_scene":
                    return {
                        "doc": 1,
                        "entities": [
                            {
                                "id": 10,
                                "name": "body",
                                "translation": [110, 110, 57],
                                "rotation_deg": [90, 0, 0],
                                "scale": [1, 1, 1],
                                "world_bbox": {
                                    "min": [59.63, 28.98, 0],
                                    "max": [160.37, 191.02, 114],
                                },
                                "color": [0.8, 0.8, 0.82, 1],
                                "mesh": {
                                    "positions": [
                                        [-50.37, -57, -81.02],
                                        [50.37, 57, 81.02],
                                    ],
                                    "indices": [0, 1, 0],
                                },
                            }
                        ],
                    }
                if method == "get_parameters":
                    return {"params": {}}
                raise AssertionError(f"unexpected method {method}")

        server = McpServer()
        server._cad = _SceneCad()
        result = server._tool_scene({"doc": 1})
        payload = json.loads(result["content"][0]["text"])
        entity = payload["entities"][0]
        self.assertEqual(entity["translation"], [110, 110, 57])
        self.assertEqual(entity["world_bbox"]["min"], [59.63, 28.98, 0])
        self.assertAlmostEqual(entity["local_bbox"][0][0], -50.37)
        self.assertEqual(payload["bbox_note"], SCENE_BBOX_NOTE)

    def test_scene_requests_mesh_summary_without_raw_meshes(self) -> None:
        server = McpServer()
        cad = _WorkspaceCad("/project")
        server._cad = cad
        result = server._tool_scene({"doc": 1})
        payload = json.loads(result["content"][0]["text"])
        scene_params = [p for m, p in cad.requests if m == "get_scene"][-1]
        self.assertIs(scene_params.get("include_meshes"), False)
        entity = payload["entities"][0]
        self.assertNotIn("mesh", entity)
        self.assertEqual(entity["verts"], 2)
        self.assertEqual(entity["tris"], 1)
        self.assertEqual(entity["local_bbox"], {"min": [0, 0, 0], "max": [10, 20, 30]})

    def test_scene_accepts_engine_mesh_stats_directly(self) -> None:
        class _SummaryCad:
            shared = False
            generation = 0

            def call(self, method: str, params: dict | None = None) -> dict:
                if method == "get_scene":
                    return {
                        "doc": 1,
                        "entities": [
                            {
                                "id": 1,
                                "name": "body",
                                "translation": [0, 0, 0],
                                "rotation_deg": [0, 0, 0],
                                "scale": [1, 1, 1],
                                "world_bbox": {"min": [0, 0, 0], "max": [1, 1, 1]},
                                "color": [1, 1, 1, 1],
                                "mesh_stats": {
                                    "verts": 8,
                                    "tris": 12,
                                    "local_bbox": {"min": [-1, -1, -1], "max": [1, 1, 1]},
                                },
                            }
                        ],
                    }
                if method == "get_parameters":
                    return {"params": {}}
                raise AssertionError(f"unexpected method {method}")

        server = McpServer()
        server._cad = _SummaryCad()
        result = server._tool_scene({"doc": 1})
        payload = json.loads(result["content"][0]["text"])
        entity = payload["entities"][0]
        self.assertEqual(entity["verts"], 8)
        self.assertEqual(entity["tris"], 12)
        self.assertEqual(entity["local_bbox"], {"min": [-1, -1, -1], "max": [1, 1, 1]})

    def test_scene_falls_back_to_legacy_mesh_only_response(self) -> None:
        server = McpServer()
        server._cad = _WorkspaceCad("/project")
        # Simulate an older engine that ignores include_meshes and returns mesh.
        original_call = server._cad.call

        def legacy_call(method: str, params: dict | None = None) -> dict:
            if method == "get_scene":
                response = original_call("get_scene", {**(params or {}), "include_meshes": True})
                for entity in response["entities"]:
                    entity.pop("mesh_stats", None)
                return response
            return original_call(method, params)

        server._cad.call = legacy_call  # type: ignore[method-assign]
        result = server._tool_scene({"doc": 1})
        payload = json.loads(result["content"][0]["text"])
        entity = payload["entities"][0]
        self.assertNotIn("mesh", entity)
        self.assertEqual(entity["verts"], 2)
        self.assertEqual(entity["tris"], 1)
        self.assertIsNotNone(entity["local_bbox"])

    def test_local_engine_omits_workspace_root(self) -> None:
        server = McpServer()
        server._cad = _WorkspaceCad(None)
        result = server._tool_execute({"commands": [{"method": "add_box", "doc": 1}]})
        payload = json.loads(result["content"][0]["text"])
        self.assertNotIn("workspace_root", payload)

    def test_reconnect_refreshes_workspace_root(self) -> None:
        server = McpServer()
        cad = _WorkspaceCad("/first")
        server._cad = cad
        first = json.loads(server._tool_execute({"commands": []})["content"][0]["text"])
        self.assertEqual(first["workspace_root"], "/first")
        cad.generation += 1
        cad.root = "/second"
        second = json.loads(server._tool_execute({"commands": []})["content"][0]["text"])
        self.assertEqual(second["workspace_root"], "/second")
        self.assertEqual(cad.calls.count("initialize"), 2)


if __name__ == "__main__":
    unittest.main()
