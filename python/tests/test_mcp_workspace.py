"""Hosted-workspace reporting in MCP tool results.

A hosted engine's project root can differ from the MCP process/shell cwd.
Tool results must surface `workspace_root` so relative render/export paths
are unambiguous before the agent writes files.
"""
import json
import unittest

from wright.mcp_server import McpServer


class _WorkspaceCad:
    def __init__(self, root: str | None) -> None:
        self.shared = True
        self.generation = 0
        self.root = root
        self.calls: list[str] = []

    def call(self, method: str, params: dict | None = None) -> dict:
        self.calls.append(method)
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
            return {"result": "scene", "doc": 1, "entities": []}
        if method == "get_parameters":
            return {"result": "parameters", "params": {}}
        if method == "render_offscreen":
            return {
                "result": "rendered",
                "doc": 1,
                "width": 4,
                "height": 4,
                "png_base64": "AAAA",
                "path": f"{self.root}/renders/part.png",
            }
        raise AssertionError(f"unexpected method {method}")


class McpWorkspaceTest(unittest.TestCase):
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

    def test_render_metadata_reports_root_and_saved_path(self) -> None:
        server = McpServer()
        server._cad = _WorkspaceCad("/project")
        result = server._tool_render({"doc": 1, "path": "renders/part.png"})
        meta = json.loads(result["content"][1]["text"])
        self.assertEqual(meta["workspace_root"], "/project")
        self.assertEqual(meta["saved_to"], "/project/renders/part.png")

    def test_scene_reports_workspace_root(self) -> None:
        server = McpServer()
        server._cad = _WorkspaceCad("/project")
        result = server._tool_scene({"doc": 1})
        payload = json.loads(result["content"][0]["text"])
        self.assertEqual(payload["workspace_root"], "/project")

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
