"""Tests for the MCP server's engine attachment policy.

Live preview should be the default: the MCP server uses `Wright.open()`,
which joins a running shared backend and only spawns a private engine when
there is none. `Wright.spawn()` must not be called directly, or a viewer
would never see the agent's work.
"""
import io
import unittest
from contextlib import redirect_stderr
from unittest import mock

from wright import Wright
from wright.mcp_server import McpServer


class _FakeCad:
    def __init__(self, shared: bool) -> None:
        self.shared = shared


class McpAttachTest(unittest.TestCase):
    def test_uses_open_so_live_preview_is_the_default(self) -> None:
        server = McpServer()
        fake = _FakeCad(shared=True)
        stderr = io.StringIO()
        with mock.patch.object(Wright, "open", return_value=fake) as opened, \
                redirect_stderr(stderr):
            self.assertIs(server.cad, fake)
            self.assertIs(server.cad, fake)  # lazy + cached
        opened.assert_called_once_with()
        self.assertIn("live preview", stderr.getvalue())

    def test_private_fallback_is_reported(self) -> None:
        server = McpServer()
        fake = _FakeCad(shared=False)
        stderr = io.StringIO()
        with mock.patch.object(Wright, "open", return_value=fake), \
                redirect_stderr(stderr):
            self.assertIs(server.cad, fake)
        message = stderr.getvalue()
        self.assertIn("private", message)
        self.assertIn("wright up", message)

    def test_spawn_is_not_used_directly(self) -> None:
        server = McpServer()
        with mock.patch.object(Wright, "open", return_value=_FakeCad(shared=True)), \
                mock.patch.object(Wright, "spawn") as spawn, \
                redirect_stderr(io.StringIO()):
            server.cad
        spawn.assert_not_called()


if __name__ == "__main__":
    unittest.main()
