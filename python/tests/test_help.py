"""Tests for the help/discovery layer.

The command index is the map an agent sees first, so it must not drift from
the bus: the first test parses `Command::meta()` in the protocol crate. The
rest cover the lookup behaviour and the two entry points (Python client and
MCP), including the mistaken `wright.help` call that motivated this module.
"""
import json
import re
import unittest
from pathlib import Path

import wright
from wright import Wright, WrightError
from wright import guide
from wright.guide import help_text, suggest_error
from wright.mcp_server import McpServer

REPO = Path(__file__).resolve().parents[2]
PROTOCOL = REPO / "crates" / "protocol" / "src" / "lib.rs"


class _NoTransport:
    """A transport that fails loudly if help ever needs the engine."""

    def send(self, line: str) -> None:  # pragma: no cover - must not be called
        raise AssertionError(f"help touched the transport: {line}")

    def close(self) -> None:
        pass


class _UnknownMethodCad:
    """Fake engine used to check the teaching error path."""

    def __init__(self) -> None:
        self.generation = 0
        self.shared = False

    def call(self, method: str, params: dict | None = None) -> dict:
        raise WrightError(suggest_error("unknown method: add_cylindr"))

    def __getattr__(self, name: str):
        raise AttributeError(name)


class CommandIndexTest(unittest.TestCase):
    def test_index_matches_the_bus(self) -> None:
        if not PROTOCOL.is_file():
            self.skipTest("protocol source not available")
        text = PROTOCOL.read_text(encoding="utf-8")
        tags = set(
            re.findall(
                r'CommandMeta::(?:query|session|modeling)\(\s*"([a-z0-9_]+)"', text
            )
        )
        self.assertTrue(tags, "no command tags found in the protocol source")
        self.assertEqual(
            tags,
            set(guide.COMMANDS),
            "python/wright/guide.py is missing or inventing bus methods",
        )

    def test_every_command_appears_once(self) -> None:
        self.assertEqual(len(guide.COMMANDS), len(set(guide.COMMANDS)))

    def test_commands_topic_lists_every_group(self) -> None:
        text = help_text("commands")
        for group, names in guide.COMMAND_GROUPS.items():
            self.assertIn(group, text)
            self.assertIn(names[0], text)


class HelpLookupTest(unittest.TestCase):
    def test_no_topic_is_a_short_index(self) -> None:
        text = help_text()
        self.assertIn("WRIGHT HELP", text)
        self.assertIn('wright_help{topic:"start"}', text)
        self.assertIn("commands", text)
        self.assertLess(len(text), 1500)

    def test_topics_return_their_guide(self) -> None:
        self.assertTrue(help_text("start").startswith("WRIGHT: START HERE"))
        self.assertIn("add_sketch", help_text("sketch"))
        self.assertIn("export_stl", help_text("print"))

    def test_topic_aliases(self) -> None:
        self.assertEqual(help_text("sketches"), help_text("sketch"))
        self.assertEqual(help_text("printing"), help_text("print"))

    def test_near_miss_topic_still_answers(self) -> None:
        text = help_text("skecth")
        self.assertIn("Showing topic 'sketch'", text)
        self.assertIn("add_sketch", text)

    def test_unknown_topic_returns_the_index(self) -> None:
        text = help_text("there-is-no-such-topic")
        self.assertIn("No help topic named", text)
        self.assertIn("WRIGHT HELP", text)

    def test_unknown_method_suggests_the_real_command(self) -> None:
        text = suggest_error("unknown method: add_cylindr")
        self.assertIn("unknown method: add_cylindr", text)
        self.assertIn("did you mean `add_cylinder`", text)
        self.assertIn("wright_help", text)

    def test_bus_hint_is_replaced_not_duplicated(self) -> None:
        raw = (
            "unknown method: add_cylindr (hint: the command reference is in "
            "README.md; MCP agents can call wright_help, Python clients "
            "cad.help())"
        )
        text = suggest_error(raw)
        self.assertEqual(text.count("hint:"), 1)
        self.assertNotIn("README.md", text)
        self.assertIn("did you mean `add_cylinder`", text)

    def test_non_method_errors_are_untouched(self) -> None:
        message = "unknown document 3 (hint: ids start at 1)"
        self.assertEqual(suggest_error(message), message)


class ClientHelpTest(unittest.TestCase):
    def test_help_needs_no_engine(self) -> None:
        cad = Wright(_NoTransport())
        self.assertIn("WRIGHT: START HERE", cad.help("start"))

    def test_call_help_is_intercepted(self) -> None:
        cad = Wright(_NoTransport())
        payload = cad.call("help", {"topic": "sketch"})
        self.assertEqual(payload["result"], "help")
        self.assertEqual(payload["topic"], "sketch")
        self.assertIn("add_sketch", payload["text"])
        for alias in ("wright.help", "wright_help", "?"):
            self.assertEqual(cad.call(alias)["result"], "help")

    def test_module_help(self) -> None:
        self.assertIn("WRIGHT HELP", wright.help())


class McpHelpTest(unittest.TestCase):
    def test_tool_is_listed_first(self) -> None:
        server = McpServer()
        result = server.handle({"jsonrpc": "2.0", "id": 1, "method": "tools/list"})
        names = [tool["name"] for tool in result["result"]["tools"]]
        self.assertEqual(names[0], "wright_help")
        self.assertIn("wright_execute", names)

    def test_tool_returns_text_without_an_engine(self) -> None:
        server = McpServer()
        result = server._dispatch_tool("wright_help", {})
        self.assertIn("WRIGHT HELP", result["content"][0]["text"])
        topic = server._dispatch_tool("wright_help", {"topic": "sketch"})
        self.assertIn("add_sketch", topic["content"][0]["text"])

    def test_unknown_tool_points_at_help(self) -> None:
        server = McpServer()
        result = server._dispatch_tool("wright.help", {})
        # Known aliases answer instead of erroring.
        self.assertIn("WRIGHT HELP", result["content"][0]["text"])
        result = server._dispatch_tool("wright_hel", {})
        self.assertTrue(result["isError"])
        self.assertIn("wright_help", result["content"][0]["text"])

    def test_execute_unknown_method_hint(self) -> None:
        server = McpServer()
        server._cad = _UnknownMethodCad()
        result = server._tool_execute({"commands": [{"method": "add_cylindr", "doc": 1}]})
        payload = json.loads(result["content"][0]["text"])
        self.assertTrue(payload["stopped_early"])
        self.assertIn("add_cylinder", payload["results"][0]["error"])
        self.assertIn("wright_help", payload["hint"])


if __name__ == "__main__":
    unittest.main()
