"""The engine-served MCP manifest must match the adapter's live text.

``mcp_manifest.py`` renders the checked-in JSON the Rust engine embeds; this
test is the drift alarm. Regenerate with:

    python -m wright.mcp_manifest --write
"""
import json
import unittest

from wright import client, guide, mcp_manifest, mcp_server


class ManifestFileTest(unittest.TestCase):
    def test_checked_in_manifest_is_current(self) -> None:
        self.assertTrue(
            mcp_manifest.JSON_PATH.is_file(),
            f"missing {mcp_manifest.JSON_PATH}; run "
            "`python -m wright.mcp_manifest --write`",
        )
        on_disk = json.loads(mcp_manifest.JSON_PATH.read_text(encoding="utf-8"))
        self.assertEqual(
            on_disk,
            mcp_manifest.build_manifest(),
            "crates/protocol/assets/mcp_manifest.json is stale; run "
            "`python -m wright.mcp_manifest --write`",
        )

    def test_tools_are_unique_and_carry_a_handler(self) -> None:
        manifest = mcp_manifest.build_manifest()
        tools = manifest["tools"]
        names = [tool["name"] for tool in tools]
        self.assertEqual(len(names), len(set(names)))
        self.assertEqual(names, [tool["name"] for tool in mcp_server.TOOLS])
        for tool in tools:
            self.assertIn(tool["handler"], set(mcp_manifest.HANDLERS.values()))
            self.assertEqual(tool["inputSchema"]["type"], "object")
            self.assertTrue(tool["description"])

    def test_help_covers_every_topic_and_alias(self) -> None:
        manifest = mcp_manifest.build_manifest()
        help_data = manifest["help"]
        topics = help_data["topics"]
        self.assertEqual(topics, list(guide.TOPIC_ORDER))
        self.assertEqual(set(help_data["guides"]), set(topics))
        self.assertEqual(help_data["index"], guide.help_text())
        for topic in topics:
            self.assertEqual(help_data["guides"][topic], guide.help_text(topic))
        for alias, target in help_data["aliases"].items():
            self.assertIn(target, topics, alias)
            self.assertNotIn(alias, topics, "identity aliases are redundant")
            self.assertEqual(guide.help_text(alias), guide.help_text(target))

    def test_inline_help_methods_match_the_client(self) -> None:
        manifest = mcp_manifest.build_manifest()
        self.assertEqual(
            set(manifest["help"]["inline_methods"]),
            set(client._HELP_METHODS),
        )


if __name__ == "__main__":
    unittest.main()
