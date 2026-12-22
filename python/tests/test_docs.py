"""Consistency checks between the bus command table and its documentation.

`Command::meta()` is the source of truth for bus methods. The README command
reference and `mcp_server.EXECUTE_DESCRIPTION` are hand-maintained copies that
agents read, so a new command must not appear in the protocol without showing
up in both.
"""
import re
import unittest
from pathlib import Path

from wright.mcp_server import EXECUTE_DESCRIPTION

REPO = Path(__file__).resolve().parents[2]
PROTOCOL = REPO / "crates" / "protocol" / "src" / "lib.rs"
README = REPO / "README.md"


def _bus_commands() -> set[str]:
    text = PROTOCOL.read_text(encoding="utf-8")
    return set(
        re.findall(
            r'CommandMeta::(?:query|session|modeling)\(\s*"([a-z0-9_]+)"', text
        )
    )


def _mentions(text: str, command: str) -> bool:
    return re.search(rf"\b{re.escape(command)}\b", text) is not None


class DocsConsistencyTest(unittest.TestCase):
    def test_command_reference_matches_the_bus(self) -> None:
        if not PROTOCOL.is_file():
            self.skipTest("protocol source not available")
        commands = _bus_commands()
        self.assertTrue(commands, "no command tags found in the protocol source")

        readme = README.read_text(encoding="utf-8")
        start_marker = "Commands, grouped by intent:"
        end_marker = "`get_program` returns"
        self.assertIn(start_marker, readme)
        self.assertIn(end_marker, readme)
        reference = readme[
            readme.index(start_marker) : readme.index(end_marker, readme.index(start_marker))
        ]
        missing = sorted(command for command in commands if not _mentions(reference, command))
        self.assertEqual(
            missing,
            [],
            "README.md command reference is missing bus commands",
        )

    def test_execute_description_matches_the_bus(self) -> None:
        if not PROTOCOL.is_file():
            self.skipTest("protocol source not available")
        commands = _bus_commands()
        self.assertTrue(commands, "no command tags found in the protocol source")
        missing = sorted(
            command
            for command in commands
            if not _mentions(EXECUTE_DESCRIPTION, command)
        )
        self.assertEqual(
            missing,
            [],
            "mcp_server.EXECUTE_DESCRIPTION is missing bus commands",
        )


if __name__ == "__main__":
    unittest.main()
