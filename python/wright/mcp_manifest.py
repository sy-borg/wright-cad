"""Build the engine-served MCP manifest from the Python adapter's text.

The MCP adapter in ``mcp_server.py`` and the help layer in ``guide.py`` own the
tool descriptions and topic guides. Remote adapters (the cloud gateway) must not
carry a second copy, so this module renders them into one JSON document that the
engine embeds and serves as the ``mcp_manifest`` query:

    crates/protocol/assets/mcp_manifest.json

Each tool carries an extra ``handler`` key naming the adapter behaviour the
remote transport must provide (``execute``, ``scene``, ``render`` or ``help``).
That key is engine/remote-adapter plumbing, not part of the MCP tool schema; the
gateway strips it before answering ``tools/list``.

Regenerate after editing the descriptions or guides:

    python -m wright.mcp_manifest --write

``--check`` exits non-zero when the checked-in file is stale, and the test suite
asserts the same thing. The JSON is generated from the Python adapter rather
than the other way round so ``wright_help`` keeps working with no engine
attached.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

from . import guide, mcp_server

MANIFEST_VERSION = 1

# The four intent-level tools the adapter knows how to drive. A remote adapter
# implements these handler kinds; it does not hard-code tool names.
HANDLERS = {
    "wright_help": "help",
    "wright_execute": "execute",
    "wright_scene": "scene",
    "wright_render": "render",
}

# Method names answered as help inside a bus batch (the Python client does the
# same locally, so ``wright_execute`` can carry a help request).
INLINE_HELP_METHODS = ("?", "help", "wright.help", "wright_help")

JSON_PATH = (
    Path(__file__).resolve().parents[2]
    / "crates"
    / "protocol"
    / "assets"
    / "mcp_manifest.json"
)


def build_manifest() -> dict[str, Any]:
    """Return the complete engine-owned MCP manifest."""
    topics = list(guide.TOPIC_ORDER)
    guides = {topic: guide.help_text(topic) for topic in topics}
    aliases = {
        alias: target
        for alias, target in guide._topic_map().items()
        if alias not in topics
    }
    tools: list[dict[str, Any]] = []
    for tool in mcp_server.TOOLS:
        name = tool["name"]
        handler = HANDLERS.get(name)
        if handler is None:
            raise SystemExit(
                f"mcp_server.TOOLS has no handler mapping for {name!r}; "
                "add it to mcp_manifest.HANDLERS"
            )
        tools.append({**tool, "handler": handler})
    return {
        "manifest_version": MANIFEST_VERSION,
        "instructions": mcp_server.INSTRUCTIONS,
        "tools": tools,
        "help": {
            "index": guide.help_text(None),
            "topics": topics,
            "guides": guides,
            "aliases": dict(sorted(aliases.items())),
            "inline_methods": list(INLINE_HELP_METHODS),
        },
    }


def render(manifest: dict[str, Any] | None = None) -> str:
    value = build_manifest() if manifest is None else manifest
    return json.dumps(value, indent=2, ensure_ascii=False) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--write", action="store_true", help="rewrite the checked-in manifest"
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="exit non-zero when the checked-in manifest is stale",
    )
    args = parser.parse_args(argv)

    rendered = render()
    if args.write:
        JSON_PATH.parent.mkdir(parents=True, exist_ok=True)
        JSON_PATH.write_text(rendered, encoding="utf-8")
        print(f"wrote {JSON_PATH}")
        return 0
    if args.check:
        current = JSON_PATH.read_text(encoding="utf-8") if JSON_PATH.is_file() else ""
        if current != rendered:
            print(
                "mcp_manifest.json is stale; run "
                "`python -m wright.mcp_manifest --write`",
                file=sys.stderr,
            )
            return 1
        print("mcp_manifest.json is current")
        return 0
    sys.stdout.write(rendered)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
