"""Render paths to local evidence as text, never as dead GitHub links."""
import re

_LOCAL = re.compile(r"\[([^\]\n]+)\]\(\.\./((?:\.sim_out/|board_test_kit/results_v[78]/)[^)\n]*)\)")


def published(text):
    return _LOCAL.sub(lambda m: f"{m[1]}（本机 `{m[2]}`）", text)
