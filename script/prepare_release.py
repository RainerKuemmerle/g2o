#!/usr/bin/env python3
"""Align the version numbers of g2o and g2opy for a release.

usage:
  script/prepare_release.py check              the numbers match (used by the CI)
  script/prepare_release.py check --release    ... and are ready to be released
  script/prepare_release.py set 3.1.0          set the numbers and the date

The version is part of the following files:
  CMakeLists.txt  G2O_VERSION and G2O_LIB_SOVERSION (major.minor)
  pyproject.toml  version of g2opy
  CHANGELOG.md    title of the newest section, "3.1.0 (unreleased)" is replaced
                  by the date of the release

Only edits the files. Committing, tagging, and publishing is up to you. The option
--pypi also asks PyPI whether the version is available, as a version cannot be
uploaded twice.
"""

import argparse
import datetime
import difflib
import json
import re
import subprocess
import sys
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CMAKE = "CMakeLists.txt"
PYPROJECT = "pyproject.toml"
CHANGELOG = "CHANGELOG.md"
UNRELEASED = "unreleased"

VERSION = r"(?:0|[1-9]\d*)\.(?:0|[1-9]\d*)\.(?:0|[1-9]\d*)"
# each pattern has to match exactly once, the group "value" is replaced
PATTERNS = {
    "G2O_VERSION": (CMAKE, r"^set\(G2O_VERSION (?P<value>[^)\s]+)\)"),
    "G2O_LIB_SOVERSION": (CMAKE, r'^set\(G2O_LIB_SOVERSION "(?P<value>[^"]+)"'),
    "g2opy": (PYPROJECT, r'^version = "(?P<value>[^"]+)"'),
}
SECTION = re.compile(
    r"^## (?P<value>(?P<version>\S+) \((?P<date>[^)]+)\))", re.MULTILINE
)


class ReleaseError(Exception):
    """The release cannot be prepared."""


def parse(version):
    if not re.fullmatch(VERSION, version):
        raise ReleaseError(f"'{version}' is not a version like 3.1.0")
    return tuple(int(x) for x in version.split("."))


def soversion(version):
    return version.rpartition(".")[0]


def read_files():
    # bytes to keep the line endings
    return {
        name: (ROOT / name).read_bytes().decode()
        for name in (CMAKE, PYPROJECT, CHANGELOG)
    }


def find(files, key):
    name, pattern = PATTERNS[key]
    matches = list(re.finditer(pattern, files[name], re.MULTILINE))
    if len(matches) != 1:
        raise ReleaseError(f"{name}: found {key} {len(matches)} times instead of once")
    return matches[0]


def substitute(text, match, value):
    return text[: match.start("value")] + value + text[match.end("value") :]


def changelog_sections(files):
    sections = list(SECTION.finditer(files[CHANGELOG]))
    if not sections:
        raise ReleaseError(f"{CHANGELOG}: no section like '## 3.1.0 ({UNRELEASED})'")
    return sections


def is_date(text):
    try:
        return datetime.date.fromisoformat(text).isoformat() == text
    except ValueError:
        return False


def git_lines(*args):
    result = subprocess.run(
        ["git", *args], cwd=ROOT, check=True, capture_output=True, text=True
    )
    return result.stdout.split()


def tag_exists(version, allow_head=False):
    tag = f"v{version}"
    if allow_head and tag in git_lines("tag", "--points-at", "HEAD"):
        return False
    return tag in git_lines("tag", "--list", tag)


def on_pypi(version):
    url = "https://pypi.org/pypi/g2opy/json"
    try:
        with urllib.request.urlopen(url, timeout=20) as response:
            return version in json.load(response)["releases"]
    except (urllib.error.URLError, TimeoutError) as error:
        raise ReleaseError(f"cannot access PyPI: {error}") from error


def availability_errors(version, pypi, allow_head=False):
    errors = []
    if tag_exists(version, allow_head):
        errors.append(f"the tag v{version} already exists")
    if pypi and on_pypi(version):
        errors.append(f"g2opy {version} is already on PyPI")
    return errors


def check(files, release=False, pypi=False):
    """Return the list of problems."""
    values = {key: find(files, key)["value"] for key in PATTERNS}
    newest = changelog_sections(files)[0]
    values[CHANGELOG] = newest["version"]
    for key, value in values.items():
        print(f"{key}: {value}")

    version = values["G2O_VERSION"]
    parse(version)
    expected = dict.fromkeys(values, version)
    expected["G2O_LIB_SOVERSION"] = soversion(version)
    errors = [
        f"{key} is {value}, expected {expected[key]}"
        for key, value in values.items()
        if value != expected[key]
    ]
    date = newest["date"]
    if date != UNRELEASED and not is_date(date):
        errors.append(f"{CHANGELOG}: '{date}' is neither a date nor '{UNRELEASED}'")
    if release:
        if date == UNRELEASED:
            errors.append(f"{CHANGELOG}: {newest['version']} is marked as {UNRELEASED}")
        # the commit to release may already be tagged
        errors += availability_errors(version, pypi, allow_head=True)
    return errors


def set_version(files, version, date, pypi=False):
    """Return the content of the files for releasing the version."""
    new = parse(version)
    current = find(files, "G2O_VERSION")["value"]
    if new < parse(current):
        raise ReleaseError(f"{version} is older than the current version {current}")

    sections = changelog_sections(files)
    newest = sections[0]
    prepared = newest["version"] == version and newest["date"] != UNRELEASED
    if newest["date"] != UNRELEASED and not prepared:
        raise ReleaseError(
            f"{CHANGELOG}: add a section '## {version} ({UNRELEASED})' with the changes"
        )
    for section in sections[1:]:
        if new <= parse(section["version"]):
            raise ReleaseError(f"{CHANGELOG}: {section['version']} is already released")
    end = sections[1].start() if len(sections) > 1 else len(files[CHANGELOG])
    if not re.search(r"^- ", files[CHANGELOG][newest.end() : end], re.MULTILINE):
        raise ReleaseError(f"{CHANGELOG}: the newest section does not list any change")
    errors = availability_errors(version, pypi)
    if errors:
        raise ReleaseError("\n".join(errors))

    result = dict(files)
    for key, (name, _) in PATTERNS.items():
        value = soversion(version) if key == "G2O_LIB_SOVERSION" else version
        result[name] = substitute(result[name], find(result, key), value)
    result[CHANGELOG] = substitute(files[CHANGELOG], newest, f"{version} ({date})")
    return result


def print_diff(old, new):
    for name, text in old.items():
        sys.stdout.writelines(
            line.rstrip("\r\n") + "\n"
            for line in difflib.unified_diff(
                text.splitlines(), new[name].splitlines(), name, name, "", "", 0, ""
            )
        )


def parse_arguments():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    commands = parser.add_subparsers(dest="command", required=True)
    pypi = {"action": "store_true", "help": "check that PyPI lacks the version"}

    check_parser = commands.add_parser("check", help="check that the numbers match")
    check_parser.add_argument(
        "--release",
        action="store_true",
        help="also check that all is set for a release",
    )
    check_parser.add_argument("--pypi", **pypi)

    set_parser = commands.add_parser("set", help="set the numbers for a release")
    set_parser.add_argument("version", help="the version to release, e.g., 3.1.0")
    set_parser.add_argument(
        "--date",
        default=datetime.date.today().isoformat(),
        help="date of the release as YYYY-MM-DD, default: today",
    )
    set_parser.add_argument(
        "--dry-run", action="store_true", help="only show the changes"
    )
    set_parser.add_argument("--pypi", **pypi)

    args = parser.parse_args()
    if args.command == "check" and args.pypi and not args.release:
        parser.error("--pypi requires --release")
    if args.command == "set" and not is_date(args.date):
        parser.error(f"'{args.date}' is not a date like 2026-12-31")
    return args


def main():
    args = parse_arguments()
    files = read_files()
    if args.command == "check":
        errors = check(files, args.release, args.pypi)
        if errors:
            raise ReleaseError("\n".join(errors))
        print("ready for the release" if args.release else "the versions match")
        return

    result = set_version(files, args.version, args.date, args.pypi)
    print_diff(files, result)
    if args.dry_run:
        return
    for name, text in result.items():
        if text != files[name]:
            (ROOT / name).write_bytes(text.encode())
    print(
        f"\nThe files are set to {args.version}. Next steps:\n"
        "  1. review and commit the changes, wait for the CI\n"
        "  2. open a pull request to pymem-release, which builds the wheels\n"
        "  3. merge it, which uploads g2opy to PyPI\n"
        f"  4. tag the release as v{args.version} and push the tag\n"
        "An existing build directory keeps the old version of the libraries, as\n"
        "G2O_LIB_VERSION and G2O_LIB_SOVERSION are cached by CMake."
    )


if __name__ == "__main__":
    try:
        main()
    except ReleaseError as error:
        sys.exit(
            "".join(f"error: {line}\n" for line in str(error).splitlines()).rstrip()
        )
