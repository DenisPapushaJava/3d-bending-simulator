#!/usr/bin/env python3
"""Check changed project C++ with the existing Linux build's compiler flags."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import json
import os
import re
from pathlib import Path
import shlex
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
SOURCE_DIRS = ("src", "tests", "tools")
GIT_PATHS = (*SOURCE_DIRS, "CMakeLists.txt", "CMakePresets.json", "cmake")
SOURCES = {".cpp", ".cc", ".cxx"}
HEADERS = {".h", ".hh", ".hpp", ".hxx", ".inl", ".ipp", ".tpp"}
SHADOW_WARNING = re.compile(r"^(.+?):\d+(?::\d+)?: warning: .* \[-Wshadow[^\]\s]*\]$",
                            re.MULTILINE)


def changed_paths(base):
    def git(*args):
        return subprocess.check_output(["git", *args], cwd=ROOT)

    revision = git("rev-parse", "--verify", "--end-of-options", base + "^{commit}").strip().decode()
    ancestor = git("merge-base", "HEAD", revision).strip().decode()
    tracked = git("diff", "--name-only", "-z", "--no-renames", ancestor, "--", *GIT_PATHS)
    untracked = git("ls-files", "-z", "--others", "--exclude-standard", "--", *GIT_PATHS)
    return {Path(os.fsdecode(path)) for path in (tracked + untracked).split(b"\0") if path}


@dataclass
class CompileUnit:
    source: Path
    directory: Path
    output: str
    command: list[str]


def compile_units(build_dir):
    database = build_dir / "compile_commands.json"
    if not database.is_file():
        raise ValueError(f"{database} is missing. Configure this build with CMake first.")

    units = []
    for entry in json.loads(database.read_text(encoding="utf-8")):
        directory = Path(entry["directory"])
        source = (directory / entry["file"]).resolve()
        if not source.is_relative_to(ROOT):
            continue
        source = source.relative_to(ROOT)
        if source.parts[0] not in SOURCE_DIRS or source.suffix not in SOURCES:
            continue
        command = entry.get("arguments") or shlex.split(entry["command"])
        output_index = command.index("-o")
        output = os.path.relpath(directory / command[output_index + 1], build_dir)
        del command[output_index:output_index + 2]
        command.remove("-c")
        units.append(CompileUnit(source, directory, output, command))
    if not units:
        raise ValueError(f"{database} has no compile commands for this project's C++ sources.")
    return units


def header_consumers(build_dir, headers):
    """Match transitive compiler dependencies for objects with a valid Ninja record."""
    targets = {str(ROOT / header) for header in headers}
    log = subprocess.check_output(["ninja", "-C", str(build_dir), "-t", "deps"], text=True)
    recorded, matched = set(), set()
    target = None
    for line in log.splitlines():
        if line.startswith("    "):
            if target is not None and os.path.normpath(os.path.join(build_dir, line[4:])) in targets:
                matched.add(target)
            continue
        name, separator, state = line.partition(": #deps ")
        target = os.path.normpath(name) if separator and state.endswith(" (VALID)") else None
        if target is not None:
            recorded.add(target)
    return recorded, matched


def check(unit):
    # CMake normally keeps Ninja's dependency flags out of compile_commands.json.
    # Discard them when supplied by local compiler flags too.
    command = []
    arguments = iter(unit.command)
    for argument in arguments:
        if argument in {"-MF", "-MT", "-MQ", "-MJ"}:
            next(arguments, None)
        elif argument not in {"-M", "-MM", "-MD", "-MMD", "-MP", "-MG", "-save-temps"} and not (
            argument.startswith(("-MF", "-MT", "-MQ", "-MJ", "-save-temps="))
        ):
            command.append(argument)
    result = subprocess.run(
        command + ["-fsyntax-only", "-Wshadow", "-Wno-error=shadow",
                   "-fdiagnostics-color=never", "-fdiagnostics-show-option"],
        cwd=unit.directory, env={**os.environ, "LC_ALL": "C"},
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
    )
    return result.returncode, result.stdout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", default="origin/main", help="base Git ref (default: origin/main)")
    parser.add_argument("--build-dir", type=Path, default=Path("build/dev"),
                        help="configured CMake/Ninja build directory (default: build/dev)")
    options = parser.parse_args()
    build_dir = (ROOT / options.build_dir).resolve()
    try:
        paths = changed_paths(options.base)
        project_paths = {path for path in paths if path.parts[0] in SOURCE_DIRS}
        sources = {path for path in project_paths if path.suffix in SOURCES and (ROOT / path).is_file()}
        headers = {path for path in project_paths if path.suffix in HEADERS}
        if not sources and not headers:
            print("No changed project C++ sources or headers.")
            return 0
        units = compile_units(build_dir)
        missing = sources - {unit.source for unit in units}
        if missing:
            for source in sorted(missing):
                print(f"No compile command for {source}", file=sys.stderr)
            raise ValueError("Update the CMake configuration and check that these sources belong to a target.")
        cmake_changed = any(path.parts[0] == "cmake" or path.name in {"CMakeLists.txt", "CMakePresets.json"}
                            for path in paths)
        if headers and cmake_changed:
            print("Build configuration and headers changed. Checking all project compile commands.", flush=True)
            selected = units
        else:
            recorded, consumers = header_consumers(build_dir, headers) if headers else (set(), set())
            fallback = {unit.output for unit in units if headers and unit.output not in recorded}
            selected = [unit for unit in units
                        if unit.source in sources or unit.output in consumers or unit.output in fallback]
            if fallback:
                print(f"Including {len(fallback)} units with missing or stale header dependencies.", flush=True)
        print(f"Checking {len(selected)} C++ compile commands with -Wshadow.", flush=True)
        failures = 0
        conflicts = set()
        with ThreadPoolExecutor(max_workers=4) as executor:
            for unit, (status, output) in zip(selected, executor.map(check, selected)):
                if output:
                    print(output, end="", file=sys.stderr)
                failures += status != 0
                for warning in SHADOW_WARNING.finditer(output):
                    path = (unit.directory / warning[1]).resolve()
                    if path.is_relative_to(ROOT) and path.relative_to(ROOT) in project_paths:
                        conflicts.add((path, warning[0]))
        print(f"C++ shadow check complete. {failures} compilation failures, "
              f"{len(conflicts)} shadow warnings in changed files.")
        return int(bool(failures or conflicts))
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        print(f"C++ shadow check: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
