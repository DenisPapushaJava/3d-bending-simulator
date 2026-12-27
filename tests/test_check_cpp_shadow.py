import contextlib
import io
from pathlib import Path
import unittest
from unittest.mock import patch

from scripts import check_cpp_shadow as shadow


class CppShadowTests(unittest.TestCase):
    def checked_sources(self, changes, output="", expected_status=0):
        names = ["consumer.cpp", "unrelated.cpp", "not-built.cpp"]
        units = [shadow.CompileUnit(Path("src") / name, Path(), name + ".o", [])
                 for name in names]
        dependencies = ({"consumer.cpp.o", "unrelated.cpp.o"}, {"consumer.cpp.o"})
        with (
            patch("sys.argv", ["check_cpp_shadow.py"]),
            patch.object(shadow, "changed_paths", return_value={Path(path) for path in changes}),
            patch.object(shadow, "compile_units", return_value=units),
            patch.object(shadow, "header_consumers", return_value=dependencies),
            patch.object(shadow, "check", return_value=(0, output)) as check,
            contextlib.redirect_stdout(io.StringIO()),
            contextlib.redirect_stderr(io.StringIO()),
        ):
            self.assertEqual(shadow.main(), expected_status)
        return {call.args[0].source.name for call in check.call_args_list}

    def test_header_checks_known_consumers_and_units_without_dependencies(self):
        self.assertEqual(self.checked_sources(["src/changed.h"]), {"consumer.cpp", "not-built.cpp"})

    def test_cmake_change_can_introduce_a_consumer_missing_from_old_dependencies(self):
        for config in ("CMakeLists.txt", "src/CMakeLists.txt", "cmake/ProjectOptions.cmake",
                       "CMakePresets.json"):
            with self.subTest(config=config):
                self.assertEqual(self.checked_sources(["src/changed.h", config]),
                                 {"consumer.cpp", "unrelated.cpp", "not-built.cpp"})

    def test_shadow_warning_in_changed_header_fails_check(self):
        path = shadow.ROOT / "src/changed.h"
        self.checked_sources(["src/changed.h"],
                             f"{path}:8:21: warning: declaration hides a member [-Wshadow]\n",
                             expected_status=1)

    def test_shadow_warning_in_unmodified_consumer_is_informational(self):
        path = shadow.ROOT / "src/consumer.cpp"
        self.checked_sources(["src/changed.h"],
                             f"{path}:8: warning: declaration hides a member [-Wshadow]\n")
