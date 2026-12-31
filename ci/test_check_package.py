"""Run the package environment checks on both runners before the build."""
import os
import subprocess
import sys
import unittest

from check_package import package_environment


class PackageEnvironmentTests(unittest.TestCase):
    def test_windows_case_and_clean_path(self):
        for key in ("SYSTEMROOT", "SystemRoot", "WINDIR"):
            with self.subTest(key=key):
                source = {key: r"D:\Windows", "Path": r"C:\SDK\bin", "QT_PLUGIN_PATH": "host",
                          "GDAL_DATA": "host", "PROJ_DATA": "host", "PROJ_LIB": "host",
                          "QT_QPA_PLATFORM_PLUGIN_PATH": "host"}
                env = package_environment(source, windows=True)
                self.assertEqual(env["SYSTEMROOT"], r"D:\Windows")
                self.assertEqual(env["PATH"], r"D:\Windows\System32;D:\Windows")
                self.assertNotIn("Path", env)
                self.assertNotIn("host", env.values())
                self.assertEqual(source["Path"], r"C:\SDK\bin")

    def test_no_system_directory(self):
        with self.assertRaisesRegex(RuntimeError, "SYSTEMROOT"):
            package_environment({"PATH": "sdk"}, windows=True)

    def test_unix_case_and_path(self):
        env = package_environment({"PATH": "/usr/bin", "Path": "untouched", "GDAL_DATA": "host"},
                                  windows=False)
        self.assertEqual(env, {"PATH": "/usr/bin", "Path": "untouched", "QT_QPA_PLATFORM": "offscreen"})

    def test_start_child_with_runner_environment(self):
        env = package_environment(os.environ, windows=os.name == "nt")
        code = "import os; print(os.environ['QT_QPA_PLATFORM'])"
        result = subprocess.check_output([sys.executable, "-c", code], env=env, timeout=30)
        self.assertEqual(result.strip(), b"offscreen")
