"""P1.8: tools/apply_ecu_ref.py edits main.c and CMakeLists.txt only inside CubeMX-safe places, keeps line endings, and is idempotent."""
import pathlib
import tempfile

from tools import apply_ecu_ref as ap

MAIN_C = """#include "main.h"
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */
int main(void)
{
  /* USER CODE BEGIN 2 */
  HAL_FDCAN_Start(&hfdcan1);
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  while (1)
  {
    probe();
    HAL_Delay(1000);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}
"""
CMAKE = """# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)
"""


class _Repo:
    def __init__(self, main_c=MAIN_C, cmake=CMAKE, nl="\n"):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = pathlib.Path(self.tmp.name)
        self.main = self.root / "CM7" / "Core" / "Src" / "main.c"
        self.cmake = self.root / "CM7" / "CMakeLists.txt"
        self.main.parent.mkdir(parents=True)
        self.main.write_bytes(main_c.replace("\n", nl).encode())
        self.cmake.write_bytes(cmake.replace("\n", nl).encode())
        self._saved = (ap.ROOT, ap.MAIN_C, ap.CMAKE)
        ap.ROOT, ap.MAIN_C, ap.CMAKE = self.root, self.main, self.cmake

    def close(self):
        ap.ROOT, ap.MAIN_C, ap.CMAKE = self._saved
        self.tmp.cleanup()


def _with_repo(fn, **kw):
    r = _Repo(**kw)
    try:
        return fn(r)
    finally:
        r.close()


def test_apply_adds_the_controller_in_safe_places():
    def body(r):
        assert ap.main([]) == 0
        main, cmake = r.main.read_text(), r.cmake.read_text()
        assert '/* USER CODE BEGIN Includes */\n#include "ecu_ref.h"\n' in main
        assert "#ifdef ECU_REF_LOOP\n  ecu_ref_init();\n#endif\n  /* USER CODE END 2 */" in main
        assert ("  while (1)\n  {\n#ifdef ECU_REF_LOOP\n    ecu_ref_poll();\n#else\n    probe();\n    HAL_Delay(1000);\n#endif\n"
                "    /* USER CODE END WHILE */") in main
        assert "Core/Src/ecu_ref.c" in cmake and "Core/Src/ecu_ref_ctrl.c" in cmake
        assert 'option(ECU_REF_LOOP "Phase 1 reference controller instead of the CAN probe" ON)' in cmake
    _with_repo(body)


def test_a_second_run_changes_nothing():
    def body(r):
        ap.main([])
        before = (r.main.read_bytes(), r.cmake.read_bytes())
        assert ap.main([]) == 0
        assert (r.main.read_bytes(), r.cmake.read_bytes()) == before
    _with_repo(body)


def test_check_mode_changes_nothing():
    def body(r):
        before = (r.main.read_bytes(), r.cmake.read_bytes())
        assert ap.main(["--check"]) == 0
        assert (r.main.read_bytes(), r.cmake.read_bytes()) == before
    _with_repo(body)


def test_windows_line_endings_are_kept():
    def body(r):
        ap.main([])
        for path in (r.main, r.cmake):
            raw = path.read_bytes()
            assert raw.count(b"\r\n") > 0 and raw.count(b"\n") == raw.count(b"\r\n"), path.name
    _with_repo(body, nl="\r\n")


def test_unexpected_files_are_left_untouched():
    def body(r):
        before = (r.main.read_bytes(), r.cmake.read_bytes())
        assert ap.main([]) == 2
        assert (r.main.read_bytes(), r.cmake.read_bytes()) == before
    _with_repo(body, main_c=MAIN_C.replace("/* USER CODE BEGIN WHILE */", ""))     # a main.c without the CubeMX marker
    _with_repo(body, cmake=CMAKE.replace("# Add user sources here", ""))
