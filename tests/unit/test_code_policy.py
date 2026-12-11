import ast
import io
from pathlib import Path
import tokenize


def _iter_python_files(project_root: Path) -> list[Path]:
    files: list[Path] = []
    for folder in ("app", "src", "gui", "tests"):
        base = project_root / folder
        if base.is_dir():
            files.extend(sorted(base.rglob("*.py")))
    return files


def test_no_comments_in_python_files(project_root: Path) -> None:
    for py_file in _iter_python_files(project_root):
        source = py_file.read_text(encoding="utf-8")
        tokens = tokenize.generate_tokens(io.StringIO(source).readline)
        comments = [tok for tok in tokens if tok.type == tokenize.COMMENT]
        assert not comments, f"Found inline comment in {py_file}: {comments}"


def test_no_docstrings_in_python_files(project_root: Path) -> None:
    for py_file in _iter_python_files(project_root):
        source = py_file.read_text(encoding="utf-8")
        tree = ast.parse(source)
        for node in ast.walk(tree):
            if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
                if node.body:
                    first_stmt = node.body[0]
                    is_str_expr = (
                        isinstance(first_stmt, ast.Expr)
                        and isinstance(first_stmt.value, ast.Constant)
                        and isinstance(first_stmt.value.value, str)
                    )
                    assert not is_str_expr, f"Found docstring in {py_file}"


def test_no_comments_in_powershell_launcher(project_root: Path) -> None:
    ps_file = project_root / "run.ps1"
    assert ps_file.is_file()
    for line_no, line in enumerate(ps_file.read_text(encoding="utf-8").splitlines(), start=1):
        stripped = line.strip()
        assert not stripped.startswith("#"), f"Found comment in run.ps1 line {line_no}"


def test_no_comments_in_arduino_firmware(project_root: Path) -> None:
    ino_file = project_root / "firmware" / "arduino_controller" / "arduino_controller.ino"
    assert ino_file.is_file()
    source = ino_file.read_text(encoding="utf-8")
    assert "//" not in source, "Found '//' comment in arduino_controller.ino"
    assert "/*" not in source, "Found '/*' comment in arduino_controller.ino"
    assert "*/" not in source, "Found '*/' comment in arduino_controller.ino"


def test_no_comments_in_qss_stylesheet(project_root: Path) -> None:
    qss_file = project_root / "gui" / "styles" / "theme.qss"
    assert qss_file.is_file()
    source = qss_file.read_text(encoding="utf-8")
    assert "//" not in source, "Found '//' comment in theme.qss"
    assert "/*" not in source, "Found '/*' comment in theme.qss"
    assert "*/" not in source, "Found '*/' comment in theme.qss"


def test_required_documents_and_specs_exist(project_root: Path) -> None:
    required_paths = [
        project_root / "EEZYbotARM_Mk2_Cau_hinh.md",
        project_root / "Ke_hoach_phan_mem_dieu_khien_EEZYbotARM_Mk2.md",
        project_root / "docs" / "huong_dan_bo_sung_thong_so_va_file_con_thieu.txt",
        project_root / "docs" / "nhat_ky_fix_bug.txt",
        project_root / "docs" / "hardware.md",
        project_root / "docs" / "calibration.md",
        project_root / "docs" / "user_manual.md",
        project_root / "docs" / "architecture.md",
        project_root / "docs" / "code_explanations" / "phase1_foundation.txt",
        project_root / "docs" / "code_explanations" / "phase2_3_config_domain.txt",
        project_root / "docs" / "code_explanations" / "phase4_hardware_firmware.txt",
        project_root / "docs" / "code_explanations" / "phase5_6_kinematics_motion.txt",
        project_root / "docs" / "code_explanations" / "phase3_6_control_app.txt",
        project_root / "docs" / "code_explanations" / "phase7_gui_visualization.txt",
        project_root / "README.md",
        project_root / "PROJECT_STATUS.md",
        project_root / ".gitignore",
        project_root / "LICENSE",
        project_root / "pyproject.toml",
        project_root / "pytest.ini",
        project_root / "requirements.txt",
    ]
    for path in required_paths:
        assert path.is_file(), f"Missing required file: {path}"
