"""Public serving imports remain independent of ROS and the learning implementation."""

import subprocess
import sys
import textwrap
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


def test_public_serving_imports_with_ros_and_learning_blocked(tmp_path):
    script = textwrap.dedent("""\
        import importlib
        import importlib.abc
        import pkgutil
        import sys

        sys.path[:0] = sys.argv[1:]
        attempted = []

        class BlockPrivateImports(importlib.abc.MetaPathFinder):
            def find_spec(self, fullname, path=None, target=None):
                if fullname.split(".", 1)[0] in {"rclpy", "dual_arm_learning"}:
                    attempted.append(fullname)
                    raise AssertionError(f"private dependency imported: {fullname}")
                return None

        sys.meta_path.insert(0, BlockPrivateImports())
        import policy_serving

        for module in pkgutil.iter_modules(policy_serving.__path__, "policy_serving."):
            importlib.import_module(module.name)
        assert not attempted, attempted
        assert not any(name.split(".", 1)[0] in {"rclpy", "dual_arm_learning"}
                       for name in sys.modules)
        print("public serving imports passed")
    """)
    sources = [
        ROOT / "shared/common/python/policy_serving/src",
        ROOT / "shared/common/python/contracts/src",
        ROOT / "shared/common/python/run_logging/src",
    ]
    result = subprocess.run(
        [sys.executable, "-I", "-c", script, *(str(source) for source in sources)],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert result.stdout.strip() == "public serving imports passed"
