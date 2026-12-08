"""Step 0: proves pytest finds the package. Removed once real tests exist."""
import apex_supervisor


def test_package_imports():
    assert apex_supervisor.__version__ == "0.1.0"
