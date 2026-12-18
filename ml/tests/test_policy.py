"""Shape checks for policy.py."""
import pytest

torch = pytest.importorskip("torch")


def test_output_shape():
    # batch of 4 observations -> logits (4, 5)
    pytest.skip("TODO")
