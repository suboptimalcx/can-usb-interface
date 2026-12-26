"""Shared pytest setup of the hardware tests (pytest loads this file by itself)."""

import pytest

from canlink import DeviceNotFound
from rig import Rig


def pytest_addoption(parser):
    parser.addoption("--build", choices=("Release", "Debug"), default="Release",
                     help="build type flashed on the boards, only stored in the results")


@pytest.fixture(scope="session")
def rig(request):
    """Both boards, opened once for all tests. Without them the hardware tests are skipped."""
    try:
        r = Rig.open(build=request.config.getoption("--build"))
    except DeviceNotFound as e:
        pytest.skip(f"hardware test: {e}")
    with r:
        yield r
