"""M2 公式测试公共配置。"""

from pathlib import Path
import sys

import pytest


REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))


@pytest.fixture(scope="session")
def closed_loop_dir(tmp_path_factory):
    """在临时目录生成 T06 的两份大 CSV，对照入库清单检查字节摘要。"""
    from tools.pregme_reference.generate_closed_loop_vectors import write_closed_loop_vectors

    data_dir = tmp_path_factory.mktemp("closed_loop")
    _, _, manifest = write_closed_loop_vectors(data_dir)
    assert manifest.read_bytes() == (REPO_ROOT / "test/pregme/data" / manifest.name).read_bytes()
    return data_dir
