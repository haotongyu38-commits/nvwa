"""让本包的测试在**两个位置**都能跑。

仓库根 ``pytest.ini`` 的 ``testpaths`` 含 ``tools``，所以从仓库根执行 pytest 时
会收集到本目录的用例；但那一刻包根目录不在 ``sys.path`` 上，
``import nvwa_sphere_calib`` 会失败。这个文件负责把它加进去。

这样就不需要为了一个包去改仓库级 ``pytest.ini``——那是全局约定，
不该被单个工具包牵动。
"""

import os
import sys

_PKG_ROOT = os.path.dirname(os.path.abspath(__file__))
if _PKG_ROOT not in sys.path:
    sys.path.insert(0, _PKG_ROOT)
