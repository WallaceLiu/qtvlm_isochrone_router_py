"""轻量调试跟踪：仅在 ``QTVLM_TRACE=1`` 时向 stderr 打印关键参数。

默认完全静默，不改变 stdout 的 JSON/GeoJSON/CSV 输出。支持的值：
``1``、``true``、``yes``、``on``（不区分大小写）。
"""

from __future__ import annotations

import os
import sys
from typing import Any


def trace_enabled() -> bool:
    """环境变量是否开启跟踪。"""
    return os.getenv("QTVLM_TRACE", "").strip().lower() in {"1", "true", "yes", "on"}


def _format(value: Any) -> str:
    """把参数值格式化为可读字符串（复杂对象截断）。"""
    if isinstance(value, (int, float, bool, str)) or value is None:
        return repr(value)
    if isinstance(value, (list, tuple, dict, set)):
        text = repr(value)
        return text if len(text) <= 160 else text[:157] + "..."
    return f"<{type(value).__name__}>"


def trace(name: str, **kwargs: Any) -> None:
    """打印一条带函数名和关键参数的跟踪行（默认关闭）。"""
    if not trace_enabled():
        return
    parts = [f"{key}={_format(value)}" for key, value in kwargs.items()]
    suffix = (" | " + ", ".join(parts)) if parts else ""
    print(f"[trace] {name}{suffix}", file=sys.stderr, flush=True)
