"""``python -m qtvlm_router`` 入口，等价于 ``qtvlm-route`` 命令。"""

from .cli import main

if __name__ == "__main__":
    raise SystemExit(main())
