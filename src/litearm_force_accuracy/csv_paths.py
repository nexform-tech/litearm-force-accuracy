"""CSV 输出路径分配 —— 每次测试新建唯一文件, 绝不覆盖旧数据。

背景: 旧版 GUI 只在启动时生成一次 CSV 路径, 之后每次测试复用同一条路径,
后一次会覆盖前一次的逐帧数据和同名 JSON; 历史记录里的 csv 列也就全部指向
同一个文件。这里用"时间戳 + 已占用集合"保证每次测试拿到新路径。
"""
from __future__ import annotations

import os
from datetime import datetime


def new_csv_path(directory: str, now: datetime | None = None) -> str:
    """按时间生成默认 CSV 路径 (同一秒内可能重名, 由 claim_path 处理)。"""
    stamp = (now or datetime.now()).strftime("%Y%m%d_%H%M%S")
    return os.path.join(directory, f"ee_force_{stamp}.csv")


def claim_path(path: str, reserved: set[str]) -> str:
    """占用一个尚未使用的路径并登记到 reserved。

    已存在文件或已被本次会话分配过的路径都会追加 `_2`/`_3`…,
    因此不会静默覆盖旧测试, 也覆盖"同一秒内连续开始两次测试、
    第一次文件还没落盘"的竞态。
    """
    def free(candidate: str) -> bool:
        return not os.path.exists(candidate) and candidate not in reserved

    if free(path):
        reserved.add(path)
        return path

    base, ext = os.path.splitext(path)
    k = 2
    while not free(f"{base}_{k}{ext}"):
        k += 1
    new_path = f"{base}_{k}{ext}"
    reserved.add(new_path)
    return new_path
