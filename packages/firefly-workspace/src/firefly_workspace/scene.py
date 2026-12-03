"""场景标识 `rmuc<年份>` 的解析与资产布局。

配置、资产目录、碰撞文件与规划地图名由同一处推导，避免各应用各拼一套路径。
"""

from dataclasses import dataclass
from pathlib import Path
import re

_PATTERN = re.compile(r"[a-z]+\d{4}")


@dataclass(frozen=True)
class SceneId:
    """按赛季命名的场景。"""

    name: str

    @property
    def dir(self) -> Path:
        """`models/` 下的场景目录，相对仓库根。"""
        return Path("models") / self.name

    @property
    def collision(self) -> str:
        return f"{self.name}_collision.json"

    @property
    def map(self) -> str:
        """`apps/firefly/planner/maps/` 下的规划地图名。"""
        return f"{self.name}.ffmap"


def parse_scene(name: str) -> SceneId:
    """解析场景标识；格式不符视为配置错误。"""
    match = _PATTERN.fullmatch(name.strip())
    if match is None:
        raise ValueError(f"场景标识必须是 <赛季名><四位年份>，收到 {name!r}")
    return SceneId(match.group())
