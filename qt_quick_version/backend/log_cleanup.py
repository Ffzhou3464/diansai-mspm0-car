"""限定在电赛检测的日志目录内清理串口日志。"""
from __future__ import annotations

from pathlib import Path


def collect_logs(directories: tuple[Path, ...]) -> tuple[list[Path], list[str]]:
    files: list[Path] = []
    errors: list[str] = []
    for directory in directories:
        try:
            if directory.resolve(strict=True) != directory:
                errors.append(f"{directory.name}：日志目录指向其他位置")
                continue
            for path in directory.iterdir():
                name = path.name.lower()
                diagnostic = name.startswith("direct_latency_") and name.endswith(".json")
                if (name.endswith((".jsonl", ".rx.bin")) or diagnostic) and not path.is_symlink() and path.is_file():
                    files.append(path)
        except FileNotFoundError:
            continue
        except OSError as exc:
            errors.append(f"{directory.name}：{exc.strerror or str(exc)}")
    return files, errors


def delete_logs(files: list[Path], errors: list[str]) -> str:
    deleted = 0
    for path in files:
        try:
            if path.parent.resolve(strict=True) != path.parent:
                errors.append(f"{path.name}：日志目录指向其他位置")
                continue
            path.unlink()
            deleted += 1
        except FileNotFoundError:
            continue
        except OSError as exc:
            errors.append(f"{path.name}：{exc.strerror or str(exc)}")
    if errors:
        return f"清理未完成 · 已删除 {deleted} 个文件，{len(errors)} 项失败。{errors[0]}"
    return f"已清理 {deleted} 个日志文件" if deleted else "暂无可清理的日志"
