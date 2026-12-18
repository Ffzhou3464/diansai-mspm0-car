"""Safe sequential Twiddle + physical curve diagnosis for line tracking."""
from __future__ import annotations

import math
from PySide6.QtCore import QObject, Property, Signal, Slot


class TrackAutotuner(QObject):
    """Collect per-run TRACK telemetry and recommend next Kp/Kd safely."""

    changed = Signal()

    def __init__(self) -> None:
        super().__init__()
        self._samples: list[tuple[float, float, int, float, int]] = []
        self._recording = False
        self._run_kp = 12.0
        self._run_kd = 1.0
        self._run_speed = 25.0

        self._best_cost: float | None = None
        self._best_kp = 12.0
        self._best_kd = 1.0

        self._stage = "kp"  # "kp" -> "kd"
        self._twiddle_phase = "init"  # "init" | "try_plus" | "try_minus"
        self._dp_kp = 2.0
        self._dp_kd = 0.25

        self._last_view = self._empty_view()

    def _empty_view(self) -> dict:
        return {
            "recording": False,
            "sampleCount": 0,
            "scoreText": "—",
            "bestScoreText": "—",
            "diagnosis": "等待一次完整循迹运行后生成诊断",
            "recommendedKp": 12.0,
            "recommendedKd": 1.0,
            "bestKp": 12.0,
            "bestKd": 1.0,
            "hasBest": False,
            "stage": "kp",
            "unsafe": False,
            "rmsPos": 0.0,
            "oscCount": 0,
            "meanBias": 0.0,
            "lostRatio": 0.0,
        }

    @Property("QVariantMap", notify=changed)
    def view(self) -> dict:
        return dict(self._last_view)

    @Slot()
    def reset(self) -> None:
        self._samples.clear()
        self._recording = False
        self._best_cost = None
        self._best_kp = 12.0
        self._best_kd = 1.0
        self._stage = "kp"
        self._twiddle_phase = "init"
        self._dp_kp = 2.0
        self._dp_kd = 0.25
        self._last_view = self._empty_view()
        self.changed.emit()

    @Slot(result="QVariantMap")
    def rollbackBest(self) -> dict:
        if self._best_cost is None:
            return {"ok": False, "kp": self._run_kp, "kd": self._run_kd}
        self._last_view["recommendedKp"] = round(self._best_kp, 2)
        self._last_view["recommendedKd"] = round(self._best_kd, 2)
        self._last_view["diagnosis"] = (
            f"已回退至历史最佳参数 Kp={self._best_kp:.2f}, Kd={self._best_kd:.2f}"
        )
        self.changed.emit()
        return {"ok": True, "kp": round(self._best_kp, 2), "kd": round(self._best_kd, 2)}

    def start_run(self, kp: float, kd: float, speed_cms: float) -> None:
        self._samples.clear()
        self._recording = True
        self._run_kp = float(kp)
        self._run_kd = float(kd)
        self._run_speed = float(speed_cms)
        self._last_view["recording"] = True
        self._last_view["sampleCount"] = 0
        self.changed.emit()

    def record_sample(
        self,
        pos: float,
        diff_rpm: float,
        lost_ms: int,
        gz_dps: float,
        active_count: int,
    ) -> None:
        if not self._recording:
            return
        self._samples.append(
            (float(pos), float(diff_rpm), int(lost_ms), float(gz_dps), int(active_count))
        )

    @Slot(int, int, result="QVariantMap")
    def finish_run(self, motion_state: int = 2, motion_reason: int = 0) -> dict:
        self._recording = False
        n = len(self._samples)
        if n == 0:
            self._last_view = {
                **self._empty_view(),
                "diagnosis": "未采集到循迹样本，保持当前参数",
                "recommendedKp": round(self._run_kp, 2),
                "recommendedKd": round(self._run_kd, 2),
                "bestKp": round(self._best_kp, 2),
                "bestKd": round(self._best_kd, 2),
                "hasBest": self._best_cost is not None,
                "bestScoreText": f"{self._best_cost:.3f}" if self._best_cost is not None else "—",
            }
            self.changed.emit()
            return dict(self._last_view)

        valid_positions = [s[0] for s in self._samples if s[4] > 0]
        lost_frames = sum(1 for s in self._samples if s[4] == 0 or s[2] > 0)
        lost_ratio = lost_frames / n

        if valid_positions:
            rms_pos = math.sqrt(sum(p * p for p in valid_positions) / len(valid_positions))
            mean_bias = sum(valid_positions) / len(valid_positions)
        else:
            rms_pos = 3.5
            mean_bias = 0.0

        osc_count = 0
        prev_valid: float | None = None
        for pos, _diff, _lost, _gz, active in self._samples:
            if active == 0:
                prev_valid = None
                continue
            if prev_valid is not None and pos * prev_valid < 0.0 and abs(pos) >= 0.4 and abs(prev_valid) >= 0.4:
                osc_count += 1
            prev_valid = pos

        unsafe = (motion_reason == 7) or (motion_state == 3 and motion_reason in (7, 8)) or (lost_ratio > 0.25)
        cost = (rms_pos * rms_pos) + 0.18 * osc_count + 0.60 * (mean_bias * mean_bias) + 8.0 * lost_ratio

        rec_kp = self._run_kp
        rec_kd = self._run_kd

        if unsafe:
            if self._best_cost is not None:
                rec_kp = self._best_kp
                rec_kd = self._best_kd
                diagnosis = (
                    f"丢线超时或丢失率过高 ({lost_ratio * 100:.0f}%)，建议回退至历史最佳 "
                    f"Kp={rec_kp:.2f}, Kd={rec_kd:.2f}"
                )
            else:
                rec_kp = max(1.0, self._run_kp * 0.90)
                rec_kd = self._run_kd
                diagnosis = (
                    f"丢线风险较高 ({lost_ratio * 100:.0f}%)，建议适度降速或微调 Kp={rec_kp:.2f}"
                )
        else:
            rec_kp, rec_kd = self._twiddle_step(cost)
            if osc_count >= 4:
                diagnosis = (
                    f"贴线画龙振荡（过零 {osc_count} 次），建议提高阻尼 Kd={rec_kd:.2f} / Kp={rec_kp:.2f}"
                )
            elif abs(mean_bias) >= 1.0 and osc_count <= 2:
                diagnosis = (
                    f"弧线单侧外飘（均偏 {mean_bias:+.2f}），建议提升跟随 Kp={rec_kp:.2f} 并开启自适应 PID"
                )
            elif rms_pos <= 0.65 and osc_count <= 2 and lost_ratio <= 0.05:
                diagnosis = (
                    f"已收敛贴线稳定（RMS {rms_pos:.2f}），当前参数表现良好，可尝试小幅提速"
                )
            else:
                diagnosis = f"微调迭代中（代价 {cost:.2f}），建议下一趟使用 Kp={rec_kp:.2f}, Kd={rec_kd:.2f}"

        rec_kp = min(50.0, max(1.0, round(rec_kp, 2)))
        rec_kd = min(20.0, max(0.0, round(rec_kd, 2)))

        self._last_view = {
            "recording": False,
            "sampleCount": n,
            "scoreText": f"{cost:.3f}",
            "bestScoreText": f"{self._best_cost:.3f}" if self._best_cost is not None else "—",
            "diagnosis": diagnosis,
            "recommendedKp": rec_kp,
            "recommendedKd": rec_kd,
            "bestKp": round(self._best_kp, 2),
            "bestKd": round(self._best_kd, 2),
            "hasBest": self._best_cost is not None,
            "stage": self._stage,
            "unsafe": unsafe,
            "rmsPos": round(rms_pos, 3),
            "oscCount": osc_count,
            "meanBias": round(mean_bias, 3),
            "lostRatio": round(lost_ratio, 3),
        }
        self.changed.emit()
        return dict(self._last_view)

    def _twiddle_step(self, cost: float) -> tuple[float, float]:
        if self._best_cost is None:
            self._best_cost = cost
            self._best_kp = self._run_kp
            self._best_kd = self._run_kd
            self._twiddle_phase = "try_plus"
            if self._stage == "kp":
                return self._best_kp + self._dp_kp, self._best_kd
            return self._best_kp, self._best_kd + self._dp_kd

        improved = cost < self._best_cost
        if improved:
            self._best_cost = cost
            self._best_kp = self._run_kp
            self._best_kd = self._run_kd
            if self._stage == "kp":
                self._dp_kp *= 1.1
                self._twiddle_phase = "try_plus"
                return self._best_kp + self._dp_kp, self._best_kd
            self._dp_kd *= 1.1
            self._twiddle_phase = "try_plus"
            return self._best_kp, self._best_kd + self._dp_kd

        if self._stage == "kp":
            if self._twiddle_phase == "try_plus":
                self._twiddle_phase = "try_minus"
                return max(1.0, self._best_kp - self._dp_kp), self._best_kd
            self._dp_kp *= 0.7
            if self._dp_kp <= max(0.3, 0.06 * self._best_kp):
                self._stage = "kd"
                self._twiddle_phase = "try_plus"
                return self._best_kp, self._best_kd + self._dp_kd
            self._twiddle_phase = "try_plus"
            return self._best_kp + self._dp_kp, self._best_kd

        # stage == "kd"
        if self._twiddle_phase == "try_plus":
            self._twiddle_phase = "try_minus"
            return self._best_kp, max(0.0, self._best_kd - self._dp_kd)
        self._dp_kd *= 0.7
        self._twiddle_phase = "try_plus"
        return self._best_kp, self._best_kd + self._dp_kd

    def start_synthetic(self, kp: float, kd: float, speed_cms: float = 25.0) -> None:
        self.start_run(kp, kd, speed_cms)
