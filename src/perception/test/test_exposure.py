"""노출 제어 core 테스트. data/samples/ 에 카메라 영상이 아직 없어서 합성 영상으로 검사한다.

실차 bag 영상(`all` 프리셋)이 생기면 그 프레임을 data/samples/ 에 넣고 같은 검사를 더한다.
"""
import numpy as np
import pytest

from perception.core.exposure import ExposureParams, next_exposure, scene_brightness

PARAMS = ExposureParams(
    roi_rows=[0.5, 1.0], percentile=95.0, target_v=200.0, deadband=0.1, max_step=0.1,
    min_exposure_us=1000.0, max_exposure_us=8000.0)


def frame(value, height=100, width=60):
    """모든 화소의 B, G, R 이 value 인 영상."""
    return np.full((height, width, 3), value, dtype=np.uint8)


class TestSceneBrightness:

    def test_uniform_image_returns_its_value(self):
        assert scene_brightness(frame(120), PARAMS) == pytest.approx(120.0)

    def test_uses_max_channel_as_v(self):
        img = frame(0)
        img[..., 2] = 180  # R 만 밝다. HSV 의 V 는 B, G, R 중 최댓값이다
        assert scene_brightness(img, PARAMS) == pytest.approx(180.0)

    def test_only_looks_at_roi_rows(self):
        img = frame(30)
        img[:50] = 250  # 위쪽 절반(하늘, 벽)은 아주 밝지만 바닥 영역이 아니다
        assert scene_brightness(img, PARAMS) == pytest.approx(30.0)

    def test_bright_tape_in_dark_floor_is_seen_by_percentile(self):
        img = frame(70)
        img[60:70, 20:30] = 230  # 어두운 바닥 위의 밝은 테이프 (영역의 약 5 %보다 많다)
        img[60:75, 20:35] = 230
        assert scene_brightness(img, PARAMS) > 200.0

    def test_bad_roi_is_rejected(self):
        bad = ExposureParams(**{**PARAMS.__dict__, 'roi_rows': [0.8, 0.2]})
        with pytest.raises(ValueError):
            scene_brightness(frame(100), bad)


class TestNextExposure:

    def test_close_to_target_keeps_exposure(self):
        assert next_exposure(205.0, 5000.0, PARAMS) == 5000.0

    def test_too_bright_lowers_exposure_by_at_most_max_step(self):
        new = next_exposure(255.0, 5000.0, PARAMS)
        assert new == pytest.approx(5000.0 * (1.0 - PARAMS.max_step))

    def test_too_dark_raises_exposure_by_at_most_max_step(self):
        new = next_exposure(60.0, 5000.0, PARAMS)
        assert new == pytest.approx(5000.0 * (1.0 + PARAMS.max_step))

    def test_small_error_moves_proportionally(self):
        # deadband 를 좁히면 목표 200, 밝기 185 → 비율 1.081 (max_step 의 1.1 보다 작다)이라 그만큼만 바뀐다
        narrow = ExposureParams(**{**PARAMS.__dict__, 'deadband': 0.02})
        new = next_exposure(185.0, 5000.0, narrow)
        assert new == pytest.approx(5000.0 * 200.0 / 185.0)

    def test_inside_deadband_does_not_move(self):
        assert next_exposure(185.0, 5000.0, PARAMS) == 5000.0

    def test_black_image_raises_by_max_step(self):
        assert next_exposure(0.0, 5000.0, PARAMS) == pytest.approx(5500.0)

    def test_result_stays_inside_range(self):
        assert next_exposure(255.0, 1000.0, PARAMS) == 1000.0
        assert next_exposure(10.0, 8000.0, PARAMS) == 8000.0

    def test_start_value_outside_range_is_pulled_in(self):
        assert next_exposure(200.0, 20000.0, PARAMS) == 8000.0
        assert next_exposure(200.0, 10.0, PARAMS) == 1000.0

    def test_converges_to_target_without_overshoot(self):
        """밝기가 노출에 비례한다고 보고 반복하면 목표 근처에서 멈춘다 (deadband 안)."""
        exposure, gain = 2000.0, 0.05  # 밝기 = min(255, gain * 노출)
        history = []
        for _ in range(60):
            exposure = next_exposure(min(255.0, gain * exposure), exposure, PARAMS)
            history.append(exposure)
        assert abs(min(255.0, gain * exposure) / PARAMS.target_v - 1.0) <= PARAMS.deadband
        steps = np.abs(np.diff(history) / history[:-1])
        assert np.all(steps <= PARAMS.max_step + 1e-9)

    def test_saturated_scene_comes_down(self):
        exposure = 8000.0
        for _ in range(60):
            exposure = next_exposure(255.0, exposure, PARAMS)
        assert exposure == PARAMS.min_exposure_us
