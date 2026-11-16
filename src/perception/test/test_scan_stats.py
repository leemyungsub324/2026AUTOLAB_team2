"""스캔 통계 테스트."""
import numpy as np
import pytest

from perception.core.scan_stats import sector_stats, valid_span_deg

ANGLES = np.radians(np.arange(-150.0, 150.0, 1.0))


def scans(count=20, distance=2.0):
    return np.full((count, ANGLES.size), distance)


def test_full_scan_spans_the_whole_field_of_view():
    assert valid_span_deg(scans(), ANGLES) == pytest.approx((-150.0, 149.0))


def test_truncated_scan_shows_up_as_a_shorter_span():
    ranges = scans()
    ranges[:, ANGLES > np.radians(91.0)] = np.nan   # 드라이버가 스캔 끝을 잘라 낸 경우
    assert valid_span_deg(ranges, ANGLES)[1] == pytest.approx(91.0)


def test_dead_scan_has_no_span():
    assert np.all(np.isnan(valid_span_deg(np.full((3, ANGLES.size), np.nan), ANGLES)))


def test_sectors_cover_the_field_of_view():
    rows = sector_stats(scans(), ANGLES, 30.0)
    assert [row['start_deg'] for row in rows] == list(np.arange(-150.0, 150.0, 30.0))
    assert all(row['valid_ratio'] == 1.0 and row['median_m'] == 2.0 for row in rows)


def test_dropouts_lower_the_valid_ratio_of_their_sector_only():
    ranges = scans()
    ranges[::2, (ANGLES >= 0.0) & (ANGLES < np.radians(30.0))] = np.nan
    rows = {row['start_deg']: row for row in sector_stats(ranges, ANGLES, 30.0)}
    assert rows[0.0]['valid_ratio'] == pytest.approx(0.5)
    assert rows[30.0]['valid_ratio'] == 1.0


def test_noise_is_the_spread_over_time():
    rng = np.random.default_rng(0)
    ranges = scans(count=400) + rng.normal(0.0, 0.03, (400, ANGLES.size))
    rows = sector_stats(ranges, ANGLES, 60.0)
    assert all(row['noise_m'] == pytest.approx(0.03, abs=0.005) for row in rows)


def test_empty_sector_reports_nan():
    ranges = scans()
    ranges[:, ANGLES < np.radians(-120.0)] = np.nan
    first = sector_stats(ranges, ANGLES, 30.0)[0]
    assert first['valid_ratio'] == 0.0 and np.isnan(first['median_m']) and np.isnan(first['noise_m'])
