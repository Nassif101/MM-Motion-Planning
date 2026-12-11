"""Phase 6 Task 5: the statistics of the tables (design 5.8)."""
import pytest

import stats


def test_wilson_18_of_20():
    low, high = stats.wilson(18, 20)
    assert (round(low, 3), round(high, 3)) == (0.699, 0.972)


def test_wilson_at_the_ends_and_without_runs():
    assert stats.wilson(0, 20)[0] == 0.0 and round(stats.wilson(0, 20)[1], 3) == 0.161
    assert stats.wilson(20, 20)[1] == 1.0 and round(stats.wilson(20, 20)[0], 3) == 0.839
    with pytest.raises(ValueError):
        stats.wilson(1, 0)
    with pytest.raises(ValueError):
        stats.wilson(3, 2)


def test_mcnemar_exact_known_values():
    assert stats.mcnemar_exact(0, 5) == pytest.approx(0.0625)
    assert round(stats.mcnemar_exact(1, 9), 4) == 0.0215
    assert stats.mcnemar_exact(9, 1) == stats.mcnemar_exact(1, 9)
    assert stats.mcnemar_exact(0, 0) == 1.0 and stats.mcnemar_exact(4, 4) == 1.0


def test_fisher_two_sided_known_values():
    assert round(stats.fisher_two_sided(3, 4, 1, 4), 4) == 0.4857  # the tea tasting
    assert stats.fisher_two_sided(1, 10, 11, 14) == pytest.approx(0.0027594561852200836)
    assert stats.fisher_two_sided(20, 20, 20, 20) == 1.0
    assert stats.fisher_two_sided(11, 14, 1, 10) == pytest.approx(stats.fisher_two_sided(1, 10, 11, 14))


def test_holm_is_monotone_and_capped_at_one():
    assert stats.holm([0.01, 0.04, 0.03]) == pytest.approx([0.03, 0.06, 0.06])
    assert stats.holm([0.5, 0.9]) == [1.0, 1.0]
    assert stats.holm([]) == [] and stats.holm([0.2]) == [0.2]
    raw = [0.001, 0.2, 0.012, 0.04, 0.04]
    adjusted = stats.holm(raw)
    order = sorted(range(len(raw)), key=raw.__getitem__)
    assert all(adjusted[a] <= adjusted[b] for a, b in zip(order, order[1:]))
    assert all(a >= p for a, p in zip(adjusted, raw)) and max(adjusted) <= 1.0


def test_median_ci_is_reproducible_with_a_seed():
    values = [31.2, 29.8, 35.0, 30.1, 33.3, 28.7, 30.9, 41.0, 29.9, 32.2]
    first = stats.median_ci(values, seed=3)
    assert first == stats.median_ci(values, seed=3)
    median, low, high = first
    assert median == pytest.approx(31.05) and low <= median <= high and low >= min(values) and high <= max(values)
    spread = [0.37 * i * i + 1.1 * i for i in range(15)]  # few draws of distinct values: the ends move with the draws
    assert len({stats.median_ci(spread, seed=3, draws=30) for _ in range(6)}) == 1
    assert len({stats.median_ci(spread, seed=s, draws=30) for s in range(6)}) > 1
    assert stats.median_ci([2.5]) == (2.5, 2.5, 2.5)
    with pytest.raises(ValueError):
        stats.median_ci([])


def test_the_interval_of_a_paired_difference():
    # Task 5 review M6 (design 5.8: intervals first): Bonett and Price's adjusted interval of the variant's share minus
    # the base's, from the discordant pairs (b: the base only, c: the variant only)
    low, high = stats.paired_difference_ci(8, 0, 20)
    assert (round(low, 4), round(high, 4)) == (-0.6009, -0.1264)
    low, high = stats.paired_difference_ci(0, 0, 20)
    assert (round(low, 4), round(high, 4)) == (-0.1260, 0.1260)
    assert stats.paired_difference_ci(0, 8, 20) == pytest.approx(tuple(-x for x in reversed(stats.paired_difference_ci(8, 0, 20))))
    with pytest.raises(ValueError):
        stats.paired_difference_ci(15, 10, 20)


def test_the_interval_of_an_unpaired_difference():
    # Newcombe's interval of the second share minus the first, from the two Wilson intervals
    low, high = stats.difference_ci(18, 20, 10, 20)
    assert (round(low, 4), round(high, 4)) == (-0.6133, -0.1159)
    low, high = stats.difference_ci(20, 20, 20, 20)
    assert low < 0.0 < high and round(high, 3) == 0.161
