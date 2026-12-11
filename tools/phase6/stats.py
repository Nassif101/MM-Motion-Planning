#!/usr/bin/env python3
"""Phase 6: the statistics of the tables (design 5.8), in the standard library only: the Wilson 95 % interval of a
proportion, the exact McNemar test of paired outcomes, Fisher's exact test of two unpaired proportions, a bootstrap
95 % interval of a median, and Holm's correction of a table's family of p-values."""
import math
import random
import statistics

Z95 = 1.959963984540054  # the standard normal's 97.5 % quantile


def wilson(k, n):
    """The Wilson 95 % interval of k successes in n runs."""
    if n <= 0 or not 0 <= k <= n:
        raise ValueError(f"{k} of {n}: no proportion")
    p, z2 = k / n, Z95 * Z95
    centre = (p + z2 / (2 * n)) / (1 + z2 / n)
    half = Z95 * math.sqrt(p * (1 - p) / n + z2 / (4 * n * n)) / (1 + z2 / n)
    return (0.0 if k == 0 else max(0.0, centre - half), 1.0 if k == n else min(1.0, centre + half))


def mcnemar_exact(b, c):
    """The exact McNemar test, two-sided: b and c are the discordant pairs (one side only reached, the other only).
    Under the null a discordant pair falls on either side with probability one half."""
    n = b + c
    if n == 0:
        return 1.0
    tail = sum(math.comb(n, i) for i in range(min(b, c) + 1)) / 2 ** n
    return min(1.0, 2.0 * tail)


def fisher_two_sided(k1, n1, k2, n2):
    """Fisher's exact test of k1 of n1 against k2 of n2, two-sided: the summed probability of every table with the
    same margins that is no more likely than the observed one."""
    for k, n in ((k1, n1), (k2, n2)):
        if n < 0 or not 0 <= k <= n:
            raise ValueError(f"{k} of {n}: no proportion")
    total, successes = n1 + n2, k1 + k2
    if total == 0:
        return 1.0
    denominator = math.comb(total, successes)

    def probability(a):
        return math.comb(n1, a) * math.comb(n2, successes - a) / denominator

    observed = probability(k1)
    p = sum(q for q in map(probability, range(max(0, successes - n2), min(n1, successes) + 1))
            if q <= observed * (1 + 1e-9))
    return min(1.0, p)


def paired_difference_ci(b, c, n):
    """The 95 % interval of the variant's share reached minus the base's over n pairs, from the discordant pairs (b: the
    base alone reached, c: the variant alone): Bonett and Price's adjusted Wald interval, which stays sound at small n
    and at no discordant pair."""
    if n <= 0 or b < 0 or c < 0 or b + c > n:
        raise ValueError(f"{b} and {c} discordant pairs of {n}: no pairs")
    pb, pc = (b + 1) / (n + 2), (c + 1) / (n + 2)
    difference = pc - pb
    half = Z95 * math.sqrt((pb + pc - difference * difference) / (n + 2))
    return (max(-1.0, difference - half), min(1.0, difference + half))


def difference_ci(k1, n1, k2, n2):
    """The 95 % interval of k2/n2 minus k1/n1, unpaired: Newcombe's interval from the two Wilson intervals."""
    (l1, u1), (l2, u2) = wilson(k1, n1), wilson(k2, n2)
    p1, p2 = k1 / n1, k2 / n2
    return (p2 - p1 - math.sqrt((p2 - l2) ** 2 + (u1 - p1) ** 2), p2 - p1 + math.sqrt((u2 - p2) ** 2 + (p1 - l1) ** 2))


def median_ci(values, seed=0, draws=10000):
    """The median and its bootstrap 95 % interval (the percentile method; `seed` makes it reproducible)."""
    values = list(values)
    if not values:
        raise ValueError("no values: no median")
    median = statistics.median(values)
    if len(values) == 1:
        return (median, median, median)
    rng = random.Random(seed)
    medians = sorted(statistics.median(rng.choices(values, k=len(values))) for _ in range(draws))
    return (median, medians[int(0.025 * (draws - 1))], medians[int(math.ceil(0.975 * (draws - 1)))])


def holm(p_values):
    """Holm's step-down correction, in the order given: monotone in the raw values and capped at one."""
    order = sorted(range(len(p_values)), key=p_values.__getitem__)
    adjusted, running = [0.0] * len(p_values), 0.0
    for rank, index in enumerate(order):
        running = max(running, min(1.0, (len(p_values) - rank) * p_values[index]))
        adjusted[index] = running
    return adjusted
