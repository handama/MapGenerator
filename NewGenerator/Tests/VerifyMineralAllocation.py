"""Audit published symmetrical mineral grants on compact and divided plots.

Pass one or more directories containing map.yrm and stages/. Temperate
regressions for the 200x200 eight-player batch are 15885755, 2108926681,
1490905315 (scarce exterior parcels) and 243889055 (split opening).
Use --controls with the published 1897635503 and 1964772441 directories
to check that their productive gold and full exterior grants survive.
"""
import argparse
from collections import Counter
from fractions import Fraction
from pathlib import Path

from SymmetricEconomy import check_economy, owners
from VerifyDryCliffs import require
from VerifyFinishing import rows, verify_home_offers, verify_pipeline


def verify(case, controls):
    d = case / "stages"
    budget, = rows(d, "mineral-budget")
    b = {key: int(val) for key, val in budget.items()}
    require(0 < b["home"] <= b["home-target"] <= b["max"]
            and b["min"] <= b["home-target"]
            and (b["home"] >= b["min"] or b["plot-capacity"] < b["min"]),
            f"{case}: unspent opening grant {b}")
    require((3*b["home"]+4)//5 == b["wild-min"] <= b["wild"] <= b["wild-target"] <= 2*b["home"],
            f"{case}: invalid exterior grant {b}")

    # Match every cell, anchor, pillar and orbit against the published YRM.
    verify_pipeline(d)
    checked = check_economy(case)
    if controls:
        reference = controls / case.name / "stages"
        for name in ("mineral-budget", "mineral-mix"):
            require(rows(reference, name) == rows(d, name),
                    f"{case}: changed {name} on a previously funded control")
    prices, rods, gold = Counter(), Counter(), Counter()
    for cell in rows(d, "minerals"):
        field = cell["field"]
        if cell["kind"] == "pillar":
            rods[field] += 1
        else:
            rich = cell["kind"] == "gems"
            amount = int(cell["frame"])*(50 if rich else 25)
            prices[field] += amount
            if not rich:
                gold[field] += amount
    verify_home_offers(d, prices)
    require(4*(sum(prices.values())-sum(gold.values())) <= 7*sum(gold.values()),
            f"{case}: gems exceed the committed gold allowance")

    primary, home, wild, fields = {}, Counter(), Counter(), Counter()
    for claim in rows(d, "resource-rights"):
        number = claim["field"]
        players = owners(int(claim["players"]))
        for player in players:
            if claim["award"] == "home":
                home[player] += prices[number]
                if gold[number]:
                    primary.setdefault(player, prices[number])
            else:
                wild[player] += Fraction(prices[number], len(players))
                fields[player] += 1
                if gold[number]:
                    require(rods[number] and 5*prices[number] >= 2*primary.get(player, 0),
                            f"{case}: unproductive exterior gold field {number}")
    for a in range(checked["players"]):
        require((home[a], wild[a]) == (b["home"], b["wild"]) and 1 <= fields[a] <= 4,
                f"{case}: player {a} has {home[a]} home and {wild[a]} across {fields[a]} exterior fields")
    print(f"{case.name} home={b['home']} wild={b['wild']} minimum={b['wild-min']} players={checked['players']}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--controls", type=Path, help="Root of published control cases with matching names")
    parser.add_argument("case", type=Path, nargs="+")
    args = parser.parse_args()
    for case in args.case:
        verify(case, args.controls)
