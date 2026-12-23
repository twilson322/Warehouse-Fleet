"""Writes the warehouse page's data, its registry entry and README.md from the saved studies.

    python3 tools/export_web_data.py <site page folder> <site projects.json>

Run from the repository root after the studies and tests. It stops if a study no longer supports a
sentence in the templates.
"""

import json
import math
import re
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from page_export import load, require, rounded, write

BREAKDOWN_MINUTES = 15
OPENING = {"size": 12, "stackHeight": 5, "robots": 11, "ports": 6, "chargers": 4, "seed": 3}
STOP = {
    "start": 200,
    "pace": 3,
    "slow": 0.5,
    "mostTries": 80,
    "setup": {"size": 24, "robots": 36, "ports": 14, "chargers": 8, "seed": 5},
}


def study(name):
    return json.loads(Path(f"results/{name}.json").read_text())


def column(rows, key):
    return np.array([row[key] for row in rows], dtype=float)


def mean_by(rows, key, *values):
    """The distinct values of `key`, and for each of `values` its mean over the rows that share one."""
    steps = sorted({row[key] for row in rows})
    return [np.array(steps, dtype=float)] + [
        np.array([np.mean([row[value] for row in rows if row[key] == step]) for step in steps])
        for value in values
    ]


def engine_defaults():
    text = Path("engine/include/fleet/parameters.hpp").read_text()
    return {name: float(value) for name, value in re.findall(r"(\w+) = (\d[\d.]*)", text)}


def engine_constant(name):
    return re.search(
        f"constexpr \\w+ {name} = ([\\d.]+)", Path("engine/src/warehouse.cpp").read_text()
    ).group(1)


def first(row):
    return np.mean(row["dug"][:2])


def last(row):
    return np.mean(row["dug"][-2:])


def above(rows, key):
    return 100 * (np.mean([row[key] / row["bound"] for row in rows]) - 1)


def percent(values):
    return rounded(100 * np.asarray(values), 1)


def line(x, x_label, y_label, series, **more):
    return {
        "type": "line",
        "x": rounded(x, 2),
        "xLabel": x_label,
        "yLabel": y_label,
        "digits": 0,
        "xDigits": 0,
        "markers": True,
        "series": [{"name": name, "y": y} for name, y in series],
        **more,
    }


def rule(r):
    return [
        f"{r['lookahead']:g}",
        f"{100 * r['below']:.0f}% to {100 * r['until']:.0f}%",
        f"{r['pull']:.2f}",
    ]


def load_results():
    robot, robot_parameters = load("robot")
    stops, margins, ports, digging, waiting, breakdowns, conflicts, scaling, tuning, game = (
        study(name)
        for name in (
            "stops",
            "margins",
            "ports",
            "digging",
            "waiting",
            "breakdowns",
            "conflicts",
            "scaling",
            "tuning",
            "game",
        )
    )
    tight, roomy = stops
    tight_rate, roomy_rate = (
        np.mean([row["throughput"] for row in margins if row["room_to_stop"] == room])
        for room in (False, True)
    )
    margin_cost = 100 * (1 - roomy_rate / tight_rate)
    sizes, rate, waits, charge, drive, hoist, port = mean_by(
        scaling, "robots", "throughput", "wait", "charge", "drive", "hoist", "port"
    )
    sixty = int(np.where(sizes == 60)[0][0])
    bend = int(np.where(sizes == 80)[0][0])
    touching = sum(row["touching"] for row in scaling)
    port_counts = column(ports, "ports")
    port_rate = column(ports, "throughput")
    minutes, broken_rate = mean_by(breakdowns, "minutes", "throughput")
    broken_shifts = [row for row in breakdowns if row["breakdowns"]]
    per_hour = np.array([60 / m if m else 0 for m in minutes])
    order = per_hour.argsort()
    even, usual, steep = digging
    hours = len(even["dug"])
    counts = sorted({row["robots"] for row in conflicts})
    by_count = {n: [row for row in conflicts if row["robots"] == n] for n in counts}
    solved = {n: [row for row in rows if row["by_conflict"] > 0] for n, rows in by_count.items()}
    compared = [n for n in counts if len(solved[n]) >= 10]
    turn_loss = max(
        100 * (np.mean([row["in_turn"] / row["by_conflict"] for row in solved[n]]) - 1)
        for n in compared
    )
    hand = tuning["candidates"][0]
    best = tuning["candidates"][tuning["best"]]
    fresh_hand = np.array(tuning["fresh"][0::2])
    fresh_best = np.array(tuning["fresh"][1::2])
    return SimpleNamespace(
        robot=robot,
        robot_parameters=robot_parameters,
        waiting=waiting,
        breakdowns=breakdowns,
        conflicts=conflicts,
        scaling=scaling,
        tuning=tuning,
        game=game,
        tight=tight,
        roomy=roomy,
        tight_rate=tight_rate,
        roomy_rate=roomy_rate,
        margin_cost=margin_cost,
        sizes=sizes,
        rate=rate,
        waits=waits,
        charge=charge,
        drive=drive,
        hoist=hoist,
        port=port,
        sixty=sixty,
        bend=bend,
        touching=touching,
        port_counts=port_counts,
        port_rate=port_rate,
        minutes=minutes,
        broken_rate=broken_rate,
        broken_shifts=broken_shifts,
        per_hour=per_hour,
        order=order,
        even=even,
        usual=usual,
        steep=steep,
        hours=hours,
        counts=counts,
        by_count=by_count,
        solved=solved,
        compared=compared,
        turn_loss=turn_loss,
        hand=hand,
        best=best,
        fresh_hand=fresh_hand,
        fresh_best=fresh_best,
    )


def stops_table(results, numbers):
    return {
        "type": "table",
        "columns": ["", "Drive as close as possible", "Room to brake"],
        "rows": [
            ["Stops tried", str(results.tight["stops"]), str(results.roomy["stops"])],
            [
                "Stops with a crash",
                str(results.tight["with_collision"]),
                str(results.roomy["with_collision"]),
            ],
            ["Bins per hour", numbers["tightThroughput"], numbers["roomyThroughput"]],
        ],
    }


def digging_chart(results):
    return line(
        np.arange(1, results.hours + 1),
        "Hours into the shift",
        "Bins dug out per order",
        [
            ("All bins equally popular", rounded(results.even["dug"], 2)),
            ("Some bins more popular", rounded(results.usual["dug"], 2)),
            ("A few bins get most orders", rounded(results.steep["dug"], 2)),
        ],
        digits=1,
        xTicks=[1, 4, 8, 12],
        yRange=[0, 5],
        yTicks=[0, 1, 2, 3, 4, 5],
    )


def conflicts_table(results):
    return {
        "type": "table",
        "columns": [
            "Robots",
            "Solved by the search",
            "Extra driving, search",
            "Extra driving, my method",
        ],
        "rows": [
            [
                str(n),
                f"{len(results.solved[n])} of {len(results.by_count[n])}",
                f"{above(results.solved[n], 'by_conflict'):.1f}%",
                f"{above(results.solved[n], 'in_turn'):.1f}%",
            ]
            for n in results.compared
        ],
    }


def check_claims(results):
    knee = int(np.where(results.port_counts == 18)[0][0])
    loads = column(results.waiting, "orders")
    median = column(results.waiting, "median")
    calm = int(np.where(loads == 900)[0][0])
    full = len(loads) - 1
    require(
        results.touching == 0
        and results.roomy["with_collision"] == 0
        and (sum(row["touching"] for row in results.breakdowns) == 0),
        "robots touch in a study",
    )
    require(results.tight["with_collision"] > 10, "tight booking no longer causes collisions")
    require(
        results.rate[results.bend] / results.rate[results.bend - 1] > 1.08
        and results.rate[-1] / results.rate[results.bend] < 1.09
        and (results.waits[-1] > 2 * results.waits[results.sixty]),
        "the fleet no longer levels off near 80 robots",
    )
    require(
        (results.fresh_best > results.fresh_hand).all(), "the tuned rules lose on a fresh shift"
    )
    require(0 < results.margin_cost < 3, "room to stop costs more than the text says")
    require(
        all(row["in_turn"] > 0 for row in results.conflicts),
        "planning in turn failed on a problem",
    )
    require(
        1.7 < results.port_rate[1] / results.port_rate[0] < 2.1
        and results.port_rate[-1] / results.port_rate[knee] < 1.2,
        "the ports text no longer holds",
    )
    require(
        results.even["dug"][-1] > 0.93 * results.even["dug"][0]
        and last(results.usual) < 0.95 * first(results.usual),
        "the digging text no longer holds",
    )
    require(
        0.4
        < np.mean(results.steep["throughput"][1:]) / np.mean(results.usual["throughput"][1:])
        < 0.55,
        "popular bins no longer halve the throughput",
    )
    require(median[full] > 4 * median[calm], "the fleet is no longer full at the highest load")
    require(
        results.robot.largestError < 0.03 and results.robot.slowestLate <= 0,
        "the reduced model is off by over 3% or the detailed robot is late",
    )
    require(
        abs(results.robot.fastestGripped - results.robot_parameters.drive.acceleration_mps2)
        < 1e-06,
        "the fleet no longer uses the fastest setting that grips",
    )


def numbers_for_text(results):
    defaults = engine_defaults()
    peak = int(results.rate.argmax())
    small = 0
    breakdown_cost = 100 * (
        1
        - results.broken_rate[results.minutes == BREAKDOWN_MINUTES][0]
        / results.broken_rate[results.minutes == 0][0]
    )
    fresh_gain = 100 * (results.fresh_best.mean() / results.fresh_hand.mean() - 1)
    breakdown_count = sum(row["breakdowns"] for row in results.broken_shifts)
    standing_time = sum(row["standing"] for row in results.broken_shifts)
    return {
        "collisions": str(results.touching),
        "missions": f"{sum(row['missions'] for row in results.scaling):,}",
        "largestFleet": f"{results.sizes[-1]:g}",
        "peakThroughput": f"{results.rate[peak]:,.0f}",
        "peakRobots": f"{results.sizes[peak]:g}",
        "gridSize": f"{defaults['width']:g}",
        "ports": f"{defaults['ports']:g}",
        "kneeRobots": f"{results.sizes[results.bend]:g}",
        "kneeEach": f"{results.rate[results.bend] / results.sizes[results.bend]:.0f}",
        "smallFleet": f"{results.sizes[small]:g}",
        "smallEach": f"{results.rate[small] / results.sizes[small]:.0f}",
        "sixtyRobots": "60",
        "largeFleetWait": f"{100 * results.waits[-1]:.0f}",
        "sixtyWait": f"{100 * results.waits[results.sixty]:.0f}",
        "stops": str(results.roomy["stops"]),
        "tightHits": str(results.tight["with_collision"]),
        "marginCost": f"{results.margin_cost:.1f}",
        "tightThroughput": f"{results.tight_rate:,.0f}",
        "roomyThroughput": f"{results.roomy_rate:,.0f}",
        "stackHeight": f"{defaults['stack_height']:g}",
        "reaction": f"{defaults['reaction']:g}",
        "service": f"{defaults['service']:g}",
        "breakdownMinutes": str(BREAKDOWN_MINUTES),
        "breakdownCost": f"{breakdown_cost:.1f}",
        "repairMinutes": f"{defaults['repair_time'] / 60:g}",
        "standstill": f"{standing_time / breakdown_count:.1f}",
        "usualFirst": f"{first(results.usual):.1f}",
        "usualLast": f"{last(results.usual):.1f}",
        "digHours": str(results.hours),
        "perSize": str(len(results.by_count[results.counts[0]])),
        "turnLoss": f"{results.turn_loss:.0f}",
        "searchMany": str(len(results.solved[16])),
        "candidates": str(len(results.tuning["candidates"])),
        "freshShifts": str(len(results.fresh_best)),
        "freshGain": f"{fresh_gain:.1f}",
        "moveError": f"{math.ceil(1000 * results.robot.largestError) / 10:.1f}",
        "robotKg": f"{results.robot_parameters.robot.mass_kg:g}",
        "binKg": f"{results.robot_parameters.robot.binMass_kg:g}",
        "pitchCm": f"{100 * results.robot_parameters.grid.pitch_m:g}",
        "slipReference": f"{results.robot_parameters.robot.slipReferenceSpeed_mps:g}",
        "portChoices": {"3": "three"}[engine_constant("kOptions")],
        "target": f"{results.game['target']:,}",
        "robotPrice": f"{results.game['prices']['robots']:,}",
        "portPrice": f"{results.game['prices']['ports']:,}",
        "chargerPrice": f"{results.game['prices']['chargers']:,}",
        "countFrom": str(results.game["countFrom"]),
        "countTo": str(results.game["countTo"]),
    }


def main(site_folder, registry_path):
    results = load_results()
    check_claims(results)
    numbers = numbers_for_text(results)
    charts = {
        "stops": stops_table(results, numbers),
        "throughput": line(
            results.sizes,
            "Robots",
            "Bins per hour",
            [("Bins per hour", rounded(results.rate, 0))],
            xTicks=rounded(results.sizes, 0),
            yRange=[0, 3000],
            yTicks=[0, 500, 1000, 1500, 2000, 2500, 3000],
        ),
        "time": line(
            results.sizes,
            "Robots",
            "Share of the robots' time, %",
            [
                (
                    "Driving, lifting and picking",
                    percent(results.drive + results.hoist + results.port),
                ),
                ("Waiting", percent(results.waits)),
                ("Charging", percent(results.charge)),
            ],
            xTicks=rounded(results.sizes, 0),
            yRange=[0, 100],
            yTicks=[0, 25, 50, 75, 100],
        ),
        "ports": line(
            results.port_counts,
            "Ports",
            "Bins per hour",
            [("Bins per hour", rounded(results.port_rate, 0))],
            xTicks=rounded(results.port_counts, 0),
            yRange=[0, 2500],
            yTicks=[0, 500, 1000, 1500, 2000, 2500],
        ),
        "breakdowns": line(
            results.per_hour[results.order],
            "Breakdowns per hour",
            "Bins per hour",
            [("Bins per hour", rounded(results.broken_rate[results.order], 0))],
            xTicks=[0, 2, 4, 6, 8],
            yRange=[0, 1200],
            yTicks=[0, 300, 600, 900, 1200],
        ),
        "digging": digging_chart(results),
        "conflicts": conflicts_table(results),
        "tuning": {
            "type": "table",
            "columns": [
                "",
                "Orders compared",
                "Battery range",
                "Put back near a port",
                "Bins per hour, new days",
            ],
            "rows": [
                ["Set by hand", *rule(results.hand), f"{results.fresh_hand.mean():,.0f}"],
                ["Tuned", *rule(results.best), f"{results.fresh_best.mean():,.0f}"],
            ],
        },
    }
    check = {
        "robots": 30,
        "ports": 12,
        "chargers": 8,
        "size": 28,
        "throughput": round(float(results.broken_rate[results.minutes == 0][0]), 1),
    }
    write(
        "warehouse-fleet",
        site_folder,
        registry_path,
        numbers,
        charts,
        {"game": results.game, "opening": OPENING, "stop": STOP, "check": check},
    )


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
