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

import numpy as np

from page_export import load, require, rounded, write

BREAKDOWN_MINUTES = 15
OPENING = {"size": 12, "stackHeight": 5, "robots": 11, "ports": 6, "chargers": 4, "seed": 3}
STOP = {"start": 200, "pace": 3, "slow": 0.5, "mostTries": 80, "setup": {"size": 24, "robots": 36, "ports": 14, "chargers": 8, "seed": 5}}


def study(name):
    return json.loads(Path(f"results/{name}.json").read_text())


def column(rows, key):
    return np.array([row[key] for row in rows], dtype=float)


def mean_by(rows, key, *values):
    """The distinct values of `key`, and for each of `values` its mean over the rows that share one."""
    steps = sorted({row[key] for row in rows})
    return [np.array(steps, dtype=float)] + [np.array([np.mean([row[value] for row in rows if row[key] == step]) for step in steps]) for value in values]


def engine_defaults():
    text = Path("engine/include/fleet/parameters.hpp").read_text()
    return {name: float(value) for name, value in re.findall(r"(\w+) = (\d[\d.]*)", text)}


def engine_constant(name):
    return re.search(rf"constexpr \w+ {name} = ([\d.]+)", Path("engine/src/warehouse.cpp").read_text()).group(1)


def main(site_folder, registry_path):
    robot, robot_parameters = load("robot")
    defaults = engine_defaults()
    stops, margins, ports, digging, waiting, breakdowns, conflicts, scaling, tuning, game = (study(name) for name in (
        "stops", "margins", "ports", "digging", "waiting", "breakdowns", "conflicts", "scaling", "tuning", "game"))
    tight, roomy = stops
    tight_rate, roomy_rate = (np.mean([row["throughput"] for row in margins if row["room_to_stop"] == room]) for room in (False, True))
    margin_cost = 100 * (1 - roomy_rate / tight_rate)

    sizes, rate, waits, charge, drive, hoist, port = mean_by(scaling, "robots", "throughput", "wait", "charge", "drive", "hoist", "port")
    peak = int(rate.argmax())
    small, sixty, bend = 0, int(np.where(sizes == 60)[0][0]), int(np.where(sizes == 80)[0][0])
    touching = sum(row["touching"] for row in scaling)

    port_counts, port_rate = column(ports, "ports"), column(ports, "throughput")
    knee = int(np.where(port_counts == 18)[0][0])

    minutes, broken_rate = mean_by(breakdowns, "minutes", "throughput")
    broken_shifts = [row for row in breakdowns if row["breakdowns"]]
    breakdown_cost = 100 * (1 - broken_rate[minutes == BREAKDOWN_MINUTES][0] / broken_rate[minutes == 0][0])
    per_hour = np.array([60 / m if m else 0 for m in minutes])
    order = per_hour.argsort()

    even, usual, steep = digging
    hours = len(even["dug"])
    first, last = (lambda row: np.mean(row["dug"][:2])), (lambda row: np.mean(row["dug"][-2:]))

    loads, median, slow = column(waiting, "orders"), column(waiting, "median"), column(waiting, "slow")
    calm, full = int(np.where(loads == 900)[0][0]), len(loads) - 1

    counts = sorted({row["robots"] for row in conflicts})
    by_count = {n: [row for row in conflicts if row["robots"] == n] for n in counts}
    solved = {n: [row for row in rows if row["by_conflict"] > 0] for n, rows in by_count.items()}
    above = lambda rows, key: 100 * (np.mean([row[key] / row["bound"] for row in rows]) - 1)
    compared = [n for n in counts if len(solved[n]) >= 10]
    turn_loss = max(100 * (np.mean([row["in_turn"] / row["by_conflict"] for row in solved[n]]) - 1) for n in compared)

    hand, best = tuning["candidates"][0], tuning["candidates"][tuning["best"]]
    fresh_hand, fresh_best = np.array(tuning["fresh"][0::2]), np.array(tuning["fresh"][1::2])
    fresh_gain = 100 * (fresh_best.mean() / fresh_hand.mean() - 1)

    require(touching == 0 and roomy["with_collision"] == 0 and sum(row["touching"] for row in breakdowns) == 0, "robots touch in a study")
    require(tight["with_collision"] > 10, "tight booking no longer causes collisions")
    require(rate[bend] / rate[bend - 1] > 1.08 and rate[-1] / rate[bend] < 1.09 and waits[-1] > 2 * waits[sixty], "the fleet no longer levels off near 80 robots")
    require((fresh_best > fresh_hand).all(), "the tuned rules lose on a fresh shift")
    require(0 < margin_cost < 3, "room to stop costs more than the text says")
    require(all(row["in_turn"] > 0 for row in conflicts), "planning in turn failed on a problem")
    require(1.7 < port_rate[1] / port_rate[0] < 2.1 and port_rate[-1] / port_rate[knee] < 1.2, "the ports text no longer holds")
    require(even["dug"][-1] > 0.93 * even["dug"][0] and last(usual) < 0.95 * first(usual), "the digging text no longer holds")
    require(0.4 < np.mean(steep["throughput"][1:]) / np.mean(usual["throughput"][1:]) < 0.55, "popular bins no longer halve the throughput")
    require(median[full] > 4 * median[calm], "the fleet is no longer full at the highest load")
    require(robot.largestError < 0.03 and robot.slowestLate <= 0, "the reduced model is off by over 3% or the detailed robot is late")
    require(abs(robot.fastestGripped - robot_parameters.drive.acceleration_mps2) < 1e-6, "the fleet no longer uses the fastest setting that grips")

    accelerations = np.asarray(robot.accelerations)
    numbers = {
        "collisions": str(touching), "missions": f"{sum(row['missions'] for row in scaling):,}", "largestFleet": f"{sizes[-1]:g}",
        "peakThroughput": f"{rate[peak]:,.0f}", "peakRobots": f"{sizes[peak]:g}", "gridSize": f"{defaults['width']:g}", "ports": f"{defaults['ports']:g}",
        "kneeRobots": f"{sizes[bend]:g}", "kneeEach": f"{rate[bend] / sizes[bend]:.0f}", "lastRobots": f"{sizes[-1] - sizes[bend]:g}", "lastGain": f"{100 * (rate[-1] / rate[bend] - 1):.0f}", "portsBusy": f"{port[-1] * sizes[-1]:.0f}", "smallFleet": f"{sizes[small]:g}", "smallEach": f"{rate[small] / sizes[small]:.0f}",
        "sixtyRobots": "60", "largeFleetWait": f"{100 * waits[-1]:.0f}", "sixtyWait": f"{100 * waits[sixty]:.0f}", "sixtyCharge": f"{100 * charge[sixty]:.0f}",
        "stops": str(roomy["stops"]), "tightHits": str(tight["with_collision"]), "marginCost": f"{margin_cost:.1f}", "marginSeeds": str(len(margins) // 2), "tightThroughput": f"{tight_rate:,.0f}", "roomyThroughput": f"{roomy_rate:,.0f}",
        "baseRobots": f"{defaults['robots']:g}", "stackHeight": f"{defaults['stack_height']:g}", "reaction": f"{defaults['reaction']:g}", "service": f"{defaults['service']:g}", "chargeBelow": f"{100 * defaults['charge_below']:.0f}", "chargeUntil": f"{100 * defaults['charge_until']:.0f}",
        "fewPorts": f"{port_counts[0]:g}", "midPorts": f"{port_counts[1]:g}", "portKnee": f"{port_counts[knee]:g}", "manyPorts": f"{port_counts[-1]:g}", "fewThroughput": f"{port_rate[0]:,.0f}", "midThroughput": f"{port_rate[1]:,.0f}",
        "fewWait": f"{100 * ports[0]['wait']:.0f}", "lastPortGain": f"{100 * (port_rate[-1] / port_rate[knee] - 1):.0f}",
        "breakdownMinutes": str(BREAKDOWN_MINUTES), "breakdownCost": f"{breakdown_cost:.1f}", "repairMinutes": f"{defaults['repair_time'] / 60:g}", "breakdownShifts": str(len(broken_shifts)), "breakdownHours": "6",
        "breakdownCount": str(sum(row["breakdowns"] for row in broken_shifts)), "standstill": f"{sum(row['standing'] for row in broken_shifts) / sum(row['breakdowns'] for row in broken_shifts):.1f}",
        "evenDug": f"{np.mean(even['dug']):.1f}", "usualFirst": f"{first(usual):.1f}", "usualLast": f"{last(usual):.1f}", "digHours": str(hours), "steepLast": f"{last(steep):.1f}", "steepRate": f"{np.mean(steep['throughput'][1:]):.0f}", "usualRate": f"{np.mean(usual['throughput'][1:]):,.0f}",
        "smallRobots": "30", "calmLoad": f"{loads[calm]:g}", "calmMedian": f"{math.ceil(median[calm]):d}", "fullLoad": f"{loads[full]:,.0f}", "fullMedian": f"{median[full]:.0f}", "calmSlow": f"{math.floor(slow[0]):d}",
        "problemCount": str(len(conflicts)), "perSize": str(len(by_count[counts[0]])), "turnLoss": f"{turn_loss:.0f}", "searchLoss": f"{math.ceil(max(above(solved[n], 'by_conflict') for n in compared)):d}", "searchFew": str(len(solved[4])), "searchMany": str(len(solved[16])), "searchLimit": "3,000",
        "candidates": str(len(tuning["candidates"])), "freshShifts": str(len(fresh_best)), "freshGain": f"{fresh_gain:.1f}", "freshWins": str(int((fresh_best > fresh_hand).sum())),
        "handLookahead": f"{hand['lookahead']:g}", "bestLookahead": f"{best['lookahead']:g}", "bestUntil": f"{100 * best['until']:.0f}",
        "slipLimit": f"{robot.slipLimit:.2f}", "frictionLimit": f"{robot.noTransferLimit:.1f}", "fastestGripped": f"{robot.fastestGripped:.1f}", "firstSpin": f"{accelerations[accelerations > robot.fastestGripped + 1e-6][0]:.1f}", "moveError": f"{math.ceil(1000 * robot.largestError) / 10:.1f}",
        "wheelbaseCm": f"{100 * robot_parameters.robot.wheelbase_m:g}", "robotKg": f"{robot_parameters.robot.mass_kg:g}", "binKg": f"{robot_parameters.robot.binMass_kg:g}", "pitchCm": f"{100 * robot_parameters.grid.pitch_m:g}", "slipReference": f"{robot_parameters.robot.slipReferenceSpeed_mps:g}",
        "portChoices": {"3": "three"}[engine_constant("kOptions")], "quickEffort": engine_constant("kQuick").replace(",", ""), "setAside": engine_constant("kSetAside"),
        "target": f"{game['target']:,}", "robotPrice": f"{game['prices']['robots']:,}", "portPrice": f"{game['prices']['ports']:,}", "chargerPrice": f"{game['prices']['chargers']:,}", "countFrom": str(game["countFrom"]), "countTo": str(game["countTo"]),
    }

    percent = lambda values: rounded(100 * np.asarray(values), 1)
    shown = np.isfinite(robot.moveTime_s)
    line = lambda x, x_label, y_label, series, **more: {"type": "line", "x": rounded(x, 2), "xLabel": x_label, "yLabel": y_label, "digits": 0, "xDigits": 0, "markers": True,
                                                         "series": [{"name": name, "y": y} for name, y in series], **more}
    loaded = [0, len(robot_parameters.study.payloads_kg) - 1]
    rule = lambda r: [f"{r['lookahead']:g}", f"{100 * r['below']:.0f}% to {100 * r['until']:.0f}%", f"{r['pull']:.2f}"]
    charts = {
        "stops": {"type": "table", "columns": ["", "Planned times only", "Room to stop"], "rows": [
            ["Stops tried", str(tight["stops"]), str(roomy["stops"])], ["Stops with robots touching", str(tight["with_collision"]), str(roomy["with_collision"])],
            ["Bins per hour", numbers["tightThroughput"], numbers["roomyThroughput"]]]},
        "throughput": line(sizes, "Robots", "Bins per hour", [("Throughput", rounded(rate, 0))], xTicks=rounded(sizes, 0), yRange=[0, 3000], yTicks=[0, 500, 1000, 1500, 2000, 2500, 3000]),
        "time": line(sizes, "Robots", "Share of the robots' time, %", [("Driving, lifting and picking", percent(drive + hoist + port)), ("Waiting", percent(waits)), ("Charging", percent(charge))], xTicks=rounded(sizes, 0), yRange=[0, 100], yTicks=[0, 25, 50, 75, 100]),
        "ports": line(port_counts, "Ports", "Bins per hour", [("Throughput", rounded(port_rate, 0))], xTicks=rounded(port_counts, 0), yRange=[0, 2500], yTicks=[0, 500, 1000, 1500, 2000, 2500]),
        "breakdowns": line(per_hour[order], "Breakdowns per hour", "Bins per hour", [("Throughput", rounded(broken_rate[order], 0))], xTicks=[0, 2, 4, 6, 8], yRange=[0, 1200], yTicks=[0, 300, 600, 900, 1200]),
        "digging": line(np.arange(1, hours + 1), "Hours into the shift", "Bins dug out per order", [("Every bin equally popular", rounded(even["dug"], 2)), ("Some bins more popular", rounded(usual["dug"], 2)), ("A few bins get most orders", rounded(steep["dug"], 2))],
                        digits=1, xTicks=[1, 4, 8, 12], yRange=[0, 5], yTicks=[0, 1, 2, 3, 4, 5]),
        "waiting": line(loads, "Orders per hour", "Time from order to person, s", [("Median order", rounded(median, 0)), ("Slowest 5% take longer than this", rounded(slow, 0))], xTicks=[200, 500, 800, 1100]),
        "conflicts": {"type": "table", "columns": ["Robots", "Problems the search solved", "Search, above an empty grid", "In turn, above an empty grid"],
                      "rows": [[str(n), f"{len(solved[n])} of {len(by_count[n])}", f"{above(solved[n], 'by_conflict'):.1f}%", f"{above(solved[n], 'in_turn'):.1f}%"] for n in compared]},
        "tuning": {"type": "table", "columns": ["", "Orders compared", "Battery range", "Return pull", "Bins per hour, fresh shifts"],
                   "rows": [["Set by hand", *rule(hand), f"{fresh_hand.mean():,.0f}"], ["Tuned", *rule(best), f"{fresh_best.mean():,.0f}"]]},
        "slip": line(accelerations[shown], "Commanded acceleration, m/s²", "Time for a ten-cell move, s", [("Planned", rounded(robot.plannedTime_s[shown], 3)), ("Detailed robot", rounded(robot.moveTime_s[shown], 3))], digits=2, xDigits=1,
                     events=[{"x": round(float(robot.slipLimit), 2), "label": "Wheels let go"}]),
        "moves": {"type": "table", "columns": ["Cells", "Fleet model, s", "Empty, full battery, s", "Loaded, low battery, s"],
                  "rows": [[f"{c:g}", f"{robot.reduced_s[i]:.2f}", f"{robot.detailed_s[i, loaded[0], 1]:.2f}", f"{robot.detailed_s[i, loaded[1], 0]:.2f}"] for i, c in enumerate(robot.cells)]},
    }
    check = {"robots": 30, "ports": 12, "chargers": 8, "size": 28, "throughput": round(float(broken_rate[minutes == 0][0]), 1)}
    write("warehouse-fleet", site_folder, registry_path, numbers, charts, {"game": game, "opening": OPENING, "stop": STOP, "check": check})


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
