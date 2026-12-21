#!/usr/bin/env python3
"""Hover thrust / current / discharge rate / flight time for dragon & orochi_hx (with / without battery).

inputs : data/mass.json (1_robot_mass.py), data/hover_thrust.json (2_hover_thrust_from_bag.py),
         data/current_fit.json (3_fit_current.py), Battery.yaml of each robot
output : markdown tables to stdout and data/tables.md

Model
  * hover thrust per link  T_link_i = m * g * ratio_i
      orochi_hx: ratio_i from the flight bag (1 rotor / link)
      dragon   : equal split, 2 motors (dual rotor) / link -> T_motor = T_link / 2
  * current per motor I = a(V) fz^2 + b(V) fz + c(V)   (coefficients linearly interpolated in V)
      dragon uses the vim4 motor test data (no v1_5 motor data available)
  * battery: 6S 1300 mAh x 8 in parallel (10.4 Ah), OCV(SoC) from flight_navigation.h table
      terminal V = OCV(SoC) - R * I,  dSoC/dt = -I / C,  start SoC = 100 % (25.2 V),
      stop when terminal V <= 21.2 V
      R cases: 0 / 0.01 ohm (pack) / Battery.yaml value per battery, 8 in parallel (R_yaml / 8)

usage: python3 4_flight_time.py
"""
import json
import os

import numpy as np
import yaml

from common import (DATA_DIR, G, BAT_CELL, BAT_NUM, PACK_CAPACITY_AH, BAT_MASS_TOTAL, V_START, V_END,
                    V_LIST, SOC_TABLE, CELL_OCV_TABLE, BATTERY_YAML)

DT = 0.5  # [s]


def load(name):
    with open(os.path.join(DATA_DIR, name)) as f:
        return json.load(f)


class Motor:
    def __init__(self, fit):
        self.v = np.array(sorted(float(k) for k in fit))
        self.coef = np.array([[fit[f"{v:.1f}"][k] for k in "abc"] for v in self.v])

    def current(self, fz, volt):
        volt = np.clip(volt, self.v[0], self.v[-1])
        a, b, c = (np.interp(volt, self.v, self.coef[:, i]) for i in range(3))
        return a * fz * fz + b * fz + c


class Battery:
    def __init__(self, yaml_path):
        info = yaml.safe_load(open(yaml_path))["bat_info"]
        self.r0 = float(info.get("bat_resistance", 0.0))
        self.rate = float(info.get("bat_resistance_voltage_rate", 0.0))
        self.hovering_current = float(info.get("hovering_current", 0.0))

    def r_yaml(self, volt):
        return self.rate * volt + self.r0


def ocv(soc):
    return BAT_CELL * np.interp(soc * 100, SOC_TABLE, CELL_OCV_TABLE)


class Condition:
    def __init__(self, label, robot, mass, ratio, motors_per_link, motor, battery):
        self.label, self.robot, self.mass = label, robot, mass
        self.ratio = np.array(ratio)
        self.n = motors_per_link
        self.motor, self.battery = motor, battery
        self.t_link = mass * G * self.ratio
        self.t_motor = self.t_link / self.n

    def link_current(self, volt):
        return self.n * self.motor.current(self.t_motor, volt)

    def total_current(self, volt):
        return float(self.link_current(volt).sum())

    def terminal_voltage(self, e, r_func):
        """Solve V = OCV - R(V) * I(V) for V in [V_END, OCV] by bisection.
        Returns None if the terminal voltage is already below V_END."""
        f = lambda v: e - r_func(v) * self.total_current(v) - v
        if f(V_END) <= 0:
            return None
        lo, hi = V_END, e
        for _ in range(50):
            mid = 0.5 * (lo + hi)
            if f(mid) > 0:
                lo = mid
            else:
                hi = mid
        return lo

    def flight(self, r_func):
        soc, t, i_log, drop_log = 1.0, 0.0, [], []
        while soc > 0:
            e = ocv(soc)
            v = self.terminal_voltage(e, r_func)
            if v is None:
                break
            i = self.total_current(v)
            soc -= i * DT / 3600.0 / PACK_CAPACITY_AH
            t += DT
            i_log.append(i)
            drop_log.append(e - v)
        if not i_log:
            # already below V_END at take-off: report the drop R*I evaluated at the start voltage
            return {"time": 0.0, "used": 0.0, "I": float("nan"),
                    "drop0": r_func(V_START) * self.total_current(V_START)}
        return {"time": t / 60.0, "used": 100 * (1 - soc), "I": float(np.mean(i_log)),
                "drop0": drop_log[0]}


def fmt_list(x, d=1):
    return " / ".join(f"{v:.{d}f}" for v in x)


def main():
    mass, hover, fits = load("mass.json"), load("hover_thrust.json"), load("current_fit.json")
    motor = {k: Motor(v) for k, v in fits.items()}
    bat = {k: Battery(v) for k, v in BATTERY_YAML.items()}
    eq = [0.25] * 4
    conds = [
        Condition("dragon 電池あり", "dragon", mass["dragon_bat"]["total"], eq, 2, motor["dragon"], bat["dragon"]),
        Condition("dragon 電池なし", "dragon", mass["dragon_no_bat"]["total"], eq, 2, motor["dragon"], bat["dragon"]),
        Condition("orochi_hx 電池あり", "orochi_hx", mass["orochi_hx"]["total"] + BAT_MASS_TOTAL, hover["ratio"], 1,
                  motor["orochi_hx"], bat["orochi_hx"]),
        Condition("orochi_hx 電池なし", "orochi_hx", mass["orochi_hx"]["total"], hover["ratio"], 1,
                  motor["orochi_hx"], bat["orochi_hx"]),
    ]

    lines = []
    p = lines.append

    # ---- main table (25.2 V) ----
    p(f"### 主表（{V_START} V 時点、飛行時間は {V_START} V → {V_END} V）\n")
    p("| 条件 | 総重量 [kg] | 推力 合計 [N] | 推力 リンク1/2/3/4 [N] | 推力 平均 [N/link] "
      "| 電流 合計 [A] | 電流 リンク1/2/3/4 [A] | 電流 平均 [A/link] | 放電レート [C] "
      "| 飛行時間 電圧降下なし [min] | 飛行時間 R=0.01Ω [min] | 飛行時間 R=yaml/8 [min] |")
    p("|---|---|---|---|---|---|---|---|---|---|---|---|")
    detail = []
    for c in conds:
        il = c.link_current(V_START)
        it = il.sum()
        res = [c.flight(lambda v: 0.0), c.flight(lambda v: 0.01),
               c.flight(lambda v, b=c.battery: b.r_yaml(v) / BAT_NUM)]
        res_pack = c.flight(lambda v, b=c.battery: b.r_yaml(v))
        detail.append((c, res, res_pack))
        p(f"| {c.label} | {c.mass:.3f} | {c.t_link.sum():.1f} | {fmt_list(c.t_link)} | {c.t_link.mean():.1f} "
          f"| {it:.1f} | {fmt_list(il)} | {il.mean():.1f} | {it / PACK_CAPACITY_AH:.1f} "
          f"| {res[0]['time']:.2f} | {res[1]['time']:.2f} | {res[2]['time']:.2f} |")

    # ---- flight time detail ----
    p(f"\n### 飛行時間の詳細（{V_START} V → {V_END} V、10.4 Ah）\n")
    p("| 条件 | 内部抵抗 | R [Ω] (25.2 V時) | 開始直後の電圧降下 [V] | 飛行時間 [min] | 使用容量 [%] | 平均電流 [A] | 平均放電レート [C] |")
    p("|---|---|---|---|---|---|---|---|")
    for c, res, res_pack in detail:
        names = ["電圧降下なし", "パック 0.01 Ω", "yaml値/8 (1個あたりyaml値, 8並列)", "(参考) yaml値をパック全体の値とした場合"]
        rs = [0.0, 0.01, c.battery.r_yaml(V_START) / BAT_NUM, c.battery.r_yaml(V_START)]
        for n, r, x in zip(names, rs, res + [res_pack]):
            ic = "-" if np.isnan(x["I"]) else f"{x['I']:.1f}"
            cc = "-" if np.isnan(x["I"]) else f"{x['I'] / PACK_CAPACITY_AH:.1f}"
            p(f"| {c.label} | {n} | {r:.4f} | {x['drop0']:.2f} | {x['time']:.2f} | {x['used']:.1f} | {ic} | {cc} |")

    # ---- reference: other voltages ----
    p("\n### 参考: 電圧ごとのホバリング電流（推力は電圧によらず主表と同じ）\n")
    p("| 条件 | 電圧 [V] | 電流 合計 [A] | 電流 リンク1/2/3/4 [A] | 電流 平均 [A/link] | 1モータあたり [A] | 放電レート [C] |")
    p("|---|---|---|---|---|---|---|")
    for c in conds:
        for v in V_LIST:
            il = c.link_current(v)
            p(f"| {c.label} | {v:.1f} | {il.sum():.1f} | {fmt_list(il)} | {il.mean():.1f} "
              f"| {fmt_list(il / c.n)} | {il.sum() / PACK_CAPACITY_AH:.1f} |")

    # ---- inputs summary ----
    p("\n### 使用した入力値\n")
    for k, b in bat.items():
        p(f"- {k} Battery.yaml: bat_resistance={b.r0}, bat_resistance_voltage_rate={b.rate}, "
          f"hovering_current={b.hovering_current}")
    p(f"- orochi_hx hover thrust ratio (bag {hover['bag']}): {fmt_list(hover['ratio'], 4)}")
    for name, f in fits.items():
        for v, x in f.items():
            p(f"- current fit {name} {v} V: I = {x['a']:.4f} fz^2 + {x['b']:.4f} fz + {x['c']:.4f}  "
              f"(runs {x['runs']}, fz_max {x['fz_max']:.1f} N, I_max {x['I_max']:.1f} A)")

    text = "\n".join(lines)
    print(text)
    with open(os.path.join(DATA_DIR, "tables.md"), "w") as f:
        f.write(text + "\n")


if __name__ == "__main__":
    main()
