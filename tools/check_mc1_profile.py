#!/usr/bin/env python3
"""Diff the bundled `mc1` profile against MC1 firmware's own config table.

The profile claims to emulate a specific controller, so it goes stale every
time the firmware changes a default — and nothing in this repo can notice,
because the firmware lives elsewhere and is not a dependency.

⚠️ It HAS gone stale: the profile sat at fw 1.17.0 through firmware releases
1.18, 1.19 and 1.20, and `batt.divider_ratio` was wrong by 27 % (5.7 against
the firmware's 7.267, moved in FW 1.19.1 for the R15 rework). Nobody saw it
because the only check was an orcp-python integration test that SKIPS when
orcp-sim is not installed, which is the default environment.

Usage:
    tools/check_mc1_profile.py /path/to/MC1/App/Src/config.c

Reads the firmware's key table, the `config_fill_defaults` assignments and the
`DEFAULT_*` macros, resolves each dotted key to its default/min/max, and reports
anything the profile disagrees with. Exits non-zero on a mismatch so it can gate
a release.

📋 Three firmware defaults stay unresolved: `motor.max_rads` and
`batt.divider_ratio` are macros defined in other headers, and `kin.max_v` is an
expression (MAX_MOTOR_RADS x DEFAULT_WHEEL_RADIUS). They are reported rather
than guessed at, and must be checked by eye. Everything else, suffixed C
literals included, resolves automatically.
"""
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PROFILE = os.path.join(HERE, "..", "orcp_sim", "profiles", "mc1.json")


def firmware_table(config_c):
    src = open(config_c).read()

    defines = {m.group(1): m.group(2).strip().rstrip("f").strip()
               for m in re.finditer(r"^#define\s+(DEFAULT_\w+)\s+([^/\n]+)", src, re.M)}

    body = src[src.index("static void config_fill_defaults"):]
    body = body[:body.index("\n}\n")]
    field_default = {m.group(1): m.group(2) for m in
                     re.finditer(r"cfg\.(\w+)\s*=\s*(DEFAULT_\w+)\s*;", body)}

    key_field = {m.group(1): m.group(2) for m in re.finditer(
        r"case\s+(KEY_\w+)\s*:\s*return\s*(?:\(float\))?\s*cfg\.(\w+)\s*;", src)}

    def num(x):
        """Numeric value of a C literal, or None if it is not a plain one.

        Strips the `f` / `u` / `UL` suffixes a C constant may carry; anything
        else (an expression, or a macro from another header) stays unresolved
        rather than being guessed at."""
        if x is None:
            return None
        try:
            return float(str(x).strip().rstrip("fFuUlL"))
        except ValueError:
            return None

    out, unresolved = {}, []
    for m in re.finditer(
            r'\[(KEY_\w+)\]\s*=\s*\{\s*"([^"]+)"\s*,\s*([-\d.eF]+)f?\s*,\s*([-\d.eF]+)f?\s*\}', src):
        key, name, lo, hi = m.groups()
        field = key_field.get(key)
        macro = field_default.get(field) if field else None
        value = num(defines.get(macro)) if macro else None
        if value is None:
            unresolved.append((name, defines.get(macro, macro)))
        out[name] = {"default": value,
                     "min": num(lo.rstrip("f")), "max": num(hi.rstrip("f"))}
    return out, unresolved


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    fw, unresolved = firmware_table(sys.argv[1])
    prof = {r[0]: {"default": float(r[1]), "min": float(r[2]), "max": float(r[3])}
            for r in json.load(open(PROFILE))["config"]}

    print(f"firmware keys: {len(fw)}   profile keys: {len(prof)}")
    problems = 0

    for side, missing in (("profile", sorted(set(fw) - set(prof))),
                          ("firmware", sorted(set(prof) - set(fw)))):
        if missing:
            problems += len(missing)
            print(f"\nabsent from {side}: {', '.join(missing)}")

    for what in ("default", "min", "max"):
        bad = [(k, prof[k][what], fw[k][what]) for k in sorted(set(fw) & set(prof))
               if fw[k][what] is not None and abs(fw[k][what] - prof[k][what]) > 1e-9]
        if bad:
            problems += len(bad)
            print(f"\n{what} mismatches:")
            for k, p, f in bad:
                print(f"  {k:26s} profile={p:<12g} firmware={f:g}")

    if unresolved:
        print("\nnot a numeric macro — check these against the headers by hand:")
        for name, macro in sorted(unresolved):
            print(f"  {name:26s} {macro}")

    print("\nFAIL" if problems else "\nOK — profile matches the firmware table")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
