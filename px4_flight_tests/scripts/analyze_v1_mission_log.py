#!/usr/bin/env python3
"""Post-flight and telemetry log analyzer for Autonomous Flight V1 and hover characterization."""

import argparse
import json
from pathlib import Path


def analyze_log(path: str | Path) -> dict:
    """Summarize V1 mission, SITL, or hover characterization JSON logs."""
    p = Path(path)
    data = json.loads(p.read_text())

    if "samples" in data and "summary" in data:
        return {
            "log_type": "hover_characterization",
            "file": p.name,
            "summary": data["summary"],
        }

    records = data.get("records", [])
    if not records and data.get("last_record"):
        records = [data["last_record"]]

    alts = [r["rel_altitude_m"] for r in records if r.get("rel_altitude_m") is not None]
    thrusts = [r["thrust_output"] for r in records if r.get("thrust_output") is not None]
    states = []
    for r in records:
        st = r.get("mission_state")
        if st and (not states or states[-1] != st):
            states.append(st)

    last = records[-1] if records else {}
    return {
        "log_type": "v1_mission",
        "file": p.name,
        "final_state": data.get("final_state", last.get("mission_state")),
        "states_visited": states,
        "record_count": data.get("record_count", len(records)),
        "max_rel_altitude_m": round(max(alts), 4) if alts else None,
        "min_rel_altitude_m": round(min(alts), 4) if alts else None,
        "hover_timer_s": data.get("hover_timer_s", last.get("hover_timer_s")),
        "min_thrust": round(min(thrusts), 4) if thrusts else None,
        "max_thrust": round(max(thrusts), 4) if thrusts else None,
        "final_landed_state": data.get("final_landed_state", last.get("landed_state")),
        "final_armed": data.get("final_armed"),
        "abort_reason": data.get("abort_reason", last.get("abort_reason")),
        "command_transmission_enabled": data.get("command_transmission_enabled", data.get("physical_command_transmission_enabled")),
    }


def main() -> int:
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("log_file", help="Path to V1 mission or hover characterization JSON log")
    args = parser.parse_args()
    print(json.dumps(analyze_log(args.log_file), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
