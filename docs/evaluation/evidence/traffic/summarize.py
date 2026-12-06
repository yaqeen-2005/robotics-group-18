"""Print the paired traffic summary from the adjacent observer archive."""
import csv
import io
import json
import sys
from pathlib import Path
from zipfile import ZipFile


def summarize(archive, trial_path):
    run = trial_path.split("/")[0]
    seed, learning = map(int, run.split("-"))
    trial = json.loads(archive.read(trial_path))
    assert trial["seed"] == seed and trial["requested_deliveries"] == 2
    events = [json.loads(line) for line in archive.read(run + "/events.jsonl").splitlines()]
    states = [event for event in events if event["event"] == "mission"]
    wait = person = planner_wait = 0.0
    for current, following in zip(states, states[1:] + [{"time": trial["seconds"]}]):
        duration = following["time"] - current["time"]
        if current["state"].endswith(" / Waiting for clearance"):
            planner_wait += duration
        if "Waiting for local clearance:" in current["state"]:
            wait += duration
            if "Camera-confirmed person" in current["state"]:
                person += duration
    crossings = [c for c in trial["crossings"] if c["order"] and c["northbound"]]
    improved = ""
    if learning:
        decisions = csv.DictReader(io.StringIO(archive.read(run + "/traffic_decisions.csv").decode()))
        improved = sum(row["mode"] == "adaptive" and row["paths_differ"] == "1"
                       and float(row["baseline_delay_s"]) > float(row["selected_delay_s"])
                       for row in decisions)
    return dict(seed=seed, learning=learning, receipts=trial["delivered"],
                passed=trial["passed"], end_reason=trial["reason"], elapsed_s=trial["seconds"],
                planner_wait_s=round(planner_wait, 3), local_wait_s=round(wait, 3), camera_wait_s=round(person, 3),
                loaded_crossings="|".join(c["order"] + "/" + c["opening"] for c in crossings),
                robot_contacts=trial["collisions"]["robot"], pallet_contacts=trial["collisions"]["pallet"],
                interventions=sum(trial["interventions"].values()), cheaper_delay_plans=improved)


if __name__ == "__main__":
    with ZipFile(Path(__file__).with_name("runs.zip")) as archive:
        rows = [summarize(archive, path) for path in sorted(archive.namelist()) if path.endswith("/trial.json")]
    writer = csv.DictWriter(sys.stdout, fieldnames=rows[0], lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
