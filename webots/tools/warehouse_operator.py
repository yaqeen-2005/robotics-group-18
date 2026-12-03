"""Send operator commands to the current Webots warehouse session."""
import argparse
import cmd
import json
from pathlib import Path
import shlex
import time
from uuid import uuid4


def submit(session, tokens, timeout=4.):
    inbox = session / "commands"
    if not (session / "operator.json").is_file() or not inbox.is_dir():
        raise ValueError("This is not a Webots operator session.")
    if tokens == ["status"]:
        state = json.loads((session / "operator.json").read_text(encoding="utf-8"))
        stations = ", ".join(sorted(state["stations"])) or "none"
        return {"ok": True, "message": f"{state['mode']}: {state['message']} Stations: {stations}."}
    request = inbox / f"{time.time_ns()}-{uuid4().hex}.json"
    temporary = request.with_suffix(".tmp")
    temporary.write_text(json.dumps({"tokens": tokens}), encoding="utf-8")
    temporary.replace(request)
    response = request.with_suffix(".result")
    until = time.monotonic()+timeout
    while time.monotonic() < until:
        if response.exists():
            result = json.loads(response.read_text(encoding="utf-8"))
            response.unlink()
            return result
        time.sleep(.08)
    return {"ok": True, "message": "Queued. Resume Webots if paused, then use status to check."}


class Console(cmd.Cmd):
    intro = "Webots operator. Try status, map, explore X Y, find P01 X Y, or A to A."
    prompt = "warehouse> "

    def __init__(self, session):
        super().__init__()
        self.session = session

    def onecmd(self, line):
        if line.strip() in {"quit", "exit", "EOF"}:
            return True
        if line.strip():
            try:
                result = submit(self.session, shlex.split(line))
                print(result["message"])
            except (OSError, ValueError) as exc:
                print(exc)
        return False


def main():
    arg = argparse.ArgumentParser(description=__doc__)
    arg.add_argument("--session", type=Path, required=True)
    arg.add_argument("command", nargs=argparse.REMAINDER)
    args = arg.parse_args()
    if not args.command or args.command == ["shell"]:
        Console(args.session).cmdloop()
        return 0
    try:
        result = submit(args.session,args.command)
    except (OSError, ValueError) as exc:
        arg.error(str(exc))
    print(result["message"])
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
