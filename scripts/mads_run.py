"""Run a `mads python` module as a standalone MADS v3 agent.

Why: with MADS v3.0.0 the installed `mads-python.exe` is still the v2.5 build
(no v3 release of python_agent yet), so `mads python -n X -m X` cannot talk to
a v3 broker. This launcher uses `mads_agent.py`, which ships with MADS and
loads the installed MadsCore library, so it always matches the MADS version.

The module is loaded UNCHANGED: it gets the same `mads` object that
`mads python` provides (mads.agent_type, mads.params, mads.state, mads.data,
mads.topic), and its functions are called the same way:
  source: setup() once, then get_output() every `period` ms (-p / ini `period`)
  filter: setup() once, then process() for every received message
  sink:   setup() once, then deal_with_data() for every received message
get_output()/process() return a JSON string; "{}" (or "") = publish nothing.

Usage (from the project root, with the project venv active):
    python scripts/mads_run.py -n odometry_to_path_filter -m odometry_to_path_filter
    python scripts/mads_run.py -n rerun_sink -m rerun_sink -s tcp://localhost:9092

Module search: ./scripts, ./python, the current folder (like `mads python`).
Stop with Ctrl-C, or with a `control` shutdown message.
"""

import argparse
import importlib.util
import json
import os
import subprocess
import sys
import time
import traceback
from pathlib import Path
from types import SimpleNamespace

# mads_agent.py lives in $(mads -p)/python
sys.path.append(os.path.join(subprocess.check_output(["mads", "-p"], text=True).strip(), "python"))
from mads_agent import Agent, EventType, MessageType, mads_version  # noqa: E402

SEARCH_DIRS = ["scripts", "python", "."]


def find_module(name):
    for d in SEARCH_DIRS:
        f = Path(d) / f"{name}.py"
        if f.is_file():
            return f
    sys.exit(f"[mads_run] module '{name}.py' not found in {', '.join(SEARCH_DIRS)} (cwd {os.getcwd()})")


def load_module(path, mads):
    """Import the module with `mads` already defined as a global."""
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    module.mads = mads
    sys.modules[path.stem] = module
    spec.loader.exec_module(module)
    return module


def call(tag, fn):
    """Call a module function; like `mads python`, an exception is logged, not fatal."""
    try:
        return fn()
    except Exception:
        print(f"[{tag}] exception:\n{traceback.format_exc()}", file=sys.stderr, flush=True)
        return None


def publish(agent, topic, result):
    if not result or result == "{}":
        return
    try:
        msg = json.loads(result) if isinstance(result, str) else result
    except json.JSONDecodeError as e:
        print(f"[mads_run] output is not valid JSON ({e}): {result[:200]}", file=sys.stderr, flush=True)
        return
    if msg and agent.publish(msg, topic) != 0:
        print(f"[mads_run] publish failed: {agent.last_error()}", file=sys.stderr, flush=True)


def main():
    ap = argparse.ArgumentParser(description="Run a `mads python` module as a MADS v3 agent")
    ap.add_argument("-n", "--name", required=True, help="agent name = mads.ini section")
    ap.add_argument("-m", "--module", help="module name (default: the agent name)")
    ap.add_argument("-s", "--settings", default="tcp://localhost:9092", help="broker settings URI")
    ap.add_argument("-p", "--period", type=float, help="source period [ms] (default: ini `period` or 100)")
    args = ap.parse_args()
    module_name = args.module or args.name

    agent = Agent(args.name, args.settings)
    agent.set_settings_timeout(5000)
    if agent.init() != 0:
        sys.exit(f"[{args.name}] init failed (is the broker running?): {agent.last_error()}")
    settings = agent.settings()
    params = settings.get(args.name, settings)  # own section (whole file or section only)

    mads = SimpleNamespace(agent_type="sink", params=params, state={}, data={}, topic="")
    module = load_module(find_module(module_name), mads)
    kind = mads.agent_type
    if kind not in ("source", "filter", "sink"):
        sys.exit(f"[{args.name}] unknown mads.agent_type '{kind}'")
    handler = {"source": "get_output", "filter": "process", "sink": "deal_with_data"}[kind]
    if not hasattr(module, handler):
        sys.exit(f"[{args.name}] a {kind} module must define {handler}()")
    handler = getattr(module, handler)

    if agent.connect() != 0:
        sys.exit(f"[{args.name}] connect failed: {agent.last_error()}")
    agent.register_event(EventType.STARTUP)
    pub_topic = agent.pub_topic()
    if hasattr(module, "setup"):
        call(args.name, module.setup)
    print(f"[{args.name}] MADS {mads_version()}, {kind} {module_name}.py, "
          f"sub {agent.sub_topics() if kind != 'source' else '-'}, "
          f"pub {pub_topic if kind != 'sink' else '-'}", flush=True)

    n = 0
    try:
        if kind == "source":
            period = (args.period or float(params.get("period", 100))) / 1000.0
            next_t = time.monotonic()
            while agent.running:
                publish(agent, pub_topic, call(args.name, handler))
                n += 1
                next_t += period
                time.sleep(max(0.0, next_t - time.monotonic()))
        else:
            agent.set_receive_timeout(500)  # ms, so that Ctrl-C is seen promptly
            while agent.running:
                if agent.receive() != MessageType.JSON:
                    continue
                topic, data = agent.last_message()
                if topic in ("control", "agent_event"):
                    continue
                mads.topic, mads.data = topic, data
                n += 1
                result = call(args.name, handler)
                if kind == "filter":
                    publish(agent, pub_topic, result)
    except KeyboardInterrupt:
        pass
    finally:
        agent.register_event(EventType.SHUTDOWN)
        agent.disconnect()
        print(f"\n[{args.name}] stopped after {n} messages", flush=True)


if __name__ == "__main__":
    main()
