// Runs the simulator's own Python files in the browser. Nothing about the flight is written again in JavaScript.
import { loadPyodide } from "https://cdn.jsdelivr.net/pyodide/v314.0.8/full/pyodide.mjs";

const SETUP = `
import json, sys
from array import array
sys.path.insert(0, "/simulator/src")
from sky_route_sim.live import COLUMNS, Live
from sky_route_sim.states import State

live = None

def start(command, seed):
    global live
    live = Live(command, seed)

def advance(until):
    numbers, text = live.advance_json(until)
    return array("f", numbers), text

about = json.dumps({"columns": COLUMNS, "states": [s.name for s in State]})
`;

let python, start, advance;

async function load() {
  postMessage({ loading: "Loading Python" });
  const files = fetch("simulator.zip").then(r => { if (!r.ok) throw new Error("simulator.zip: " + r.status); return r.arrayBuffer(); });
  python = await loadPyodide({ packages: ["jsonschema"] });
  postMessage({ loading: "Loading the simulator" });
  python.unpackArchive(await files, "zip", { extractDir: "/simulator" });
  python.runPython(SETUP);
  start = python.globals.get("start");
  advance = python.globals.get("advance");
  start("fly from Harbor Pad to Hilltop Clinic", 1);          // works out the routes once, so the first real start is quick
  postMessage({ ready: JSON.parse(python.globals.get("about")) });
}

const loaded = load().catch(e => { postMessage({ failed: String(e.message || e) }); throw e; });

onmessage = async ({ data }) => {
  await loaded;
  try {
    if (data.start) start(data.start.command, data.start.seed);
    if (data.fault) python.globals.get("live").disturb(python.toPy(data.fault));
    if (data.until !== undefined) {
      const answer = advance(data.until), numbers = answer.get(0), view = numbers.getBuffer("f32");
      const rows = view.data.slice();
      const text = answer.get(1);
      view.release(); numbers.destroy(); answer.destroy();
      postMessage({ flight: data.flight, rows, ...JSON.parse(text) }, [rows.buffer]);
    }
  } catch (e) {
    postMessage({ failed: String(e.message || e) });
  }
};
