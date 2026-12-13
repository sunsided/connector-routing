// The package must offer what the Rust crate does. These tests fail when the crate gets a
// public function or the module an export that is not covered.
import assert from "node:assert/strict";
import { readFileSync, readdirSync } from "node:fs";
import { test } from "node:test";
import * as routing from "@sunsided/connector-routing";

const read = (path) => readFileSync(new URL(path, import.meta.url), "utf8");

/** The JavaScript export for each public Rust function, by file and name. */
const functions = {
  "check::min_parallel_separation": "minParallelSeparation",
  "check::orthogonal": "checkOrthogonal",
  "check::polyline": "checkPolyline",
  "crossing::iter_points": "crossingPoints",
  "crossing::points": "crossingPoints",
  "crossing::reduce_crossings": "reduceCrossings",
  "global::overuse": "overuse",
  "global::route_all": "routeAll",
  "hyperedge::route": "routeHyperedges",
  "hyperedge::route_with": "routeHyperedges",
  "incremental::invalidated_by": "invalidatedBy",
  "incremental::may_improve": "mayImprove",
  "nudge::full": "draw",
  "nudge::nudge": "nudge",
  "nudge::nudge_nets": "routeHyperedges",
  "pareto::front": "paretoFront",
  "pipeline::draw": "draw",
  "pipeline/ports::assign_ports": "assignPorts",
  "route::simplify": "simplify",
  "search::route": "route",
};

/** Public Rust functions without a JavaScript export, and why. */
const missing = {
  "check::orthogonal_crossings": "the number of crossingPoints of two routes",
  "crossing::required_crossings": "works on graph vertices",
  "crossing::total_crossings": "works on graph vertices",
  "global::overuse_on": "works on a graph of one's own",
  "global::route_all_on": "works on a graph of one's own",
  "hyperedge::improve": "works on graph edges; an option of routeHyperedges",
  "nudge::constraints": "indexes segments of graph routes",
  "nudge::segment_lines": "indexes segments of graph routes",
  "pipeline/channels::channel_graph": "returns a graph; an option of draw",
  "search/bends::min_bends": "a search heuristic",
  "search::cost_of": "a sum of two products",
  "search::endpoints": "returns graph vertices",
  "search::route_vertices": "works on graph vertices",
};

/** The public functions of the crate that are not methods. */
function rustFunctions() {
  return readdirSync(new URL("../../src", import.meta.url), { recursive: true })
    .map((file) => file.replaceAll("\\", "/"))
    .filter((file) => file.endsWith(".rs"))
    .flatMap((file) =>
      [...read(`../../src/${file}`).matchAll(/^pub fn (\w+)/gm)].map(
        ([, name]) => `${file.slice(0, -3)}::${name}`,
      ),
    );
}

/** The names that `index.d.ts` declares. */
const declared = [
  ...read("../index.d.ts").matchAll(/^export (?:function|class) (\w+)/gm),
].map(([, name]) => name);

test("every public Rust function has a counterpart or a reason", () => {
  const found = rustFunctions();
  assert.ok(found.length > 25, "the sources were read");
  assert.deepEqual(found.sort(), Object.keys({ ...functions, ...missing }).sort());
});

test("every counterpart exists", () => {
  for (const name of Object.values(functions)) {
    assert.equal(typeof routing[name], "function", name);
  }
});

test("the declarations match the exports", () => {
  assert.deepEqual([...declared].sort(), Object.keys(routing).sort());
});

test("the package exports everything of the module", () => {
  const glue = read("../pkg/connector_routing_wasm.js");
  const names = [...glue.matchAll(/^export (?:function|class) (\w+)/gm)].map(([, name]) => name);
  assert.ok(names.length > 15, "the glue code was read");
  assert.deepEqual(
    names.filter((name) => !["initSync", "start"].includes(name) && !(name in routing)),
    [],
  );
});

test("every function that routes has a golden case", () => {
  const cases = JSON.parse(read("../target/golden.json")).map(({ name }) => name);
  const tested = /^(check|simplify)/;
  const names = [...Object.values(functions), "sleeveRoutes"].filter((name) => !tested.test(name));
  assert.deepEqual(names.filter((name) => !cases.includes(name)), []);
});
