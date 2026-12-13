// The module is part of the JavaScript and loads without `await`. With a separate file,
// every bundler and server would need to know about it, and a worker that imports the
// package would lose the messages that arrive while it loads.
import { initSync } from "./pkg/connector_routing_wasm.js";
import module from "./pkg/module.js";

initSync({ module: Uint8Array.from(atob(module), (byte) => byte.charCodeAt(0)) });

export {
  PolylineRouter,
  assignPorts,
  checkOrthogonal,
  checkPolyline,
  crossingPoints,
  draw,
  invalidatedBy,
  mayImprove,
  minParallelSeparation,
  nudge,
  overuse,
  paretoFront,
  reduceCrossings,
  route,
  routeAll,
  routeHyperedges,
  simplify,
  sleeveRoutes,
} from "./pkg/connector_routing_wasm.js";
