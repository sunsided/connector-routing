# @sunsided/connector-routing

Connector routing for JavaScript: lines between the boxes of a diagram that avoid the boxes,
bend and cross rarely and do not lie on top of each other. The routers of the Rust crate
[`connector-routing`](https://crates.io/crates/connector-routing), compiled to WebAssembly,
with TypeScript declarations.

![Ten connectors between seven boxes, routed orthogonally and at any angle](https://raw.githubusercontent.com/sunsided/connector-routing/main/docs/routing.svg)

```js
import { draw } from "@sunsided/connector-routing";

const boxes = [
  { x: 0, y: 0, width: 80, height: 40 },
  { x: 160, y: 100, width: 80, height: 40 },
  { x: 160, y: -100, width: 80, height: 40 },
];
// Each edge connects two boxes, by their indices.
const { routes } = draw(boxes, [[0, 1], [0, 2], [1, 2]]);

for (const route of routes) {
  console.log(route.map(({ x, y }) => `${x},${y}`).join(" ")); // points of an SVG <polyline>
}
```

## Installation

```sh
npm install @sunsided/connector-routing
```

The same versions are on GitHub Packages. That registry needs a
[token](https://docs.github.com/en/packages/working-with-a-github-packages-registry/working-with-the-npm-registry)
with the scope `read:packages`, even for public packages, and this in `.npmrc`:

```ini
@sunsided:registry=https://npm.pkg.github.com
```

The package has the version of the crate it was built from.

It works in browsers, Web Workers and Node 20 or newer. The module is embedded in the
JavaScript, so bundlers need no setup: about 470 kB with gzip.

## Functions

| Function | What it does |
| --- | --- |
| `draw` | Everything for boxes and edges: chooses ports, routes, removes crossings, separates |
| `assignPorts` | Only chooses the ports, like `draw` |
| `routeAll` | Orthogonal routes between ports of your own, for all connectors together |
| `reduceCrossings`, `nudge` | The next steps after `routeAll`: fewer crossings, then separate routes |
| `route` | The best orthogonal route for one connector |
| `paretoFront` | Every best trade-off between length, bends and crossings for one connector |
| `routeHyperedges` | Trees that connect more than two ports each |
| `sleeveRoutes` | Short routes at any angle, fast for many pairs of points |
| `PolylineRouter` | Shortest routes at any angle for a drawing that changes |
| `invalidatedBy`, `mayImprove` | Which orthogonal routes to update after a box has moved |
| `crossingPoints` | Where routes cross, to draw hops |
| `checkOrthogonal`, `checkPolyline`, `minParallelSeparation`, `overuse`, `simplify` | Checks and measures |

With ports of your own:

```js
import { nudge, routeAll } from "@sunsided/connector-routing";

const scene = {
  obstacles: [{ x: 0, y: 0, width: 40, height: 40 }],
  ports: [
    { point: { x: -20, y: 20 }, directions: ["+x"] },
    { point: { x: 60, y: 20 }, directions: ["-x"] },
  ],
};
const { routes } = routeAll(scene, [{ source: 0, target: 1 }]);
const { routes: lines } = nudge(scene, routes.map((route) => route.points));
```

## Coordinates

- All coordinates and sizes are integers. Round yours first; if a distance of one unit is too
  coarse, scale them up.
- A direction is an axis with a sign, so it means the same whether `y` grows down or up: on a
  screen, `"+y"` points down.
- Routes may touch a box. For a distance, pass larger boxes.

Wrong arguments, also misspelled options, throw an `Error` that names the problem.

## In a Web Worker

A function blocks its thread until it returns. A drawing with 300 connectors takes seconds, so
call it from a worker:

```js
// worker.js
import { draw } from "@sunsided/connector-routing";

onmessage = ({ data: { boxes, edges } }) => postMessage(draw(boxes, edges));
```

```js
// main.js
const worker = new Worker(new URL("./worker.js", import.meta.url), { type: "module" });
worker.onmessage = ({ data }) => console.log(data.routes);
worker.postMessage({ boxes, edges });
```

A page with a Content Security Policy must allow `'wasm-unsafe-eval'` in `script-src`.

## Differences to the Rust crate

Functions take and return points. What works on the vertices of a routing graph is only in the
crate: graphs of your own, incremental scenes, required crossings and the separation
constraints as data.

## License

MIT OR Apache-2.0
