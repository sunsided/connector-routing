// The parts of the package without a golden case, and how it treats wrong arguments.
import assert from "node:assert/strict";
import { test } from "node:test";
import * as routing from "@sunsided/connector-routing";

const p = (x, y) => ({ x, y });
const box = { x: 0, y: 0, width: 10, height: 10 };
const scene = {
  obstacles: [box],
  ports: [
    { point: p(-5, 5), directions: ["+x"] },
    { point: p(15, 5), directions: ["-x"] },
    { point: p(-5, 20) },
  ],
};
const around = { source: 0, target: 1 };

test("a route goes around the box", () => {
  const route = routing.route(scene, around);
  assert.equal(route.length, 30);
  assert.equal(route.bends, 4);
  assert.equal(routing.checkOrthogonal(route.points, [box]), undefined);
});

test("a port without directions can be left in every direction", () => {
  assert.equal(routing.route(scene, { source: 2, target: 1 }).bends, 2);
});

test("directions name the axis and the sign", () => {
  const [{ source, target }] = routing.assignPorts([box, { ...box, y: 50 }], [[0, 1]]);
  assert.deepEqual(source, { point: p(5, 10), directions: ["+y"] });
  assert.deepEqual(target, { point: p(5, 50), directions: ["-y"] });
});

test("the steps make a drawing without overlaps", () => {
  const ports = [0, 1, 2, 3].flatMap((i) => [{ point: p(-20, i) }, { point: p(30, 9 - i) }]);
  const crowded = { obstacles: [box], ports };
  const connectors = [0, 1, 2, 3].map((i) => ({ source: 2 * i, target: 2 * i + 1 }));
  const { routes } = routing.routeAll(crowded, connectors);
  const reduced = routing.reduceCrossings(crowded, routes.map(({ points }) => points));
  const nudged = routing.nudge(crowded, reduced.map(({ points }) => points), { separation: 2 });
  assert.equal(nudged.routes.length, 4);
  for (const route of nudged.routes) {
    assert.equal(routing.checkOrthogonal(route, [box]), undefined);
  }
});

test("nothing to route", () => {
  assert.deepEqual(routing.draw([], []).routes, []);
  assert.deepEqual(routing.routeAll({ obstacles: [], ports: [] }, []).routes, []);
  assert.deepEqual(routing.sleeveRoutes([], []), []);
  assert.equal("separation" in routing.draw([box], []), false);
  assert.equal(routing.minParallelSeparation([]), undefined);
});

test("checks name the problem", () => {
  assert.deepEqual(routing.checkOrthogonal([], []), { type: "empty" });
  assert.deepEqual(routing.checkOrthogonal([p(0, 0), p(1, 1)], []), {
    type: "notOrthogonal",
    segment: 0,
  });
  const through = [p(-5, -5), p(-5, 5), p(15, 5)];
  const problem = { type: "entersObstacle", segment: 1, obstacle: 0 };
  assert.deepEqual(routing.checkOrthogonal(through, [box]), problem);
  assert.deepEqual(routing.checkPolyline(through, [box]), problem);
  assert.equal(routing.checkPolyline([p(5, -5), p(15, 5)], [box]), undefined, "touches a corner");
});

test("simplify", () => {
  const route = [p(0, 0), p(2, 0), p(2, 0), p(5, 0), p(5, 3)];
  assert.deepEqual(routing.simplify(route), [p(0, 0), p(5, 0), p(5, 3)]);
});

test("mayImprove takes weights", () => {
  const detour = [[p(0, 0), p(0, 20), p(30, 20), p(30, 0)]];
  const region = { x: 10, y: 0, width: 5, height: 5 };
  assert.deepEqual(routing.mayImprove(detour, region), [0]);
  assert.deepEqual(routing.mayImprove(detour, region, { length: 0, bend: 0 }), []);
});

test("the poly-line router follows a drawing that changes", () => {
  const router = new routing.PolylineRouter();
  const wall = router.addObstacle({ x: 10, y: -10, width: 10, height: 20 });
  assert.deepEqual(wall, { id: 0, invalidated: [], mayImprove: [] });
  const gone = router.addConnector(p(0, 50), p(1, 50));
  const id = router.addConnector(p(0, 0), p(30, 0));
  assert.equal(router.route(id).length, 4);
  assert.ok(Math.abs(router.cost(id) - (2 * Math.hypot(10, 10) + 10)) < 0.1);

  assert.deepEqual(router.removeObstacle(wall.id), { invalidated: [], mayImprove: [id] });
  assert.equal(router.reroute(id), true);
  assert.deepEqual(router.route(id), [p(0, 0), p(30, 0)]);
  assert.deepEqual(router.addObstacle({ x: 12, y: -1, width: 2, height: 2 }).invalidated, [id]);

  router.removeConnector(gone);
  assert.equal(router.route(gone), undefined);
  assert.equal(router.cost(gone), undefined);
  assert.equal(router.reroute(gone), false);
  assert.throws(() => router.removeObstacle(wall.id), /unknown obstacle/);
  assert.throws(() => router.removeObstacle(7), /no obstacle 7/);
  assert.throws(() => router.route(7), /no connector 7/);
  assert.throws(() => router.addConnector(p(13, 0), p(0, 0)), /inside an obstacle/);
  router.free();
});

test("a bend penalty changes the route's cost", () => {
  const router = new routing.PolylineRouter({ segmentPenalty: 100 });
  router.addObstacle(box);
  assert.ok(router.cost(router.addConnector(p(-5, 5), p(15, 5))) > 200);
});

test("wrong arguments throw an Error that names the problem", () => {
  const { route, routeAll, draw, nudge, overuse, routeHyperedges, sleeveRoutes } = routing;
  const far = 2 ** 29;
  const wrong = [
    [() => draw(), /invalid boxes/],
    [() => draw([{ ...box, width: 0 }], []), /positive width and height, got 0 x 10/],
    [() => draw([{ ...box, height: -1 }], []), /positive width/],
    [() => draw([{ ...box, x: 0.5 }], []), /floating point/],
    [() => draw([{ ...box, x: NaN }], []), /invalid boxes/],
    [() => draw([{ ...box, depth: 1 }], []), /unknown field `depth`/],
    [() => draw([{ ...box, x: far }], []), /coordinates must lie between/],
    [() => draw([{ ...box, x: 2 ** 31 - 5 }], []), /coordinates must lie between/],
    [() => draw([box], [[0, 1]]), /edge 0 names a box outside 0\.\.1/],
    [() => draw([box], [], { fullNuding: true }), /unknown field `fullNuding`/],
    [() => draw([box], [], { graph: "grid" }), /unknown variant `grid`/],
    [() => draw([box], [], { nudging: { separation: 70000 } }), /at most 65535/],
    [() => draw([box], [], { routing: { objective: "short" } }), /unknown variant `short`/],
    [() => draw([box], [], null), /invalid options/],
    [() => route(scene, { source: 0, target: 3 }), /no port 3; the scene has 3/],
    [() => route(scene, { source: -1, target: 0 }), /invalid connector/],
    [() => route({ obstacles: [], ports: [{ point: p(0, 0), directions: [] }] }, around), /allows no direction/],
    [() => route({ obstacles: [], ports: [{ point: p(0, 0), directions: ["up"] }] }, around), /unknown variant `up`/],
    [() => route({ obstacles: [], ports: [{ point: p(far + 1, 0) }] }, around), /coordinates must lie/],
    [() => route({ ...scene, ports: [{ point: p(5, 5) }, scene.ports[1]] }, around), /inside an obstacle/],
    [() => routeAll(scene, [around], { maxIterations: -1 }), /invalid options/],
    [() => nudge(scene, [[p(-5, 5), p(15, 5)]]), /route 0 does not follow the visibility graph/],
    [() => nudge(scene, [[]]), /route 0 does not follow/],
    [() => overuse(scene, []), /invalid separation/],
    [() => routeHyperedges(scene, [[0, 1], [2]]), /net 1: a net needs at least two ports/],
    [() => routeHyperedges(scene, [[0, 9]]), /net 0: there is no port 9/],
    [() => sleeveRoutes([box, { ...box, x: 5 }], []), /overlap/],
    [() => new routing.PolylineRouter({ penalty: 1 }), /unknown field `penalty`/],
  ];
  for (const [call, message] of wrong) {
    assert.throws(call, (error) => error instanceof Error && message.test(String(error)), String(call));
  }

  assert.equal(route(scene, around).length, 30, "the module still works");
});

test("random drawings never reach a panic", () => {
  let seed = 1;
  const next = (n) => (seed = (seed * 48271) % 2147483647) % n;
  for (let round = 0; round < 150; round += 1) {
    const obstacles = Array.from({ length: 1 + next(6) }, () => ({
      x: next(60), y: next(60), width: 1 + next(25), height: 1 + next(25),
    }));
    const edges = Array.from({ length: next(8) }, () => [next(obstacles.length), next(obstacles.length)]);
    const options = { fullNudging: next(2) === 0, graph: next(2) === 0 ? "channels" : "visibility" };
    try {
      routing.draw(obstacles, edges, options);
    } catch (error) {
      // Boxes that overlap can enclose a port.
      assert.match(String(error), /^Error: (no route|port .* inside an obstacle)/);
    }
  }
});
