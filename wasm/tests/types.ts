// Checked by `tsc`, never run: the declarations accept the intended use and nothing else.
import {
  PolylineRouter,
  checkOrthogonal,
  draw,
  nudge,
  route,
  routeAll,
  type Point,
  type Polyline,
  type Scene,
} from "@sunsided/connector-routing";

const scene: Scene = {
  obstacles: [{ x: 0, y: 0, width: 10, height: 10 }],
  ports: [{ point: { x: -5, y: 5 }, directions: ["+x"] }, { point: { x: 15, y: 5 } }],
};

const routing = routeAll(scene, [{ source: 0, target: 1 }], {
  objective: { weighted: { length: 1, bend: 5 } },
});
const polylines: Polyline[] = routing.routes.map((found) => found.points);
const separation: number | undefined = nudge(scene, polylines).separation;

const router = new PolylineRouter({ segmentPenalty: 3 });
const added: number = router.addObstacle(scene.obstacles[0]).id;
const points: Point[] | undefined = router.route(router.addConnector({ x: 0, y: -1 }, { x: 9, y: -1 }));
void [separation, added, points];

const violation = checkOrthogonal(polylines[0], scene.obstacles);
if (violation?.type === "entersObstacle") {
  const obstacle: number = violation.obstacle;
  void obstacle;
}

// What this function returns, as `api.test.js` sees it at run time.
const problem: ReturnType<typeof checkOrthogonal> = { type: "notOrthogonal", segment: 0 };
void problem;

// @ts-expect-error: a typo in an option.
draw([], [], { fullNuding: true });
// @ts-expect-error: directions name the axis.
route({ ...scene, ports: [{ point: { x: 0, y: 0 }, directions: ["up"] }] }, { source: 0, target: 0 });
// @ts-expect-error: a connector has two ends.
routeAll(scene, [{ source: 0 }]);
// @ts-expect-error: a removed connector has no route.
router.route(0).length;
