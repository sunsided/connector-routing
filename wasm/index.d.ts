/**
 * Connector routing for diagrams and schematics.
 *
 * Coordinates are integers. `y` may grow down, as on a screen, or up: nothing depends on it.
 * Routes may touch a box but never enter it. Every function runs to its end before it
 * returns; for hundreds of connectors, call it from a Web Worker, so that the page stays
 * responsive. Invalid arguments throw an `Error`.
 */

/** A point with integer coordinates from -2^29 to 2^29. */
export interface Point {
  x: number;
  y: number;
}

/** A box: its corner with the smallest coordinates and its positive size, all integers. */
export interface Rect {
  x: number;
  y: number;
  width: number;
  height: number;
}

/** A direction as the axis and the sign. `"+y"` is down on a screen. */
export type Direction = "+x" | "-x" | "+y" | "-y";

/** A point that routes start or end at. */
export interface Port {
  point: Point;
  /**
   * The directions in which a route may leave the port, at least one. A route that ends here
   * arrives against one of them. So a port on the right side of a box has `["+x"]`. Default:
   * every direction.
   */
  directions?: Direction[];
}

/** The boxes that routes avoid and the ports they connect. */
export interface Scene {
  /** Boxes may overlap. */
  obstacles: Rect[];
  ports: Port[];
}

/** A connector between two ports, by their indices in {@link Scene.ports}. */
export interface Connector {
  source: number;
  target: number;
}

/** An edge between two boxes, by their indices. Both may be the same box. */
export type Edge = [source: number, target: number];

/**
 * What a route minimizes: the length and then the bends, the bends and then the length, or
 * `length * weighted.length + bends * weighted.bend`.
 */
export type Objective =
  | "shortestThenFewestBends"
  | "fewestBendsThenShortest"
  | { weighted: { length: number; bend: number } };

/** A route: its start, every bend and its end. */
export type Polyline = Point[];

export interface Route {
  points: Polyline;
  length: number;
  bends: number;
}

export interface RouteOptions {
  /** Default: `"shortestThenFewestBends"`. */
  objective?: Objective;
  /**
   * `"visibility"` finds the best route. `"oneBend"` only looks at routes that hug the boxes;
   * it can miss the best one and is slower. Default: `"visibility"`.
   */
  search?: "visibility" | "oneBend";
}

/** How many connectors share the space between the boxes. */
export interface RoutingOptions {
  /** Default: `{ weighted: { length: 1, bend: 10 } }`. */
  objective?: Objective;
  /**
   * The distance that parallel segments need, up to 65535. It decides how many fit between
   * two boxes. Default: 4.
   */
  separation?: number;
  /** The cost of a crossing. Default: 20. */
  crossingPenalty?: number;
  /** The most rounds of rerouting. Default: 40. */
  maxIterations?: number;
  /** How much the cost of a crowded channel grows per round. Default: 1. */
  historyIncrement?: number;
  /** The cost factor of a crowded channel in the first round; doubled each round. Default: 1. */
  initialPresent?: number;
}

export interface Routing {
  /** One route per connector. Routes can still lie on top of each other: see {@link nudge}. */
  routes: Route[];
  iterations: number;
  /** How many tracks are missing, summed over all channels. 0 if every channel has room. */
  overuse: number;
  /** The crossings that no order of the routes can avoid. */
  crossings: number;
}

/** How routes on top of each other are separated. */
export interface NudgingOptions {
  /** The distance between parallel segments where there is room, up to 65535. Default: 4. */
  separation?: number;
  /**
   * The largest distance that segments spread to between two boxes. 4294967295 spreads them
   * over the whole channel. Default: 8.
   */
  maxSeparation?: number;
  /**
   * `"spread"` spreads bundles evenly and centres them, `"project"` moves segments as little
   * as possible. Default: `"spread"`.
   */
  placement?: "spread" | "project";
}

export interface Nudged {
  /** One route per input route, with the same number of points. */
  routes: Polyline[];
  /** The pairs of segments that still lie on top of each other. */
  overlaps: number;
  /** The smallest distance reached. Missing if nothing had to be separated. */
  separation?: number;
}

export interface DrawOptions {
  routing?: RoutingOptions;
  nudging?: NudgingOptions;
  /** The most rounds of crossing reduction; 0 turns it off. Default: 4. */
  crossingRounds?: number;
  /**
   * `"visibility"` allows every route, `"channels"` only one line per channel between boxes.
   * Default: `"visibility"`.
   */
  graph?: "visibility" | "channels";
  /** Also move the boxes and make the drawing compact, if possible. Default: `false`. */
  fullNudging?: boolean;
}

/** The two ports of an edge. */
export interface EdgePorts {
  source: Port;
  target: Port;
}

export interface Drawing {
  /** One route per edge, from its source to its target. */
  routes: Polyline[];
  /** The ports of every edge on the boxes that were passed in. */
  ports: EdgePorts[];
  /** The boxes; they differ from the ones passed in only if {@link full} is `true`. */
  boxes: Rect[];
  /** The crossings between different edges. */
  crossings: number;
  /** How many tracks are missing, summed over all channels. 0 if every channel has room. */
  overuse: number;
  /** The smallest distance between parallel segments. Missing if nothing had to be separated. */
  separation?: number;
  /** The graph that was used. `"channels"` falls back to `"visibility"`. */
  graph: "visibility" | "channels";
  /** Whether the boxes were moved. `fullNudging` falls back if there is no solution. */
  full: boolean;
}

/**
 * Draws edges between boxes: chooses the ports, routes all edges together, removes
 * crossings and separates the routes. The boxes must not overlap.
 */
export function draw(boxes: Rect[], edges: Edge[], options?: DrawOptions): Drawing;

/** The ports that {@link draw} chooses for each edge. */
export function assignPorts(boxes: Rect[], edges: Edge[]): EdgePorts[];

/** The best orthogonal route for one connector. Throws if there is none. */
export function route(scene: Scene, connector: Connector, options?: RouteOptions): Route;

/**
 * Orthogonal routes for all connectors together, so that they share the space and cross
 * rarely. Throws if a connector has no route.
 */
export function routeAll(scene: Scene, connectors: Connector[], options?: RoutingOptions): Routing;

/**
 * How many tracks `routes` need beyond the room that the channels have, for parallel
 * segments at distance `separation`. `routes` must come from the same scene, before
 * {@link nudge}.
 */
export function overuse(scene: Scene, routes: Polyline[], separation: number): number;

export interface CrossingOptions {
  /** What the routes were made for. Default: the one of {@link RoutingOptions}. */
  objective?: Objective;
  /** The most rounds over all pairs of routes. Default: 4. */
  maxRounds?: number;
}

/**
 * Replaces parts of routes that cross more than once. `routes` must come from the same
 * scene, before {@link nudge}.
 */
export function reduceCrossings(
  scene: Scene,
  routes: Polyline[],
  options?: CrossingOptions,
): Route[];

/**
 * Separates routes that lie on top of each other and centres them between the boxes.
 * `routes` must come from the same scene and must not have been nudged before.
 */
export function nudge(scene: Scene, routes: Polyline[], options?: NudgingOptions): Nudged;

/** A route that no other one beats in length, bends and crossings at once. */
export interface ParetoRoute extends Route {
  /** The crossings with the other routes. */
  crossings: number;
}

/**
 * Every best trade-off between length, bends and crossings with `others` for one connector,
 * shortest first. `others` must come from the same scene, before {@link nudge}.
 */
export function paretoFront(scene: Scene, connector: Connector, others?: Polyline[]): ParetoRoute[];

export interface HyperedgeOptions {
  /** Default: `"shortestThenFewestBends"`. */
  objective?: Objective;
  /** How a tree is built. Default: `"interleaved"`. */
  heuristic?: "sequential" | "interleaved";
  /** Shift segments where that makes a tree cheaper. Default: `true`. */
  improve?: boolean;
  nudging?: NudgingOptions;
}

/** A tree of orthogonal segments that connects all ports of a net. */
export interface Tree {
  segments: [from: Point, to: Point][];
  /** The length before the trees were separated. */
  length: number;
  bends: number;
}

export interface Hyperedges {
  /** One tree per net. */
  trees: Tree[];
  /** The smallest distance between parallel segments. Missing if nothing had to be separated. */
  separation?: number;
}

/**
 * Connects each net, a list of two or more port indices, with a tree, and separates the
 * trees. Throws if the ports of a net are not connected.
 */
export function routeHyperedges(
  scene: Scene,
  nets: number[][],
  options?: HyperedgeOptions,
): Hyperedges;

export interface SleeveOptions {
  /** How far routes may go beyond the boxes and the points, at least 1. Default: 10. */
  margin?: number;
}

/**
 * Short routes with segments at any angle, one per pair of points; `null` where there is
 * none. Fast for many pairs. The obstacles may touch but not overlap.
 */
export function sleeveRoutes(
  obstacles: Rect[],
  pairs: [from: Point, to: Point][],
  options?: SleeveOptions,
): (Polyline | null)[];

/** Costs in units of length. */
export interface PolylineOptions {
  /** The cost of a bend. Default: 0. */
  segmentPenalty?: number;
  /** The weight of the cost of sharp bends. Default: 0. */
  anglePenalty?: number;
  /**
   * The cost of crossing another route. Above 0, routing is much slower: seconds instead of
   * milliseconds for hundreds of connectors. Default: 0.
   */
  crossingPenalty?: number;
  /** Skip bends that cannot be part of a shortest route. Default: `true`. */
  hiddenRegionPruning?: boolean;
}

/** The connectors that a change of the obstacles affects. */
export interface Change {
  /** Their route now enters an obstacle. */
  invalidated: number[];
  /** They may have a shorter route now, or one at all. */
  mayImprove: number[];
}

/**
 * The shortest routes with segments at any angle, for a drawing that changes: after a change,
 * it names the connectors to {@link reroute}. Obstacles and connectors are numbered from 0
 * in the order in which they are added; numbers are not used again.
 *
 * The memory is freed when the garbage collector finds the router, or with {@link free}.
 */
export class PolylineRouter {
  constructor(options?: PolylineOptions);
  /** Adds an obstacle. It may overlap others. Routes stay as they are. */
  addObstacle(rect: Rect): Change & { id: number };
  /** Removes an obstacle. Routes stay as they are. */
  removeObstacle(id: number): Change;
  /** Adds a connector, routes it and returns its number. */
  addConnector(source: Point, target: Point): number;
  removeConnector(id: number): void;
  /** The route of a connector, `undefined` if it has none or was removed. */
  route(id: number): Polyline | undefined;
  /** Routes a connector again and returns whether there is a route. */
  reroute(id: number): boolean;
  /** The length of a connector's route plus its penalties. */
  cost(id: number): number | undefined;
  /** Frees the memory. The router cannot be used any more. */
  free(): void;
}

/** A segment of a route: from its point `segment` to the next one. */
export interface SegmentIndex {
  route: number;
  segment: number;
}

/** A point where two routes cross, for example to draw a hop. */
export interface Crossing {
  at: Point;
  horizontal: SegmentIndex;
  vertical: SegmentIndex;
}

/** The points where orthogonal routes cross each other. */
export function crossingPoints(routes: Polyline[]): Crossing[];

/** What is wrong with a route. Indices name the first problem. */
export type Violation =
  | { type: "empty" }
  | { type: "notOrthogonal"; segment: number }
  | { type: "entersObstacle"; segment: number; obstacle: number };

/** Checks that a route is orthogonal and enters no obstacle; `undefined` if so. */
export function checkOrthogonal(route: Polyline, obstacles: Rect[]): Violation | undefined;

/** Checks that a route with any angles enters no obstacle; `undefined` if so. */
export function checkPolyline(route: Polyline, obstacles: Rect[]): Violation | undefined;

/**
 * The smallest distance between parallel segments of different orthogonal routes that run
 * side by side; `undefined` if none do.
 */
export function minParallelSeparation(routes: Polyline[]): number | undefined;

/** An orthogonal route without repeated points and points in the middle of a segment. */
export function simplify(route: Polyline): Polyline;

/** The indices of the orthogonal routes that enter `rect`: reroute them if a box goes there. */
export function invalidatedBy(routes: Polyline[], rect: Rect): number[];

/**
 * The indices of the orthogonal routes that may get cheaper when `region` becomes free.
 * Default weights: length 1, bend 10.
 */
export function mayImprove(
  routes: Polyline[],
  region: Rect,
  weights?: { length?: number; bend?: number },
): number[];
