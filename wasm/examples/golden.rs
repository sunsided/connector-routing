//! Prints what every function must return, as JSON for `tests/golden.test.js`.
//!
//! The expected results come from direct calls of [`connector_routing`] on this machine, not
//! from the WebAssembly module. Each case is the name of the JavaScript function, its
//! arguments and the expected result.

use connector_routing::pipeline::GraphKind;
use connector_routing::sleeve::SleeveRouter;
use connector_routing::{
    Connector, DirSet, Objective, Point, Port, PortId, Rect, Route, Scene, Search, check, crossing,
    global, hyperedge, incremental, nudge, pareto, pipeline,
};
use connector_routing_wasm::output;
use serde_json::{Value, json};

/// The boxes, as `(x, y, width, height)`: a grid of three columns and two rows.
const BOXES: [(i32, i32, i32, i32); 6] = [
    (0, 0, 40, 24),
    (80, 0, 40, 24),
    (160, 0, 40, 24),
    (0, 80, 40, 24),
    (80, 80, 40, 24),
    (160, 80, 40, 24),
];

/// The edges between the boxes, with a double edge and a loop.
const EDGES: [(usize, usize); 8] = [
    (0, 5),
    (0, 5),
    (3, 2),
    (1, 4),
    (0, 2),
    (3, 5),
    (4, 0),
    (2, 2),
];

/// The expected results of all cases.
#[derive(Default)]
struct Cases(Vec<Value>);

impl Cases {
    /// Adds a case.
    fn add(&mut self, name: &str, arguments: &Value, expected: &Value) {
        self.0
            .push(json!({ "name": name, "arguments": arguments, "expected": expected }));
    }
}

/// The boxes of [`BOXES`].
fn boxes() -> Vec<Rect> {
    BOXES
        .iter()
        .map(|&(x, y, width, height)| Rect::new(x, y, x + width, y + height))
        .collect()
}

/// The JSON form of [`boxes`].
fn boxes_json() -> Value {
    BOXES
        .iter()
        .map(|(x, y, width, height)| json!({ "x": x, "y": y, "width": width, "height": height }))
        .collect()
}

/// The scene with the ports of [`EDGES`] that most cases use, and its connectors.
struct Fixture {
    /// The scene.
    scene: Scene,
    /// Its JSON form.
    json: Value,
    /// The connectors between the ports.
    connectors: Vec<Connector<PortId>>,
}

impl Fixture {
    /// Builds the scene.
    fn new() -> Self {
        let ports: Vec<Port> = pipeline::assign_ports(&boxes(), &EDGES)
            .into_iter()
            .flat_map(|(a, b)| [a, b])
            .collect();
        let scene = Scene::build(boxes(), ports.iter().copied()).expect("valid");
        let ids: Vec<PortId> = scene.ports().map(|(id, _)| id).collect();
        let connectors = ids
            .chunks(2)
            .map(|pair| Connector {
                source: pair[0],
                target: pair[1],
            })
            .collect();
        let json = json!({ "obstacles": boxes_json(), "ports": ports.iter().map(port_json).collect::<Value>() });

        Self {
            scene,
            json,
            connectors,
        }
    }

    /// The JSON form of the connectors.
    fn connectors_json(&self) -> Value {
        (0..self.connectors.len())
            .map(|i| json!({ "source": 2 * i, "target": 2 * i + 1 }))
            .collect()
    }
}

/// The JSON form of a port, written out here to check the one of the bindings.
fn port_json(port: &Port) -> Value {
    let names = [
        (DirSet::RIGHT, "+x"),
        (DirSet::UP, "+y"),
        (DirSet::LEFT, "-x"),
        (DirSet::DOWN, "-y"),
    ];
    let (_, name) = names
        .iter()
        .find(|(set, _)| *set == port.directions)
        .expect("assigned ports have one direction");

    json!({ "point": { "x": port.point.x, "y": port.point.y }, "directions": [name] })
}

/// The pipeline from boxes to a drawing.
fn drawing(cases: &mut Cases) {
    let mut draw = |options: &Value, config: pipeline::Config| {
        let drawing = pipeline::draw(&boxes(), &EDGES, &config).expect("a drawing");
        cases.add(
            "draw",
            &json!([boxes_json(), EDGES, options]),
            &output::drawing(&drawing),
        );
    };

    let base = pipeline::Config::default();
    draw(&json!({}), base);
    draw(
        &json!({ "fullNudging": true }),
        pipeline::Config {
            full_nudging: true,
            ..base
        },
    );
    draw(
        &json!({ "graph": "channels", "crossingRounds": 0 }),
        pipeline::Config {
            graph: GraphKind::Channels,
            crossing_rounds: 0,
            ..base
        },
    );
    draw(
        &json!({
            "routing": {
                "objective": { "weighted": { "length": 2, "bend": 3 } },
                "separation": 9,
                "crossingPenalty": 5,
                "maxIterations": 3,
                "historyIncrement": 2,
                "initialPresent": 4,
            },
            "nudging": { "separation": 2, "maxSeparation": 3, "placement": "project" },
        }),
        pipeline::Config {
            routing: global::Config {
                objective: Objective::Weighted { length: 2, bend: 3 },
                separation: 9,
                crossing_penalty: 5,
                max_iterations: 3,
                history_increment: 2,
                initial_present: 4,
            },
            nudging: nudge::Config {
                separation: 2,
                max_separation: 3,
                placement: nudge::Placement::Project,
            },
            ..base
        },
    );

    cases.add(
        "assignPorts",
        &json!([boxes_json(), EDGES]),
        &json!(output::ports(&pipeline::assign_ports(&boxes(), &EDGES))),
    );
}

/// The routes of one connector.
fn single(cases: &mut Cases, fixture: &Fixture) {
    let scene = &fixture.scene;
    let Connector { source, target } = fixture.connectors[0];
    let ends = json!({ "source": 0, "target": 1 });
    for (objective, search, options) in [
        (Objective::default(), Search::Ovg, json!({})),
        (
            Objective::FewestBendsThenShortest,
            Search::OneBend,
            json!({ "objective": "fewestBendsThenShortest", "search": "oneBend" }),
        ),
    ] {
        let found = connector_routing::route(scene, source, target, objective, search);
        cases.add(
            "route",
            &json!([fixture.json, ends, options]),
            &output::route(&found.expect("a route")),
        );
    }
}

/// The steps from connectors to separated routes, and the measures of the result.
fn together(cases: &mut Cases, fixture: &Fixture) {
    let scene = &fixture.scene;
    let config = global::Config::default();
    let routing = global::route_all(scene, &fixture.connectors, &config).expect("routes");
    cases.add(
        "routeAll",
        &json!([fixture.json, fixture.connectors_json()]),
        &output::routing(&routing),
    );

    let routes: Vec<Vec<Point>> = routing.routes.iter().map(|r| r.points.clone()).collect();
    let json = json!(output::polylines(&routes));
    cases.add(
        "overuse",
        &json!([fixture.json, json, 30]),
        &json!(global::overuse(scene, &routing.routes, 30)),
    );

    let nudged = nudge::nudge(
        scene.graph(),
        &scene.rects(),
        &routing.routes,
        &nudge::Config::default(),
    );
    cases.add(
        "nudge",
        &json!([fixture.json, json]),
        &output::nudged(&nudged),
    );

    let Connector { source, target } = fixture.connectors[2];
    let front = pareto::front(scene, source, target, &routing.routes[..2]).expect("a front");
    cases.add(
        "paretoFront",
        &json!([fixture.json, { "source": 4, "target": 5 }, &json.as_array().expect("routes")[..2]]),
        &json!(output::front(&front)),
    );
    measures(cases, &routing, &nudged);
}

/// The crossing reduction, on a route and a detour that crosses it twice.
fn reduction(cases: &mut Cases) {
    let ports = [(0, 10), (40, 10), (10, 0), (30, 0), (20, 20)];
    let scene = Scene::build([], ports.map(|(x, y)| Port::free(Point::new(x, y)))).expect("valid");
    let routes = [
        vec![(0, 10), (40, 10)],
        vec![(10, 0), (10, 20), (30, 20), (30, 0)],
    ]
    .map(|route| {
        route
            .into_iter()
            .map(|(x, y)| Point::new(x, y))
            .collect::<Vec<_>>()
    });
    let graph = scene.graph();
    let mut reduced = routes
        .clone()
        .map(|route| Route::from_points(graph, &route, 0).expect("on the graph"));
    let weights = global::Config::default()
        .objective
        .weights(graph)
        .expect("weights");
    let replaced = crossing::reduce_crossings(graph, &mut reduced, weights, 4);
    assert!(replaced > 0, "the case must change a route");

    let ports: Value = ports
        .iter()
        .map(|(x, y)| json!({ "point": { "x": x, "y": y } }))
        .collect();
    cases.add(
        "reduceCrossings",
        &json!([{ "obstacles": [], "ports": ports }, output::polylines(&routes)]),
        &reduced.iter().map(output::route).collect(),
    );
}

/// The functions that only look at points.
fn measures(cases: &mut Cases, routing: &global::Routing, nudged: &nudge::Nudged) {
    let json = json!(output::polylines(&nudged.routes));
    let found: Value = crossing::iter_points(&nudged.routes)
        .map(|c| output::crossing(&c))
        .collect();
    cases.add("crossingPoints", &json!([json]), &found);
    cases.add(
        "minParallelSeparation",
        &json!([json]),
        &json!(check::min_parallel_separation(&nudged.routes).expect("parallel segments")),
    );

    let routes: Value = routing
        .routes
        .iter()
        .map(|r| json!(output::points(&r.points)))
        .collect();
    let region = Rect::new(50, 0, 70, 120);
    let region_json = json!({ "x": 50, "y": 0, "width": 20, "height": 120 });
    cases.add(
        "invalidatedBy",
        &json!([routes, region_json]),
        &json!(incremental::invalidated_by(&routing.routes, region)),
    );
    let weights = connector_routing::Weights {
        length: 1,
        bend: 10,
    };
    cases.add(
        "mayImprove",
        &json!([routes, region_json]),
        &json!(incremental::may_improve(&routing.routes, region, weights)),
    );
}

/// The trees of two nets.
fn hyperedges(cases: &mut Cases, fixture: &Fixture) {
    let scene = &fixture.scene;
    let ids: Vec<PortId> = scene.ports().map(|(id, _)| id).collect();
    let nets = [vec![0, 5, 6], vec![2, 7, 9, 11]];
    for (heuristic, improve, options) in [
        (hyperedge::Heuristic::Interleaved, true, json!({})),
        (
            hyperedge::Heuristic::Sequential,
            false,
            json!({ "heuristic": "sequential", "improve": false }),
        ),
    ] {
        let trees: Vec<hyperedge::Tree> = nets
            .iter()
            .map(|net| {
                let ports: Vec<PortId> = net.iter().map(|&i: &usize| ids[i]).collect();
                hyperedge::route_with(scene, &ports, Objective::default(), heuristic, improve)
                    .expect("a tree")
            })
            .collect();
        let edges: Vec<_> = trees.iter().map(|tree| tree.net.clone()).collect();
        let (segments, separation) = nudge::nudge_nets(
            scene.graph(),
            &scene.rects(),
            &edges,
            &nudge::Config::default(),
        );
        let trees: Vec<Value> = trees
            .iter()
            .zip(&segments)
            .map(|(tree, segments)| output::tree(segments, tree.length, tree.bends))
            .collect();
        cases.add(
            "routeHyperedges",
            &json!([fixture.json, nets, options]),
            &output::hyperedges(&trees, separation),
        );
    }
}

/// The routes at any angle.
fn sleeves(cases: &mut Cases) {
    let pairs = [
        (Point::new(-5, -5), Point::new(210, 110)),
        (Point::new(60, 50), Point::new(130, 12)),
        (Point::new(-5, -5), Point::new(130, 12)),
    ];
    let ends: Vec<Point> = pairs.iter().flat_map(|&(a, b)| [a, b]).collect();
    let router = SleeveRouter::new(&boxes(), &ends, 10).expect("a triangulation");
    let pairs_json: Value = pairs
        .iter()
        .map(|&(a, b)| json!(output::points(&[a, b])))
        .collect();
    cases.add(
        "sleeveRoutes",
        &json!([boxes_json(), pairs_json]),
        &json!(output::optional_polylines(&router.route_all(&pairs))),
    );
}

/// Prints all cases.
fn main() {
    let mut cases = Cases::default();
    let fixture = Fixture::new();
    drawing(&mut cases);
    single(&mut cases, &fixture);
    together(&mut cases, &fixture);
    reduction(&mut cases);
    hyperedges(&mut cases, &fixture);
    sleeves(&mut cases);

    println!("{}", Value::from(cases.0));
}
