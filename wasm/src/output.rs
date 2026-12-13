//! The JSON forms of the results.

use connector_routing::check::Violation;
use connector_routing::crossing::Crossing;
use connector_routing::global::Routing;
use connector_routing::nudge::Nudged;
use connector_routing::pareto::ParetoRoute;
use connector_routing::pipeline::{Drawing, GraphKind};
use connector_routing::{Point, Port, Route};
use serde_json::{Value, json};

use crate::input::{PointJson, PortJson, RectJson};

/// The points of a route.
#[must_use]
pub fn points(route: &[Point]) -> Vec<PointJson> {
    route.iter().copied().map(PointJson::from).collect()
}

/// The points of several routes.
#[must_use]
pub fn polylines(routes: &[Vec<Point>]) -> Vec<Vec<PointJson>> {
    routes.iter().map(|route| points(route)).collect()
}

/// A route on the visibility graph, with what it costs.
#[must_use]
pub fn route(route: &Route) -> Value {
    json!({
        "points": points(&route.points),
        "length": route.length,
        "bends": route.bends,
    })
}

/// The result of routing all connectors together.
#[must_use]
pub fn routing(routing: &Routing) -> Value {
    json!({
        "routes": routing.routes.iter().map(route).collect::<Vec<_>>(),
        "iterations": routing.iterations,
        "overuse": routing.overuse,
        "crossings": routing.crossings,
    })
}

/// Adds the field `separation` to `output` if segments had to be separated.
fn with_separation(mut output: Value, separation: Option<u32>) -> Value {
    if let Some(separation) = separation {
        output["separation"] = json!(separation);
    }

    output
}

/// Separated routes.
#[must_use]
pub fn nudged(nudged: &Nudged) -> Value {
    let output = json!({
        "routes": polylines(&nudged.routes),
        "overlaps": nudged.overlaps,
    });

    with_separation(output, nudged.separation)
}

/// The ports of every edge.
#[must_use]
pub fn ports(ports: &[(Port, Port)]) -> Vec<Value> {
    ports
        .iter()
        .map(|&(source, target)| {
            json!({ "source": PortJson::from(source), "target": PortJson::from(target) })
        })
        .collect()
}

/// A finished drawing.
#[must_use]
pub fn drawing(drawing: &Drawing) -> Value {
    let boxes: Vec<RectJson> = drawing.boxes.iter().copied().map(RectJson::from).collect();
    let graph = match drawing.graph {
        GraphKind::Visibility => "visibility",
        GraphKind::Channels => "channels",
    };
    let output = json!({
        "routes": polylines(&drawing.routes),
        "ports": ports(&drawing.ports),
        "boxes": boxes,
        "crossings": drawing.crossings,
        "overuse": drawing.overuse,
        "graph": graph,
        "full": drawing.full,
    });

    with_separation(output, drawing.separation)
}

/// The Pareto-optimal routes of one connector.
#[must_use]
pub fn front(front: &[ParetoRoute]) -> Vec<Value> {
    front
        .iter()
        .map(|optimum| {
            let mut output = route(&optimum.route);
            output["crossings"] = json!(optimum.cost[2]);

            output
        })
        .collect()
}

/// A tree that connects the ports of a hyperedge, as its separated segments.
#[must_use]
pub fn tree(segments: &[(Point, Point)], length: u64, bends: u32) -> Value {
    let segments: Vec<_> = segments
        .iter()
        .map(|&(a, b)| [PointJson::from(a), PointJson::from(b)])
        .collect();

    json!({ "segments": segments, "length": length, "bends": bends })
}

/// The trees of all hyperedges.
#[must_use]
pub fn hyperedges(trees: &[Value], separation: Option<u32>) -> Value {
    with_separation(json!({ "trees": trees }), separation)
}

/// Any-angle routes, `null` where there is none.
#[must_use]
pub fn optional_polylines(routes: &[Option<Vec<Point>>]) -> Vec<Option<Vec<PointJson>>> {
    routes.iter().map(|r| r.as_deref().map(points)).collect()
}

/// A point where two routes cross.
#[must_use]
pub fn crossing(crossing: &Crossing) -> Value {
    let side = |(route, segment): (usize, usize)| json!({ "route": route, "segment": segment });

    json!({
        "at": PointJson::from(crossing.at),
        "horizontal": side(crossing.horizontal),
        "vertical": side(crossing.vertical),
    })
}

/// What is wrong with a route.
#[must_use]
pub fn violation(violation: Violation) -> Value {
    match violation {
        Violation::Empty => json!({ "type": "empty" }),
        Violation::NotOrthogonal { segment } => {
            json!({ "type": "notOrthogonal", "segment": segment })
        }
        Violation::EntersObstacle { segment, obstacle } => {
            json!({ "type": "entersObstacle", "segment": segment, "obstacle": obstacle })
        }
    }
}
