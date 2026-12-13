//! Orthogonal routes between the ports of a scene.

use connector_routing::{PortId, crossing, global, hyperedge};
use wasm_bindgen::prelude::*;

use crate::bridge::{error, read, read_options, write};
use crate::input::{CheckedScene, ConnectorInput, PointJson, SceneInput};
use crate::options::{
    CrossingOptions, HyperedgeOptions, NudgingOptions, RouteOptions, RoutingOptions, Separation,
};
use crate::output;

/// Reads a scene and builds its visibility graph.
fn read_scene(scene: &JsValue) -> Result<CheckedScene, JsValue> {
    read::<SceneInput>("scene", scene)?
        .check()
        .map_err(|message| error(format!("invalid scene: {message}")))
}

/// Reads routes and looks them up in the visibility graph of `scene`.
fn read_routes(
    scene: &CheckedScene,
    routes: &JsValue,
) -> Result<Vec<connector_routing::Route>, JsValue> {
    let routes: Vec<Vec<PointJson>> = read("routes", routes)?;

    scene.routes(&routes).map_err(error)
}

/// See [`connector_routing::route`].
///
/// # Errors
///
/// Throws if an argument is invalid or there is no route.
#[wasm_bindgen(skip_typescript)]
pub fn route(scene: &JsValue, connector: &JsValue, options: &JsValue) -> Result<JsValue, JsValue> {
    let scene = read_scene(scene)?;
    let ends = scene
        .connector(read::<ConnectorInput>("connector", connector)?)
        .map_err(error)?;
    let options: RouteOptions = read_options(options)?;
    let found = connector_routing::route(
        &scene.scene,
        ends.source,
        ends.target,
        options.objective.into(),
        options.search(),
    )
    .map_err(error)?;

    write(&output::route(&found))
}

/// See [`global::route_all`].
///
/// # Errors
///
/// Throws if an argument is invalid or a connector has no route.
#[wasm_bindgen(js_name = routeAll, skip_typescript)]
pub fn route_all(
    scene: &JsValue,
    connectors: &JsValue,
    options: &JsValue,
) -> Result<JsValue, JsValue> {
    let scene = read_scene(scene)?;
    let connectors = read::<Vec<ConnectorInput>>("connectors", connectors)?
        .into_iter()
        .map(|connector| scene.connector(connector))
        .collect::<Result<Vec<_>, _>>()
        .map_err(error)?;
    let options: RoutingOptions = read_options(options)?;
    let routing = global::route_all(&scene.scene, &connectors, &options.into()).map_err(error)?;

    write(&output::routing(&routing))
}

/// See [`global::overuse`].
///
/// # Errors
///
/// Throws if an argument is invalid.
#[wasm_bindgen(skip_typescript)]
pub fn overuse(
    scene: &JsValue,
    routes: &JsValue,
    separation: &JsValue,
) -> Result<JsValue, JsValue> {
    let scene = read_scene(scene)?;
    let routes = read_routes(&scene, routes)?;
    let Separation(separation) = read("separation", separation)?;

    write(&global::overuse(&scene.scene, &routes, separation))
}

/// See [`crossing::reduce_crossings`].
///
/// # Errors
///
/// Throws if an argument is invalid.
#[wasm_bindgen(js_name = reduceCrossings, skip_typescript)]
pub fn reduce_crossings(
    scene: &JsValue,
    routes: &JsValue,
    options: &JsValue,
) -> Result<JsValue, JsValue> {
    let scene = read_scene(scene)?;
    let mut routes = read_routes(&scene, routes)?;
    let options: CrossingOptions = read_options(options)?;
    let graph = scene.scene.graph();
    let weights = options.objective().weights(graph).map_err(error)?;
    crossing::reduce_crossings(graph, &mut routes, weights, options.max_rounds());

    write(&routes.iter().map(output::route).collect::<Vec<_>>())
}

/// See [`connector_routing::nudge::nudge`].
///
/// # Errors
///
/// Throws if an argument is invalid.
#[wasm_bindgen(skip_typescript)]
pub fn nudge(scene: &JsValue, routes: &JsValue, options: &JsValue) -> Result<JsValue, JsValue> {
    let scene = read_scene(scene)?;
    let routes = read_routes(&scene, routes)?;
    let options: NudgingOptions = read_options(options)?;
    let nudged = connector_routing::nudge::nudge(
        scene.scene.graph(),
        &scene.scene.rects(),
        &routes,
        &options.into(),
    );

    write(&output::nudged(&nudged))
}

/// See [`connector_routing::pareto::front`].
///
/// # Errors
///
/// Throws if an argument is invalid.
#[wasm_bindgen(js_name = paretoFront, skip_typescript)]
pub fn pareto_front(
    scene: &JsValue,
    connector: &JsValue,
    others: &JsValue,
) -> Result<JsValue, JsValue> {
    let scene = read_scene(scene)?;
    let ends = scene
        .connector(read::<ConnectorInput>("connector", connector)?)
        .map_err(error)?;
    let others = if others.is_undefined() {
        Vec::new()
    } else {
        read_routes(&scene, others)?
    };
    let front = connector_routing::pareto::front(&scene.scene, ends.source, ends.target, &others)
        .map_err(error)?;

    write(&output::front(&front))
}

/// See [`hyperedge::route_with`] and [`connector_routing::nudge::nudge_nets`].
///
/// # Errors
///
/// Throws if an argument is invalid or a net cannot be connected.
#[wasm_bindgen(js_name = routeHyperedges, skip_typescript)]
pub fn route_hyperedges(
    scene: &JsValue,
    nets: &JsValue,
    options: &JsValue,
) -> Result<JsValue, JsValue> {
    let scene = read_scene(scene)?;
    let nets: Vec<Vec<usize>> = read("nets", nets)?;
    let options: HyperedgeOptions = read_options(options)?;
    let trees = nets
        .iter()
        .enumerate()
        .map(|(i, net)| tree(&scene, net, options).map_err(|e| error(format!("net {i}: {e}"))))
        .collect::<Result<Vec<_>, _>>()?;

    let edges: Vec<_> = trees.iter().map(|tree| tree.net.clone()).collect();
    let (segments, separation) = connector_routing::nudge::nudge_nets(
        scene.scene.graph(),
        &scene.scene.rects(),
        &edges,
        &options.nudging.into(),
    );
    let trees: Vec<_> = trees
        .iter()
        .zip(&segments)
        .map(|(tree, segments)| output::tree(segments, tree.length, tree.bends))
        .collect();

    write(&output::hyperedges(&trees, separation))
}

/// The tree that connects the ports `net` of `scene`.
fn tree(
    scene: &CheckedScene,
    net: &[usize],
    options: HyperedgeOptions,
) -> Result<hyperedge::Tree, String> {
    let ports: Vec<PortId> = net
        .iter()
        .map(|&port| scene.port(port))
        .collect::<Result<_, _>>()?;

    hyperedge::route_with(
        &scene.scene,
        &ports,
        options.objective.into(),
        options.heuristic(),
        options.improve(),
    )
    .map_err(|e| match e {
        // The crate counts connectors here, and a net is always its first one.
        connector_routing::Error::NoRoute { .. } => "its ports are not connected".into(),
        other => other.to_string(),
    })
}
