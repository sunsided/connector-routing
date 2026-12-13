//! Checks and measures of finished routes.

use connector_routing::{Point, Rect, Route, Weights, check, crossing, incremental};
use serde::Deserialize;
use wasm_bindgen::prelude::*;

use crate::bridge::{read, read_options, write};
use crate::input::{PointJson, RectJson, points, polylines, rects};
use crate::output;

/// Reads routes as plain points.
fn read_polylines(routes: &JsValue) -> Result<Vec<Vec<Point>>, JsValue> {
    Ok(polylines(&read::<Vec<Vec<PointJson>>>("routes", routes)?))
}

/// Reads one route as plain points.
fn read_polyline(route: &JsValue) -> Result<Vec<Point>, JsValue> {
    Ok(points(&read::<Vec<PointJson>>("route", route)?))
}

/// Reads a rectangle.
fn read_rect(name: &str, rect: &JsValue) -> Result<Rect, JsValue> {
    Ok(read::<RectJson>(name, rect)?.into())
}

/// Writes what is wrong with a route, `undefined` if nothing is.
fn write_check(result: Result<(), check::Violation>) -> Result<JsValue, JsValue> {
    match result {
        Ok(()) => Ok(JsValue::UNDEFINED),
        Err(violation) => write(&output::violation(violation)),
    }
}

/// See [`check::orthogonal`].
///
/// # Errors
///
/// Throws if an argument is invalid.
#[wasm_bindgen(js_name = checkOrthogonal, skip_typescript)]
pub fn check_orthogonal(route: &JsValue, obstacles: &JsValue) -> Result<JsValue, JsValue> {
    let obstacles = rects(&read::<Vec<RectJson>>("obstacles", obstacles)?);

    write_check(check::orthogonal(&read_polyline(route)?, &obstacles))
}

/// See [`check::polyline`].
///
/// # Errors
///
/// Throws if an argument is invalid.
#[wasm_bindgen(js_name = checkPolyline, skip_typescript)]
pub fn check_polyline(route: &JsValue, obstacles: &JsValue) -> Result<JsValue, JsValue> {
    let obstacles = rects(&read::<Vec<RectJson>>("obstacles", obstacles)?);

    write_check(check::polyline(&read_polyline(route)?, &obstacles))
}

/// See [`check::min_parallel_separation`].
///
/// # Errors
///
/// Throws if `routes` is invalid.
#[wasm_bindgen(js_name = minParallelSeparation, skip_typescript)]
pub fn min_parallel_separation(routes: &JsValue) -> Result<JsValue, JsValue> {
    check::min_parallel_separation(&read_polylines(routes)?)
        .map_or(Ok(JsValue::UNDEFINED), |separation| write(&separation))
}

/// See [`crossing::points`].
///
/// # Errors
///
/// Throws if `routes` is invalid.
#[wasm_bindgen(js_name = crossingPoints, skip_typescript)]
pub fn crossing_points(routes: &JsValue) -> Result<JsValue, JsValue> {
    let found: Vec<_> = crossing::iter_points(&read_polylines(routes)?)
        .map(|crossing| output::crossing(&crossing))
        .collect();

    write(&found)
}

/// See [`connector_routing::simplify`].
///
/// # Errors
///
/// Throws if `route` is invalid.
#[wasm_bindgen(skip_typescript)]
pub fn simplify(route: &JsValue) -> Result<JsValue, JsValue> {
    write(&output::points(&connector_routing::simplify(
        &read_polyline(route)?,
    )))
}

/// A route that is only its points and what follows from them.
fn measured(polyline: &[Point]) -> Route {
    let points = connector_routing::simplify(polyline);
    let length = points.windows(2).map(|w| w[0].manhattan(w[1])).sum();
    let bends = u32::try_from(points.len().saturating_sub(2)).expect("fewer than 2^32 bends");

    Route {
        vertices: Vec::new(),
        points,
        length,
        bends,
        cost: 0,
    }
}

/// Reads routes for the functions that only look at points, length and bends.
fn read_measured(routes: &JsValue) -> Result<Vec<Route>, JsValue> {
    Ok(read_polylines(routes)?
        .iter()
        .map(|polyline| measured(polyline))
        .collect())
}

/// See [`incremental::invalidated_by`].
///
/// # Errors
///
/// Throws if an argument is invalid.
#[wasm_bindgen(js_name = invalidatedBy, skip_typescript)]
pub fn invalidated_by(routes: &JsValue, rect: &JsValue) -> Result<JsValue, JsValue> {
    let routes = read_measured(routes)?;

    write(&incremental::invalidated_by(
        &routes,
        read_rect("rectangle", rect)?,
    ))
}

/// The weights of length and bends; the ones that `routeAll` uses if missing.
#[derive(Deserialize)]
#[serde(default, deny_unknown_fields)]
struct WeightOptions {
    /// The cost of one unit of length.
    length: u32,
    /// The cost of one bend.
    bend: u32,
}

impl Default for WeightOptions {
    fn default() -> Self {
        Self {
            length: 1,
            bend: 10,
        }
    }
}

/// See [`incremental::may_improve`].
///
/// # Errors
///
/// Throws if an argument is invalid.
#[wasm_bindgen(js_name = mayImprove, skip_typescript)]
pub fn may_improve(
    routes: &JsValue,
    region: &JsValue,
    weights: &JsValue,
) -> Result<JsValue, JsValue> {
    let routes = read_measured(routes)?;
    let region = read_rect("region", region)?;
    let weights: WeightOptions = read_options(weights)?;
    let weights = Weights {
        length: weights.length.into(),
        bend: weights.bend.into(),
    };

    write(&incremental::may_improve(&routes, region, weights))
}
