//! Drawing edges between boxes, from the ports to the separated routes.

use connector_routing::{Rect, pipeline};
use wasm_bindgen::prelude::*;

use crate::bridge::{error, read, read_options, write};
use crate::input::{RectJson, check_edges, rects};
use crate::options::DrawOptions;
use crate::output;

/// Edges as pairs of box indices.
type Edges = Vec<(usize, usize)>;

/// Reads the boxes and the edges between them.
fn arguments(boxes: &JsValue, edges: &JsValue) -> Result<(Vec<Rect>, Edges), JsValue> {
    let boxes = rects(&read::<Vec<RectJson>>("boxes", boxes)?);
    let edges: Edges = read("edges", edges)?;
    check_edges(&edges, boxes.len()).map_err(error)?;

    Ok((boxes, edges))
}

/// See [`pipeline::draw`].
///
/// # Errors
///
/// Throws if an argument is invalid or an edge cannot be routed.
#[wasm_bindgen(skip_typescript)]
pub fn draw(boxes: &JsValue, edges: &JsValue, options: &JsValue) -> Result<JsValue, JsValue> {
    let (boxes, edges) = arguments(boxes, edges)?;
    let options: DrawOptions = read_options(options)?;
    let drawing = pipeline::draw(&boxes, &edges, &options.into()).map_err(error)?;

    write(&output::drawing(&drawing))
}

/// See [`pipeline::assign_ports`].
///
/// # Errors
///
/// Throws if an argument is invalid.
#[wasm_bindgen(js_name = assignPorts, skip_typescript)]
pub fn assign_ports(boxes: &JsValue, edges: &JsValue) -> Result<JsValue, JsValue> {
    let (boxes, edges) = arguments(boxes, edges)?;

    write(&output::ports(&pipeline::assign_ports(&boxes, &edges)))
}
