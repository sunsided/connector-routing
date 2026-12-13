//! Routes with segments at any angle.

use connector_routing::ObstacleId;
use connector_routing::polyline::{self, Change, ConnectorId};
use connector_routing::sleeve::SleeveRouter;
use serde_json::{Value, json};
use wasm_bindgen::prelude::*;

use crate::bridge::{error, read, read_options, write};
use crate::input::{PointJson, RectJson, rects};
use crate::options::{PolylineOptions, SleeveOptions};
use crate::output;

/// The fixed-point scale of the costs of [`polyline::PolylineRouter`].
const COST_SCALE: f64 = 256.0;

/// See [`SleeveRouter`].
///
/// # Errors
///
/// Throws if an argument is invalid or two obstacles overlap.
#[wasm_bindgen(js_name = sleeveRoutes, skip_typescript)]
pub fn sleeve_routes(
    obstacles: &JsValue,
    pairs: &JsValue,
    options: &JsValue,
) -> Result<JsValue, JsValue> {
    let obstacles = rects(&read::<Vec<RectJson>>("obstacles", obstacles)?);
    let pairs: Vec<_> = read::<Vec<(PointJson, PointJson)>>("pairs", pairs)?
        .into_iter()
        .map(|(from, to)| (from.into(), to.into()))
        .collect();
    let options: SleeveOptions = read_options(options)?;
    let ends: Vec<_> = pairs.iter().flat_map(|&(from, to)| [from, to]).collect();
    let router = SleeveRouter::new(&obstacles, &ends, options.margin).map_err(error)?;

    write(&output::optional_polylines(&router.route_all(&pairs)))
}

/// See [`polyline::PolylineRouter`]. JavaScript names obstacles and connectors by the order
/// in which they were added.
#[wasm_bindgen(skip_typescript)]
#[derive(Debug)]
pub struct PolylineRouter {
    /// The router.
    router: polyline::PolylineRouter,
    /// Every obstacle ever added.
    obstacles: Vec<ObstacleId>,
    /// Every connector ever added, in ascending order.
    connectors: Vec<ConnectorId>,
}

impl PolylineRouter {
    /// The connector with the number `id`.
    fn connector(&self, id: usize) -> Result<ConnectorId, JsValue> {
        self.connectors
            .get(id)
            .copied()
            .ok_or_else(|| error(format!("there is no connector {id}")))
    }

    /// The numbers of `ids`.
    fn numbers(&self, ids: &[ConnectorId]) -> Vec<usize> {
        ids.iter()
            .filter_map(|id| self.connectors.binary_search(id).ok())
            .collect()
    }

    /// What a change of the obstacles did to the connectors.
    fn change(&self, change: &Change) -> Value {
        json!({
            "invalidated": self.numbers(&change.invalidated),
            "mayImprove": self.numbers(&change.may_improve),
        })
    }
}

#[wasm_bindgen]
impl PolylineRouter {
    /// See [`polyline::PolylineRouter::new`].
    ///
    /// # Errors
    ///
    /// Throws if the options are invalid.
    #[wasm_bindgen(constructor)]
    pub fn new(options: &JsValue) -> Result<Self, JsValue> {
        let options: PolylineOptions = read_options(options)?;

        Ok(Self {
            router: polyline::PolylineRouter::new(options.into()),
            obstacles: Vec::new(),
            connectors: Vec::new(),
        })
    }

    /// See [`polyline::PolylineRouter::add_obstacle`].
    ///
    /// # Errors
    ///
    /// Throws if the rectangle is invalid.
    #[wasm_bindgen(js_name = addObstacle)]
    pub fn add_obstacle(&mut self, rect: &JsValue) -> Result<JsValue, JsValue> {
        let rect: RectJson = read("rectangle", rect)?;
        let (id, change) = self.router.add_obstacle(rect.into()).map_err(error)?;
        self.obstacles.push(id);
        let mut output = self.change(&change);
        output["id"] = json!(self.obstacles.len() - 1);

        write(&output)
    }

    /// See [`polyline::PolylineRouter::remove_obstacle`].
    ///
    /// # Errors
    ///
    /// Throws if there is no such obstacle.
    #[wasm_bindgen(js_name = removeObstacle)]
    pub fn remove_obstacle(&mut self, id: usize) -> Result<JsValue, JsValue> {
        // The router knows which obstacles are gone; its error does not name the number.
        let missing = || error(format!("there is no obstacle {id}"));
        let obstacle = self.obstacles.get(id).ok_or_else(missing)?;
        let change = self
            .router
            .remove_obstacle(*obstacle)
            .map_err(|_| missing())?;

        write(&self.change(&change))
    }

    /// See [`polyline::PolylineRouter::add_connector`].
    ///
    /// # Errors
    ///
    /// Throws if a point is invalid or inside an obstacle.
    #[wasm_bindgen(js_name = addConnector)]
    pub fn add_connector(&mut self, source: &JsValue, target: &JsValue) -> Result<usize, JsValue> {
        let source: PointJson = read("source", source)?;
        let target: PointJson = read("target", target)?;
        let id = self
            .router
            .add_connector(source.into(), target.into())
            .map_err(error)?;
        self.connectors.push(id);

        Ok(self.connectors.len() - 1)
    }

    /// See [`polyline::PolylineRouter::remove_connector`].
    ///
    /// # Errors
    ///
    /// Throws if no connector ever had this number.
    #[wasm_bindgen(js_name = removeConnector)]
    pub fn remove_connector(&mut self, id: usize) -> Result<(), JsValue> {
        self.router.remove_connector(self.connector(id)?);

        Ok(())
    }

    /// See [`polyline::PolylineRouter::route`].
    ///
    /// # Errors
    ///
    /// Throws if no connector ever had this number.
    pub fn route(&self, id: usize) -> Result<JsValue, JsValue> {
        match self.router.route(self.connector(id)?) {
            Some(route) => write(&output::points(route)),
            None => Ok(JsValue::UNDEFINED),
        }
    }

    /// See [`polyline::PolylineRouter::reroute`].
    ///
    /// # Errors
    ///
    /// Throws if no connector ever had this number.
    pub fn reroute(&mut self, id: usize) -> Result<bool, JsValue> {
        let id = self.connector(id)?;

        Ok(self.router.reroute(id))
    }

    /// See [`polyline::PolylineRouter::cost`]; in coordinate units here.
    ///
    /// # Errors
    ///
    /// Throws if no connector ever had this number.
    pub fn cost(&self, id: usize) -> Result<Option<f64>, JsValue> {
        #[expect(
            clippy::cast_precision_loss,
            reason = "a cost that needs more than 53 bits is far beyond any drawing"
        )]
        let cost = self
            .router
            .cost(self.connector(id)?)
            .map(|cost| cost as f64 / COST_SCALE);

        Ok(cost)
    }
}
