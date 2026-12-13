//! The JSON forms of points, boxes, ports and scenes, and their checked Rust values.

use connector_routing::{
    Connector, DirSet, Direction, MAX_COORD, Point, Port, PortId, Rect, Route, Scene,
};
use serde::{Deserialize, Serialize};

/// A [`Point`] in its JSON form. Reading checks the range.
#[derive(Debug, Clone, Copy, Deserialize, Serialize)]
#[serde(try_from = "RawPoint")]
pub struct PointJson {
    /// The horizontal coordinate.
    x: i32,
    /// The vertical coordinate.
    y: i32,
}

/// The fields of a point before the range check.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawPoint {
    /// The horizontal coordinate.
    x: i32,
    /// The vertical coordinate.
    y: i32,
}

impl TryFrom<RawPoint> for PointJson {
    type Error = String;

    fn try_from(RawPoint { x, y }: RawPoint) -> Result<Self, String> {
        if !Point::new(x, y).is_in_range() {
            return Err(format!(
                "coordinates must lie between -{MAX_COORD} and {MAX_COORD}, got ({x}, {y})"
            ));
        }

        Ok(Self { x, y })
    }
}

impl From<PointJson> for Point {
    fn from(PointJson { x, y }: PointJson) -> Self {
        Self::new(x, y)
    }
}

impl From<Point> for PointJson {
    fn from(Point { x, y }: Point) -> Self {
        Self { x, y }
    }
}

/// The points of a route.
#[must_use]
pub fn points(route: &[PointJson]) -> Vec<Point> {
    route.iter().copied().map(Point::from).collect()
}

/// The points of several routes.
#[must_use]
pub fn polylines(routes: &[Vec<PointJson>]) -> Vec<Vec<Point>> {
    routes.iter().map(|route| points(route)).collect()
}

/// A [`Rect`] in its JSON form. Reading checks the size and the range.
#[derive(Debug, Clone, Copy, Deserialize, Serialize)]
#[serde(try_from = "RawRect")]
pub struct RectJson {
    /// The smallest horizontal coordinate.
    x: i32,
    /// The smallest vertical coordinate.
    y: i32,
    /// The extent along `x`, positive.
    width: i64,
    /// The extent along `y`, positive.
    height: i64,
}

/// The fields of a rectangle before the checks.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawRect {
    /// The smallest horizontal coordinate.
    x: i32,
    /// The smallest vertical coordinate.
    y: i32,
    /// The extent along `x`.
    width: i32,
    /// The extent along `y`.
    height: i32,
}

impl TryFrom<RawRect> for RectJson {
    type Error = String;

    fn try_from(raw: RawRect) -> Result<Self, String> {
        if raw.width <= 0 || raw.height <= 0 {
            return Err(format!(
                "a rectangle needs a positive width and height, got {} x {}",
                raw.width, raw.height
            ));
        }

        let corner = raw
            .x
            .checked_add(raw.width)
            .zip(raw.y.checked_add(raw.height))
            .map(|(x, y)| Point::new(x, y));
        let in_range =
            Point::new(raw.x, raw.y).is_in_range() && corner.is_some_and(Point::is_in_range);
        if !in_range {
            return Err(format!(
                "coordinates must lie between -{MAX_COORD} and {MAX_COORD}, got a rectangle at ({}, {})",
                raw.x, raw.y
            ));
        }

        Ok(Self {
            x: raw.x,
            y: raw.y,
            width: raw.width.into(),
            height: raw.height.into(),
        })
    }
}

impl From<RectJson> for Rect {
    fn from(rect: RectJson) -> Self {
        let far = |low: i32, size: i64| {
            i32::try_from(i64::from(low) + size).expect("checked when the rectangle was read")
        };

        Self::new(
            rect.x,
            rect.y,
            far(rect.x, rect.width),
            far(rect.y, rect.height),
        )
    }
}

impl From<Rect> for RectJson {
    fn from(rect: Rect) -> Self {
        Self {
            x: rect.min.x,
            y: rect.min.y,
            width: i64::from(rect.max.x) - i64::from(rect.min.x),
            height: i64::from(rect.max.y) - i64::from(rect.min.y),
        }
    }
}

/// The rectangles of a list of boxes.
#[must_use]
pub fn rects(boxes: &[RectJson]) -> Vec<Rect> {
    boxes.iter().copied().map(Rect::from).collect()
}

/// A [`Direction`] by its axis and sign, which reads the same whether `y` grows down or up.
#[derive(Debug, Clone, Copy, Deserialize, Serialize)]
enum DirectionJson {
    /// [`Direction::Right`].
    #[serde(rename = "+x")]
    PlusX,
    /// [`Direction::Up`].
    #[serde(rename = "+y")]
    PlusY,
    /// [`Direction::Left`].
    #[serde(rename = "-x")]
    MinusX,
    /// [`Direction::Down`].
    #[serde(rename = "-y")]
    MinusY,
}

impl From<DirectionJson> for Direction {
    fn from(direction: DirectionJson) -> Self {
        match direction {
            DirectionJson::PlusX => Self::Right,
            DirectionJson::PlusY => Self::Up,
            DirectionJson::MinusX => Self::Left,
            DirectionJson::MinusY => Self::Down,
        }
    }
}

impl From<Direction> for DirectionJson {
    fn from(direction: Direction) -> Self {
        match direction {
            Direction::Right => Self::PlusX,
            Direction::Up => Self::PlusY,
            Direction::Left => Self::MinusX,
            Direction::Down => Self::MinusY,
        }
    }
}

/// A [`Port`] in its JSON form.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PortJson {
    /// Where the port is.
    point: PointJson,
    /// The directions in which a route may leave the port; every one if missing.
    directions: Option<Vec<DirectionJson>>,
}

impl From<PortJson> for Port {
    fn from(port: PortJson) -> Self {
        let directions = port.directions.map_or(DirSet::ALL, |list| {
            list.into_iter()
                .fold(DirSet::NONE, |set, d| set | Direction::from(d))
        });

        Self::new(port.point.into(), directions)
    }
}

impl From<Port> for PortJson {
    fn from(port: Port) -> Self {
        Self {
            point: port.point.into(),
            directions: Some(port.directions.iter().map(DirectionJson::from).collect()),
        }
    }
}

/// The boxes to avoid and the ports to connect.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SceneInput {
    /// The boxes that routes go around.
    obstacles: Vec<RectJson>,
    /// The points that routes start and end at.
    ports: Vec<PortJson>,
}

/// A connector between two ports of a scene, by their indices.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ConnectorInput {
    /// The index of the port the route starts at.
    source: usize,
    /// The index of the port the route ends at.
    target: usize,
}

/// A scene with its visibility graph, and its ports by index.
#[derive(Debug)]
pub struct CheckedScene {
    /// The scene.
    pub scene: Scene,
    /// The ids of the ports, in input order.
    ports: Vec<PortId>,
}

impl SceneInput {
    /// Builds the scene.
    ///
    /// # Errors
    ///
    /// Returns a message if a port allows no direction.
    pub fn check(self) -> Result<CheckedScene, String> {
        let ports = self.ports.into_iter().map(Port::from);
        let scene = Scene::build(rects(&self.obstacles), ports).map_err(|e| e.to_string())?;
        let ports = scene.ports().map(|(id, _)| id).collect();

        Ok(CheckedScene { scene, ports })
    }
}

impl CheckedScene {
    /// The port with index `index`.
    ///
    /// # Errors
    ///
    /// Returns a message if there is no such port.
    pub fn port(&self, index: usize) -> Result<PortId, String> {
        self.ports.get(index).copied().ok_or_else(|| {
            format!(
                "there is no port {index}; the scene has {}",
                self.ports.len()
            )
        })
    }

    /// The connector between two ports.
    ///
    /// # Errors
    ///
    /// Returns a message if one of the ports does not exist.
    pub fn connector(&self, connector: ConnectorInput) -> Result<Connector<PortId>, String> {
        Ok(Connector {
            source: self.port(connector.source)?,
            target: self.port(connector.target)?,
        })
    }

    /// The routes through `polylines` on the scene's visibility graph.
    ///
    /// # Errors
    ///
    /// Returns a message for a route that does not follow the graph, such as a nudged one.
    pub fn routes(&self, polylines: &[Vec<PointJson>]) -> Result<Vec<Route>, String> {
        polylines
            .iter()
            .enumerate()
            .map(|(i, route)| {
                Route::from_points(self.scene.graph(), &points(route), 0).ok_or_else(|| {
                    format!(
                        "route {i} does not follow the visibility graph of the scene; pass \
                         routes as routeAll returns them, before nudging"
                    )
                })
            })
            .collect()
    }
}

/// Checks that every edge connects two of `count` boxes.
///
/// # Errors
///
/// Returns a message that names the first edge that does not.
pub fn check_edges(edges: &[(usize, usize)], count: usize) -> Result<(), String> {
    match edges.iter().position(|&(a, b)| a.max(b) >= count) {
        Some(i) => Err(format!("edge {i} names a box outside 0..{count}")),
        None => Ok(()),
    }
}
