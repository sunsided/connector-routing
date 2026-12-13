//! The options of the functions. Unknown names are errors, so that a typo does not go
//! unnoticed; missing ones take the crate's defaults.

use connector_routing::pipeline::GraphKind;
use connector_routing::{Search, global, hyperedge, nudge, pipeline, polyline};
use serde::{Deserialize, Deserializer, de::Error as _};

/// The largest track distance: with it, thousands of segments side by side still stay
/// inside the coordinates that the crate can compute with.
const MAX_SEPARATION: u32 = 65_535;

/// Reads a separation and checks its range.
fn separation<'de, D: Deserializer<'de>>(deserializer: D) -> Result<u32, D::Error> {
    let value = u32::deserialize(deserializer)?;
    if value > MAX_SEPARATION {
        return Err(D::Error::custom(format!(
            "a separation must be at most {MAX_SEPARATION}, got {value}"
        )));
    }

    Ok(value)
}

/// [`connector_routing::Objective`] for serde.
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub enum Objective {
    /// The shortest route, then the fewest bends.
    #[default]
    ShortestThenFewestBends,
    /// The fewest bends, then the shortest route.
    FewestBendsThenShortest,
    /// A weighted sum.
    Weighted {
        /// The cost of one unit of length.
        length: u32,
        /// The cost of one bend.
        bend: u32,
    },
}

impl From<Objective> for connector_routing::Objective {
    fn from(objective: Objective) -> Self {
        match objective {
            Objective::ShortestThenFewestBends => Self::ShortestThenFewestBends,
            Objective::FewestBendsThenShortest => Self::FewestBendsThenShortest,
            Objective::Weighted { length, bend } => Self::Weighted {
                length: length.into(),
                bend: bend.into(),
            },
        }
    }
}

/// [`Search`] for serde.
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[serde(rename_all = "camelCase")]
enum SearchOption {
    /// [`Search::Ovg`].
    #[default]
    Visibility,
    /// [`Search::OneBend`].
    OneBend,
}

/// The options for a single route.
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct RouteOptions {
    /// What the route minimizes.
    pub objective: Objective,
    /// The search to use.
    search: SearchOption,
}

impl RouteOptions {
    /// The search to use.
    #[must_use]
    pub fn search(self) -> Search {
        match self.search {
            SearchOption::Visibility => Search::Ovg,
            SearchOption::OneBend => Search::OneBend,
        }
    }
}

/// [`global::Config`] for serde; missing fields keep its defaults.
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[serde(default, rename_all = "camelCase", deny_unknown_fields)]
pub struct RoutingOptions {
    /// See [`global::Config::objective`].
    objective: Option<Objective>,
    /// See [`global::Config::separation`].
    separation: Option<Separation>,
    /// See [`global::Config::crossing_penalty`].
    crossing_penalty: Option<u32>,
    /// See [`global::Config::max_iterations`].
    max_iterations: Option<u32>,
    /// See [`global::Config::history_increment`].
    history_increment: Option<u32>,
    /// See [`global::Config::initial_present`].
    initial_present: Option<u32>,
}

/// A checked distance between parallel segments.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(transparent)]
pub struct Separation(#[serde(deserialize_with = "separation")] pub u32);

impl From<RoutingOptions> for global::Config {
    fn from(options: RoutingOptions) -> Self {
        let base = Self::default();

        Self {
            objective: options.objective.map_or(base.objective, Into::into),
            separation: options.separation.map_or(base.separation, |s| s.0),
            crossing_penalty: options
                .crossing_penalty
                .map_or(base.crossing_penalty, Into::into),
            max_iterations: options.max_iterations.unwrap_or(base.max_iterations),
            history_increment: options
                .history_increment
                .map_or(base.history_increment, Into::into),
            initial_present: options
                .initial_present
                .map_or(base.initial_present, Into::into),
        }
    }
}

/// [`nudge::Placement`] for serde.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(rename_all = "camelCase")]
enum PlacementOption {
    /// [`nudge::Placement::Spread`].
    Spread,
    /// [`nudge::Placement::Project`].
    Project,
}

/// [`nudge::Config`] for serde; missing fields keep its defaults.
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[serde(default, rename_all = "camelCase", deny_unknown_fields)]
pub struct NudgingOptions {
    /// See [`nudge::Config::separation`].
    separation: Option<Separation>,
    /// See [`nudge::Config::max_separation`].
    max_separation: Option<u32>,
    /// See [`nudge::Config::placement`].
    placement: Option<PlacementOption>,
}

impl From<NudgingOptions> for nudge::Config {
    fn from(options: NudgingOptions) -> Self {
        let base = Self::default();

        Self {
            separation: options.separation.map_or(base.separation, |s| s.0),
            max_separation: options.max_separation.unwrap_or(base.max_separation),
            placement: match options.placement {
                Some(PlacementOption::Spread) => nudge::Placement::Spread,
                Some(PlacementOption::Project) => nudge::Placement::Project,
                None => base.placement,
            },
        }
    }
}

/// [`GraphKind`] for serde.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(rename_all = "camelCase")]
enum GraphOption {
    /// [`GraphKind::Visibility`].
    Visibility,
    /// [`GraphKind::Channels`].
    Channels,
}

/// [`pipeline::Config`] for serde; missing fields keep its defaults.
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[serde(default, rename_all = "camelCase", deny_unknown_fields)]
pub struct DrawOptions {
    /// See [`pipeline::Config::routing`].
    routing: RoutingOptions,
    /// See [`pipeline::Config::nudging`].
    nudging: NudgingOptions,
    /// See [`pipeline::Config::crossing_rounds`].
    crossing_rounds: Option<u32>,
    /// See [`pipeline::Config::graph`].
    graph: Option<GraphOption>,
    /// See [`pipeline::Config::full_nudging`].
    full_nudging: bool,
}

impl From<DrawOptions> for pipeline::Config {
    fn from(options: DrawOptions) -> Self {
        let base = Self::default();

        Self {
            routing: options.routing.into(),
            nudging: options.nudging.into(),
            crossing_rounds: options.crossing_rounds.unwrap_or(base.crossing_rounds),
            graph: match options.graph {
                Some(GraphOption::Visibility) => GraphKind::Visibility,
                Some(GraphOption::Channels) => GraphKind::Channels,
                None => base.graph,
            },
            full_nudging: options.full_nudging,
        }
    }
}

/// The options of the crossing reduction.
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[serde(default, rename_all = "camelCase", deny_unknown_fields)]
pub struct CrossingOptions {
    /// What the routes were minimized for.
    objective: Option<Objective>,
    /// The most rounds over all pairs of routes.
    max_rounds: Option<u32>,
}

impl CrossingOptions {
    /// What the routes were minimized for; like [`RoutingOptions`] if missing.
    #[must_use]
    pub fn objective(self) -> connector_routing::Objective {
        self.objective
            .map_or(global::Config::default().objective, Into::into)
    }

    /// The most rounds over all pairs of routes.
    #[must_use]
    pub fn max_rounds(self) -> u32 {
        self.max_rounds
            .unwrap_or(pipeline::Config::default().crossing_rounds)
    }
}

/// [`hyperedge::Heuristic`] for serde.
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[serde(rename_all = "camelCase")]
enum HeuristicOption {
    /// [`hyperedge::Heuristic::Sequential`].
    Sequential,
    /// [`hyperedge::Heuristic::Interleaved`].
    #[default]
    Interleaved,
}

/// The options for hyperedges.
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct HyperedgeOptions {
    /// What each tree minimizes.
    pub objective: Objective,
    /// How a tree is built.
    heuristic: HeuristicOption,
    /// Whether to shift segments where that makes a tree cheaper; `true` if missing.
    improve: Option<bool>,
    /// How the trees are separated.
    pub nudging: NudgingOptions,
}

impl HyperedgeOptions {
    /// How a tree is built.
    #[must_use]
    pub fn heuristic(self) -> hyperedge::Heuristic {
        match self.heuristic {
            HeuristicOption::Sequential => hyperedge::Heuristic::Sequential,
            HeuristicOption::Interleaved => hyperedge::Heuristic::Interleaved,
        }
    }

    /// Whether to shift segments where that makes a tree cheaper.
    #[must_use]
    pub fn improve(self) -> bool {
        self.improve.unwrap_or(true)
    }
}

/// [`polyline::Config`] for serde; missing fields keep its defaults.
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[serde(default, rename_all = "camelCase", deny_unknown_fields)]
pub struct PolylineOptions {
    /// See [`polyline::Config::segment_penalty`].
    segment_penalty: u32,
    /// See [`polyline::Config::angle_penalty`].
    angle_penalty: u32,
    /// See [`polyline::Config::crossing_penalty`].
    crossing_penalty: u32,
    /// See [`polyline::Config::hidden_region_pruning`].
    hidden_region_pruning: Option<bool>,
}

impl From<PolylineOptions> for polyline::Config {
    fn from(options: PolylineOptions) -> Self {
        Self {
            segment_penalty: options.segment_penalty.into(),
            angle_penalty: options.angle_penalty.into(),
            crossing_penalty: options.crossing_penalty.into(),
            hidden_region_pruning: options
                .hidden_region_pruning
                .unwrap_or(Self::default().hidden_region_pruning),
        }
    }
}

/// The options for sleeve routes.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SleeveOptions {
    /// How far the triangulated area reaches beyond the boxes and the end points.
    pub margin: u32,
}

impl Default for SleeveOptions {
    fn default() -> Self {
        Self { margin: 10 }
    }
}
