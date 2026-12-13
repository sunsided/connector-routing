//! The arXiv 2309.01671 pipeline on random layouts: valid, separated drawings.

use connector_routing::{
    Direction, MAX_COORD, Point, Port, Rect, check, nudge, pipeline, simplify,
};
use proptest::prelude::*;

/// Whether `route` leaves `source` and enters `target` in directions the ports allow.
fn respects_ports(route: &[Point], source: &Port, target: &Port) -> bool {
    let route = simplify(route);
    let [first, second, ..] = route[..] else {
        return true;
    };
    let (last, before) = (route[route.len() - 1], route[route.len() - 2]);

    Direction::between(first, second).is_some_and(|d| source.directions.contains(d))
        && Direction::between(last, before).is_some_and(|d| target.directions.contains(d))
}

/// Every edge of the channel graph is an obstacle-free axis-parallel segment.
#[test]
fn channel_graph_edges_are_free() {
    let boxes: Vec<Rect> = (0..4)
        .flat_map(|i| (0..3).map(move |j| Rect::new(i * 60, j * 50, i * 60 + 24, j * 50 + 16)))
        .collect();
    let edges: Vec<(usize, usize)> = (0..boxes.len())
        .map(|i| (i, (i * 5 + 3) % boxes.len()))
        .filter(|(a, b)| a != b)
        .collect();
    let ports: Vec<_> = pipeline::assign_ports(&boxes, &edges)
        .into_iter()
        .flat_map(|(a, b)| [a, b])
        .collect();
    let graph = pipeline::channel_graph(&boxes, &ports, Rect::new(-40, -40, 260, 190));
    for (a, b) in graph.edges() {
        check::orthogonal(&[graph.point(a), graph.point(b)], &boxes).unwrap();
    }

    for p in &ports {
        assert!(graph.vertex_at(p.point).is_some(), "every port is a vertex");
    }

    let config = pipeline::Config {
        graph: pipeline::GraphKind::Channels,
        ..pipeline::Config::default()
    };
    let drawing = pipeline::draw(&boxes, &edges, &config).unwrap();
    assert_eq!(
        drawing.graph,
        pipeline::GraphKind::Channels,
        "this grid routes on channels"
    );
}

proptest! {
    #![proptest_config(crate::support::cases(24))]

    /// Boxes on a coarse grid with random edges (self-loops and multi-edges included):
    /// every route starts and ends at its ports, leaves and enters them outwards, and
    /// avoids every box.
    #[test]
    fn drawings_are_valid(
        cells in proptest::collection::btree_set((0_i32..6, 0_i32..6), 2..10),
        picks in proptest::collection::vec((any::<usize>(), any::<usize>()), 1..14),
    ) {
        let boxes: Vec<Rect> = cells.iter().map(|&(i, j)| Rect::new(i * 60, j * 60, i * 60 + 24, j * 60 + 16)).collect();
        let edges: Vec<(usize, usize)> = picks.iter().map(|&(a, b)| (a % boxes.len(), b % boxes.len())).collect();
        for graph in [pipeline::GraphKind::Visibility, pipeline::GraphKind::Channels] {
            let config = pipeline::Config { graph, ..pipeline::Config::default() };
            let drawing = pipeline::draw(&boxes, &edges, &config).unwrap();
            for (route, (s, t)) in drawing.routes.iter().zip(&drawing.ports) {
                check::orthogonal(route, &boxes).unwrap();
                prop_assert_eq!(route[0], s.point);
                prop_assert_eq!(*route.last().unwrap(), t.point);
                prop_assert!(respects_ports(route, s, t), "{:?} {:?} {:?}", route, s, t);
            }
        }
    }
}

proptest! {
    #![proptest_config(crate::support::cases(24))]

    /// Full nudging never shrinks a box, keeps boxes apart, keeps ports on their moved
    /// boxes, and routes clear of the moved boxes.
    #[test]
    fn full_nudging_is_valid(
        cells in proptest::collection::btree_set((0_i32..6, 0_i32..6), 2..10),
        picks in proptest::collection::vec((any::<usize>(), any::<usize>()), 1..12),
    ) {
        let boxes: Vec<Rect> = cells.iter().map(|&(i, j)| Rect::new(i * 60, j * 60, i * 60 + 24, j * 60 + 16)).collect();
        let edges: Vec<(usize, usize)> = picks.iter().map(|&(a, b)| (a % boxes.len(), b % boxes.len())).filter(|(a, b)| a != b).collect();
        prop_assume!(!edges.is_empty());
        let config = pipeline::Config { full_nudging: true, ..pipeline::Config::default() };
        let drawing = pipeline::draw(&boxes, &edges, &config).unwrap();
        if !drawing.full {
            return Ok(());
        }

        for (old, new) in boxes.iter().zip(&drawing.boxes) {
            prop_assert!(new.width() >= old.width() && new.height() >= old.height());
        }

        for (i, a) in drawing.boxes.iter().enumerate() {
            for b in &drawing.boxes[i + 1..] {
                prop_assert!(!a.interiors_overlap(b), "boxes stay apart");
            }
        }

        for route in &drawing.routes {
            check::orthogonal(route, &drawing.boxes).unwrap();
            for end in [route[0], *route.last().unwrap()] {
                prop_assert!(drawing.boxes.iter().any(|b| b.boundary_contains(end)), "ports stay on their boxes");
            }
        }
    }
}

/// Regression: crossing reduction took over sections that end in a port, and some of them
/// ran along the box side, so dense drawings had routes leaving their box sideways.
#[test]
fn dense_drawings_leave_and_enter_ports_outwards() {
    let boxes: Vec<Rect> = (0..16)
        .flat_map(|i| (0..12).map(move |j| Rect::new(i * 80, j * 80, i * 80 + 40, j * 80 + 24)))
        .collect();
    let mut state = 0x5eed_u64;
    let mut next = || {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        usize::try_from(state >> 33).unwrap() % boxes.len()
    };
    let edges: Vec<(usize, usize)> = (0..200).map(|_| (next(), next())).collect();

    let drawing = pipeline::draw(&boxes, &edges, &pipeline::Config::default()).unwrap();
    for (i, (route, (s, t))) in drawing.routes.iter().zip(&drawing.ports).enumerate() {
        assert!(
            respects_ports(route, s, t),
            "edge {i}: {route:?} {s:?} {t:?}"
        );
    }
}

/// Regression: after full nudging, `separation` was the gap of the constrained nudging
/// whose routes are not in the drawing (2 here, with the routes 4 apart).
#[test]
fn full_nudging_reports_its_own_separation() {
    let boxes = [
        Rect::new(0, 60, 28, 80),
        Rect::new(84, 42, 96, 70),
        Rect::new(42, 60, 78, 96),
        Rect::new(36, 24, 56, 52),
    ];
    let edges = [(3, 0), (0, 0), (3, 2), (2, 3), (1, 2)];
    let config = pipeline::Config {
        full_nudging: true,
        ..pipeline::Config::default()
    };
    let drawing = pipeline::draw(&boxes, &edges, &config).unwrap();
    assert!(drawing.full);
    assert_eq!(check::min_parallel_separation(&drawing.routes), Some(4));
    assert_eq!(drawing.separation, Some(4));
}

/// Regression: huge separations overflowed the frame margin of the channel graph, and
/// nudging moved segments beyond `i32` where no box is in the way.
#[test]
fn huge_separations_do_not_overflow() {
    let near = [
        Rect::new(0, 0, 20, 10),
        Rect::new(60, 40, 80, 50),
        Rect::new(60, -40, 80, -30),
    ];
    let far = [
        Rect::new(-MAX_COORD, -MAX_COORD, 20 - MAX_COORD, 10 - MAX_COORD),
        Rect::new(MAX_COORD - 20, MAX_COORD - 10, MAX_COORD, MAX_COORD),
        Rect::new(0, 0, 20, 10),
    ];
    let edges = [(0, 1), (0, 2), (1, 2), (0, 1)];
    for boxes in [near, far] {
        for separation in [1 << 20, 1 << 28, 1 << 30, u32::MAX] {
            for graph in [
                pipeline::GraphKind::Visibility,
                pipeline::GraphKind::Channels,
            ] {
                for full_nudging in [false, true] {
                    let config = pipeline::Config {
                        graph,
                        full_nudging,
                        nudging: nudge::Config {
                            separation,
                            max_separation: separation,
                            ..nudge::Config::default()
                        },
                        ..pipeline::Config::default()
                    };
                    let drawing = pipeline::draw(&boxes, &edges, &config).unwrap();
                    assert_eq!(drawing.graph, graph);
                    for route in &drawing.routes {
                        check::orthogonal(route, &drawing.boxes).unwrap();
                    }
                }
            }
        }
    }
}
