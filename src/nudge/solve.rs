//! An exact solver for the separation constraints of one pass, without linear
//! programming.
//!
//! Every constraint is a difference constraint `x_r - x_l >= gap`, and every constraint
//! points forward in the scan order, so the constraint graph is acyclic: the leftmost
//! feasible positions follow in one forward pass (longest paths), the rightmost in one
//! backward pass. Per independent component of movable segments, the solver finds the
//! largest common gap `t` by binary search on that feasibility test, then places each
//! segment between its extreme positions.

use alloc::collections::BTreeMap;
use alloc::vec::Vec;

use super::constraints::{Constraint, Item, Kind};

/// The lattice steps per unit when a component is refined ([`Problem::refine`]): fine
/// enough for chains of thousands of segments in a channel one unit wide, and small enough
/// that the largest gap (`u32::MAX`) summed over a chain stays inside `i64`.
const REFINEMENT: i64 = 1 << 12;

/// The inputs of one pass.
pub(crate) struct Problem<'a> {
    /// The constraints, all pointing forward in `order`.
    pub(crate) constraints: &'a [Constraint],
    /// The position of every non-movable item (obstacle sides, fixed segments, walls).
    pub(crate) constant: &'a dyn Fn(Item) -> i64,
    /// Whether segment `i` may move.
    pub(crate) movable: &'a [bool],
    /// The scan rank of every segment; constraints go from lower to higher rank.
    pub(crate) order: &'a [usize],
    /// The current position of every segment, used to place free-floating components.
    pub(crate) current: &'a [i64],
    /// The desired separation between segments.
    pub(crate) separation: i64,
    /// The largest gap to spread segments to in components bounded on both sides.
    pub(crate) max_separation: i64,
    /// Whether to project desired positions (VPSC) instead of spreading.
    pub(crate) project: bool,
    /// Whether each segment is the middle of a Z or S (its neighbours leave to opposite
    /// sides), whose desired position is the middle of its alley.
    pub(crate) zig: &'a [bool],
    /// Whether the coordinates are already scaled by [`REFINEMENT`].
    pub(crate) refined: bool,
}

/// The result of one pass.
pub(crate) struct Solution {
    /// The new position of every segment (unchanged for fixed ones).
    pub(crate) position: Vec<i64>,
    /// The smallest gap between segments achieved in any component with two or more
    /// constrained segments; `None` if there is no such component.
    pub(crate) separation: Option<i64>,
}

/// The other end of a constraint arc, resolved when its component is built.
#[derive(Debug, Clone, Copy)]
enum End {
    /// A movable segment, by its index in [`Component::members`].
    Member(usize),
    /// The position of an item that does not move.
    Fixed(i64),
}

impl End {
    /// The position of this end, with the members at `positions`.
    fn position(self, positions: &[i64]) -> i64 {
        match self {
            Self::Member(m) => positions[m],
            Self::Fixed(x) => x,
        }
    }
}

/// A constraint arc of one component: the other end and the kind.
type Arc = (End, Kind);

/// One independent component of movable segments. Everything per member is indexed like
/// `members`.
#[derive(Default)]
struct Component {
    /// Its segments in scan order.
    members: Vec<usize>,
    /// Incoming arcs per member.
    incoming: Vec<Vec<Arc>>,
    /// Outgoing arcs per member.
    outgoing: Vec<Vec<Arc>>,
    /// Whether it has a segment-to-segment constraint.
    has_pairs: bool,
}

/// Union-find root of `i`, with path halving.
fn root(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }

    i
}

impl Problem<'_> {
    /// Whether item `item` is a movable segment.
    fn is_var(&self, item: Item) -> Option<usize> {
        match item {
            Item::Segment(i) if self.movable[i] => Some(i),
            _ => None,
        }
    }

    /// Splits the movable segments into independent components.
    fn components(&self) -> Vec<Component> {
        let n = self.movable.len();
        let mut parent: Vec<usize> = (0..n).collect();
        for c in self.constraints {
            if let (Some(a), Some(b)) = (self.is_var(c.left), self.is_var(c.right)) {
                let (ra, rb) = (root(&mut parent, a), root(&mut parent, b));
                parent[ra] = rb;
            }
        }

        let mut by_root: BTreeMap<usize, Component> = BTreeMap::new();
        let mut members: Vec<usize> = (0..n).filter(|&i| self.movable[i]).collect();
        members.sort_by_key(|&i| self.order[i]);
        // The index of every movable segment within its component.
        let mut index = alloc::vec![0; n];
        for i in members {
            let comp = by_root.entry(root(&mut parent, i)).or_default();
            index[i] = comp.members.len();
            comp.members.push(i);
            comp.incoming.push(Vec::new());
            comp.outgoing.push(Vec::new());
        }

        let end = |item: Item| match self.is_var(item) {
            Some(i) => End::Member(index[i]),
            None => End::Fixed((self.constant)(item)),
        };
        for c in self.constraints {
            if let Some(b) = self.is_var(c.right) {
                let comp = by_root.get_mut(&root(&mut parent, b)).expect("component");
                comp.incoming[index[b]].push((end(c.left), c.kind));
                comp.has_pairs |= c.kind == Kind::Segments;
            }

            if let Some(a) = self.is_var(c.left) {
                let comp = by_root.get_mut(&root(&mut parent, a)).expect("component");
                comp.outgoing[index[a]].push((end(c.right), c.kind));
                comp.has_pairs |= c.kind == Kind::Segments;
            }
        }

        by_root.into_values().collect()
    }

    /// The gap of a constraint of `kind` for common gap `t`; obstacle gaps are `t` or,
    /// when `relaxed`, zero.
    fn gap(kind: Kind, t: i64, relaxed: bool) -> i64 {
        match kind {
            Kind::Segments | Kind::Boxes => t,
            Kind::Obstacle if !relaxed => t,
            Kind::Obstacle | Kind::Wall | Kind::Shape => 0,
        }
    }

    /// The leftmost feasible positions of `comp`'s members for gap `t`, or `None` if
    /// infeasible.
    fn lowest(comp: &Component, t: i64, relaxed: bool) -> Option<Vec<i64>> {
        let mut lo: Vec<i64> = Vec::with_capacity(comp.members.len());
        for (incoming, outgoing) in comp.incoming.iter().zip(&comp.outgoing) {
            let value = incoming
                .iter()
                .map(|&(from, kind)| from.position(&lo) + Self::gap(kind, t, relaxed))
                .max()
                .unwrap_or(i64::MIN);
            let blocked = outgoing.iter().any(|&(to, kind)| {
                matches!(to, End::Fixed(x) if value + Self::gap(kind, t, relaxed) > x)
            });
            if blocked {
                return None;
            }

            lo.push(value);
        }

        Some(lo)
    }

    /// The rightmost feasible positions of `comp`'s members for a feasible gap `t`.
    fn highest(comp: &Component, t: i64, relaxed: bool) -> Vec<i64> {
        let mut hi = alloc::vec![i64::MAX; comp.members.len()];
        for (m, outgoing) in comp.outgoing.iter().enumerate().rev() {
            for &(to, kind) in outgoing {
                hi[m] = hi[m].min(to.position(&hi) - Self::gap(kind, t, relaxed));
            }
        }

        hi
    }

    /// The largest `t` in `[0, cap]` that is feasible, if any.
    fn largest_gap(comp: &Component, cap: i64, relaxed: bool) -> Option<i64> {
        Self::lowest(comp, 0, relaxed)?;
        let (mut good, mut bad) = (0, cap + 1);
        while bad - good > 1 {
            let mid = good + (bad - good) / 2;
            if Self::lowest(comp, mid, relaxed).is_some() {
                good = mid;
            } else {
                bad = mid;
            }
        }

        Some(good)
    }

    /// Solves the pass.
    pub(crate) fn solve(&self) -> Solution {
        let mut position: Vec<i64> = self.current.to_vec();
        let mut separation: Option<i64> = None;
        let mut placed: BTreeMap<usize, i64> = BTreeMap::new();
        // Water-filling: each round gives every component its largest common gap; a
        // component held below its cap by a bottleneck places only the bottleneck's
        // segments and leaves the rest for the next round, where they get gaps of their
        // own. So one tight spot does not squeeze a whole bundle.
        loop {
            let movable: Vec<bool> = (0..self.movable.len())
                .map(|i| self.movable[i] && !placed.contains_key(&i))
                .collect();
            if !movable.iter().any(|&m| m) {
                break;
            }

            let constant = |item: Item| match item {
                Item::Segment(i) if placed.contains_key(&i) => placed[&i],
                _ => (self.constant)(item),
            };
            let round = Problem {
                movable: &movable,
                constant: &constant,
                ..*self
            };
            let finished = round.solve_round(&mut position, &mut separation);
            for v in finished {
                placed.insert(v, position[v]);
            }
        }

        Solution {
            position,
            separation,
        }
    }

    /// One water-filling round over all components; returns the segments it placed.
    fn solve_round(&self, position: &mut [i64], separation: &mut Option<i64>) -> Vec<usize> {
        let mut finished = Vec::new();
        for comp in self.components() {
            let (t, relaxed, cap) = self.choose_gap(&comp);
            if t == 0 && t < cap && comp.has_pairs && !self.refined {
                self.refine(&comp, position);
                *separation = Some(0);
                finished.extend(comp.members);
                continue;
            }

            if comp.has_pairs {
                *separation = Some(separation.map_or(t, |s: i64| s.min(t)));
            }

            let lo = Self::lowest(&comp, t, relaxed).expect("the chosen gap is feasible");
            let hi = Self::highest(&comp, t, relaxed);
            if t < cap && comp.has_pairs {
                // Place the bottleneck (the members with the least slack) and leave the
                // others for the next round.
                let slack = || lo.iter().zip(&hi).map(|(l, h)| h - l);
                let least = slack().min().unwrap_or(0);
                for ((&v, &l), s) in comp.members.iter().zip(&lo).zip(slack()) {
                    if s == least {
                        position[v] = l + s.div_euclid(2);
                        finished.push(v);
                    }
                }

                continue;
            }

            finished.extend(comp.members.iter().copied());
            self.place(&comp, (t, relaxed), (&lo, &hi), position);
        }

        finished
    }

    /// Places a component that has no room for a gap of one unit, by solving it on a
    /// lattice [`REFINEMENT`] times finer and rounding down.
    ///
    /// At gap zero every member ties for the least slack, so a single overfull chain would
    /// stack the whole component on one line. On the finer lattice that chain gets a gap
    /// below one unit, and the rest of the component keeps the room it has. Every gap is
    /// at least zero and every constant a whole unit, so rounding down keeps all
    /// constraints; only neighbours in chains longer than their channel is wide coincide.
    fn refine(&self, comp: &Component, position: &mut [i64]) {
        let mut movable = alloc::vec![false; self.movable.len()];
        for &v in &comp.members {
            movable[v] = true;
        }

        let current: Vec<i64> = self.current.iter().map(|c| c * REFINEMENT).collect();
        let fine = Problem {
            constant: &|item| (self.constant)(item) * REFINEMENT,
            movable: &movable,
            current: &current,
            separation: self.separation * REFINEMENT,
            max_separation: self.max_separation * REFINEMENT,
            refined: true,
            ..*self
        }
        .solve();

        for &v in &comp.members {
            position[v] = fine.position[v].div_euclid(REFINEMENT);
        }
    }

    /// Places a whole component at gap `t` between its extreme solutions `lo` and `hi`.
    fn place(
        &self,
        comp: &Component,
        gap: (i64, bool),
        (lo, hi): (&[i64], &[i64]),
        position: &mut [i64],
    ) {
        let anchored_low = Self::anchored(comp, true);
        let anchored_high = Self::anchored(comp, false);
        if self.project {
            self.project_component(comp, gap, (lo, hi), anchored_low && anchored_high, position);
            return;
        }

        for ((&v, &l), &h) in comp.members.iter().zip(lo).zip(hi) {
            // Bounded on both sides: centred. Open on one side: packed against the
            // anchored side (routes outside the scene hug it). Free: placed below.
            position[v] = match (anchored_low, anchored_high) {
                (true, true) => (l + h).div_euclid(2),
                (false, true) => h,
                _ => l,
            };
        }

        if !anchored_low && !anchored_high {
            self.float(comp, lo, hi, position);
        }
    }

    /// Places a component by least-squares projection of its desired positions (Wybrow
    /// et al. 2009, section 5.2): the middle of the alley for the middle segment of a Z
    /// (when the component is bounded on both sides), the current position otherwise.
    /// The rounded projection is repaired into `[lo, hi]` in scan order, which keeps
    /// every constraint.
    fn project_component(
        &self,
        comp: &Component,
        (t, relaxed): (i64, bool),
        (lo, hi): (&[i64], &[i64]),
        bounded: bool,
        position: &mut [i64],
    ) {
        // Nodes: the members, then the distinct fixed positions.
        let mut desired: Vec<Option<i64>> = Vec::with_capacity(comp.members.len());
        for ((&v, &l), &h) in comp.members.iter().zip(lo).zip(hi) {
            desired.push(Some(if bounded && self.zig[v] {
                (l + h).div_euclid(2)
            } else {
                self.current[v]
            }));
        }

        let mut fixed = alloc::vec![0; desired.len()];
        let mut fixed_nodes: BTreeMap<i64, usize> = BTreeMap::new();
        let mut node = |end: End| match end {
            End::Member(m) => m,
            End::Fixed(x) => *fixed_nodes.entry(x).or_insert_with(|| {
                desired.push(None);
                fixed.push(x);
                fixed.len() - 1
            }),
        };
        let mut arcs = Vec::new();
        for m in 0..comp.members.len() {
            for &(from, kind) in &comp.incoming[m] {
                arcs.push(super::vpsc::Arc {
                    left: node(from),
                    right: m,
                    gap: Self::gap(kind, t, relaxed),
                });
            }

            for &(to, kind) in &comp.outgoing[m] {
                if matches!(to, End::Fixed(_)) {
                    arcs.push(super::vpsc::Arc {
                        left: m,
                        right: node(to),
                        gap: Self::gap(kind, t, relaxed),
                    });
                }
            }
        }

        let projected = super::vpsc::project(&desired, &fixed, &arcs);
        let mut placed: Vec<i64> = Vec::with_capacity(comp.members.len());
        for (m, &v) in comp.members.iter().enumerate() {
            let low = comp.incoming[m]
                .iter()
                .map(|&(from, kind)| from.position(&placed) + Self::gap(kind, t, relaxed))
                .fold(projected[m].max(lo[m]), i64::max);
            placed.push(low.min(hi[m]));
            position[v] = placed[m];
        }
    }

    /// Picks the common gap of a component, with the cap it was searched up to: the largest gap with obstacles kept at that
    /// gap too if it reaches the separation, else the largest gap with obstacles allowed
    /// to touch.
    fn choose_gap(&self, comp: &Component) -> (i64, bool, i64) {
        let bounded = Self::anchored(comp, true) && Self::anchored(comp, false);
        let cap = if bounded && !self.project {
            self.max_separation
        } else {
            self.separation
        };
        let strict = Self::largest_gap(comp, cap, false).unwrap_or(0);
        if strict >= self.separation.min(cap) {
            return (strict, false, cap);
        }

        let relaxed = Self::largest_gap(comp, cap, true).unwrap_or(0);
        if relaxed > strict {
            (relaxed, true, cap)
        } else {
            (strict, false, cap)
        }
    }

    /// Whether some member is constrained by an obstacle or a fixed segment on the low
    /// (`low = true`) or high side, so the component is anchored there.
    fn anchored(comp: &Component, low: bool) -> bool {
        let arcs = if low { &comp.incoming } else { &comp.outgoing };
        arcs.iter()
            .flatten()
            .any(|&(end, kind)| kind != Kind::Wall && matches!(end, End::Fixed(_)))
    }

    /// Places a component that only walls bound: the leftmost solution shifted as close
    /// to the current position of its first member as the slack allows.
    fn float(&self, comp: &Component, lo: &[i64], hi: &[i64], position: &mut [i64]) {
        let slack = lo.iter().zip(hi).map(|(l, h)| h - l).min().unwrap_or(0);
        let shift = (self.current[comp.members[0]] - lo[0]).clamp(0, slack.max(0));
        for (&v, &l) in comp.members.iter().zip(lo) {
            position[v] = l + shift;
        }
    }
}

#[cfg(test)]
mod tests {
    //! Overfull components on hand-made constraint chains.

    use super::*;

    /// The constraint that segment `left` lies before segment `right`.
    fn pair(left: usize, right: usize) -> Constraint {
        Constraint {
            left: Item::Segment(left),
            right: Item::Segment(right),
            kind: Kind::Segments,
        }
    }

    /// Solves a pass in which all `count` segments may move between obstacle sides at `low`
    /// and `high`, under `constraints` between them.
    fn solve_between(
        count: usize,
        (low, high): (i64, i64),
        mut constraints: Vec<Constraint>,
    ) -> Solution {
        for i in 0..count {
            constraints.push(Constraint {
                left: Item::ObstacleHigh(0),
                right: Item::Segment(i),
                kind: Kind::Obstacle,
            });
            constraints.push(Constraint {
                left: Item::Segment(i),
                right: Item::ObstacleLow(1),
                kind: Kind::Obstacle,
            });
        }

        Problem {
            constraints: &constraints,
            constant: &|item| {
                if item == Item::ObstacleLow(1) {
                    high
                } else {
                    low
                }
            },
            movable: &alloc::vec![true; count],
            order: &(0..count).collect::<Vec<_>>(),
            current: &alloc::vec![low; count],
            separation: 4,
            max_separation: 8,
            project: false,
            zig: &alloc::vec![false; count],
            refined: false,
        }
        .solve()
    }

    /// A chain of 60 segments in 40 units cannot keep a gap of one, but it uses the whole
    /// channel instead of stacking on its middle line: at most two segments share a line.
    #[test]
    fn overfull_chain_fills_the_channel() {
        let solution = solve_between(60, (0, 40), (1..60).map(|i| pair(i - 1, i)).collect());

        assert_eq!(solution.separation, Some(0));
        assert!(solution.position.is_sorted());
        assert!(solution.position.iter().all(|x| (0..=40).contains(x)));
        assert!(solution.position.windows(3).all(|w| w[0] < w[2]));
    }

    /// Rounding down keeps the constraints to both obstacle sides when the channel lies at
    /// negative coordinates, where truncation would round up.
    #[test]
    fn overfull_chain_stays_inside_a_channel_below_zero() {
        let chain = (1..60).map(|i| pair(i - 1, i)).collect();
        let solution = solve_between(60, (-57, -17), chain);

        assert!(solution.position.is_sorted());
        assert!(solution.position.iter().all(|x| (-57..=-17).contains(x)));
        assert!(solution.position.windows(3).all(|w| w[0] < w[2]));
    }

    /// A short chain that hangs on an overfull one keeps the room it has.
    #[test]
    fn overfull_chain_does_not_squeeze_its_neighbours() {
        let mut constraints: Vec<Constraint> = (1..60).map(|i| pair(i - 1, i)).collect();
        constraints.extend([pair(0, 60), pair(60, 61), pair(61, 62)]);
        let solution = solve_between(63, (0, 40), constraints);

        assert!(solution.position[60..].windows(2).all(|w| w[1] - w[0] >= 4));
    }
}
