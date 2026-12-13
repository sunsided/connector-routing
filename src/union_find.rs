//! The one union-find operation the solvers share.

/// Union-find root of `i`, with path halving.
pub(crate) fn find(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }

    i
}
