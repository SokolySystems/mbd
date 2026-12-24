//! Equal shares among holders that cannot all give the same.

use alloc::vec::Vec;

/// Divides `amount` among holders that have room for at most `rooms` each: in equal
/// shares, and what one holder has no room for goes in equal shares to the others.
///
/// Returns each holder's share in the order of `rooms`, and the place of the holder with
/// the most room among those that got a share. Whoever collects the shares collects from
/// that holder last and takes what is then still missing, so that the sum is `amount`
/// and not `amount` less the rounding of the shares. When the rooms together are
/// smaller than `amount`, every holder's share is its room.
pub(super) fn share_equally(rooms: &[f64], amount: f64) -> (Vec<f64>, Option<usize>) {
    let mut by_room: Vec<(usize, f64)> = rooms.iter().copied().enumerate().collect();
    by_room.sort_by(|a, b| a.1.total_cmp(&b.1));
    let mut shares = alloc::vec![0.0; rooms.len()];
    let mut left = amount;
    let mut last = None;
    for (served, &(place, room)) in by_room.iter().enumerate() {
        if left <= 0.0 {
            break;
        }
        let sharers = (rooms.len() - served) as f64;
        let share = room.min(left / sharers).max(0.0);
        if let Some(slot) = shares.get_mut(place) {
            *slot = share;
        }
        left -= share;
        if share > 0.0 {
            last = Some(place);
        }
    }
    (shares, last)
}
