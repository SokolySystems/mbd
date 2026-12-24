use mbd_airdata::PiecewiseLinear;

use crate::error::SystemsError;

/// How steep the last segment of a table of drag or of sustaining fuel must be at least,
/// as a share of the slope of a line from rest to its last point.
///
/// This is what bounds a rotor above its tables. Take the torque that drives its shaft
/// over the drag of the last point, and the fuel it burns over the sustaining fuel of the
/// last point, and call the sum of the two `r`; a torque that loads the shaft counts as
/// none, because it does not grow with the drag. Along segments this steep or steeper a rotor
/// with `r` above one settles at no more than `1 + (r - 1) / LEAST_END_RISE` times the
/// speed of the last point, here `2 r - 1`: by then the drag has risen so far that the
/// torque and the turbine together no longer beat it.
///
/// A choice, not a measurement. Close to full speed drag and sustaining fuel rise faster
/// than the speed itself, a share above one, and even a table of two points, a little at
/// rest and the last one, comes to nearly one. Half refuses neither, and a tenth more fuel
/// than the last point takes ends within a fifth of its speed.
const LEAST_END_RISE: f64 = 0.5;

/// Reads a table of drag or of sustaining fuel at `speed_fraction`, inside its points
/// and beyond them.
///
/// Below its first point the table holds its first value. A line through its first two
/// points could cross zero before the rotor is at rest, and a drag below zero would
/// drive the rotor.
///
/// Above its last point the table goes on along its last segment. Drag and sustaining
/// fuel that stopped rising there would let any more torque or fuel speed the rotor up
/// without end. A table that does not rise there is refused before any step reads it;
/// read all the same, it holds its last value.
pub(super) fn read(table: &PiecewiseLinear, speed_fraction: f64) -> f64 {
    let held = table.eval(speed_fraction);
    let (_, last) = table.domain();
    let slope = last_slope(table);
    if speed_fraction > last && slope > 0.0 {
        held + slope * (speed_fraction - last)
    } else {
        held
    }
}

/// Slope of the last segment of `table`, per unit of speed fraction: zero for a table
/// of one point, which is flat.
pub(super) fn last_slope(table: &PiecewiseLinear) -> f64 {
    let mut from_the_end = table.points().iter().rev();
    match (from_the_end.next(), from_the_end.next()) {
        (Some(&(x1, y1)), Some(&(x0, y0))) => (y1 - y0) / (x1 - x0),
        _ => 0.0,
    }
}

/// Refuses the table of drag or of sustaining fuel called `name` if its last segment is
/// flatter than [`LEAST_END_RISE`] asks: nothing near its last point would then hold a
/// rotor that is given more than the last point takes.
pub(super) fn check_end(name: &'static str, table: &PiecewiseLinear) -> Result<(), SystemsError> {
    let (last_speed, last_value) = table.points().last().copied().unwrap_or((0.0, 0.0));
    let slope = last_slope(table);
    if slope * last_speed >= LEAST_END_RISE * last_value {
        return Ok(());
    }
    Err(SystemsError::InvalidConfig {
        detail: alloc::format!(
            "{name} ends too flat to hold the rotor above its last point: the last segment \
             rises by {slope} per unit of speed fraction to {last_value} at {last_speed}, less \
             than {LEAST_END_RISE} of the slope from rest to that point; add a point at a \
             higher speed"
        ),
    })
}
