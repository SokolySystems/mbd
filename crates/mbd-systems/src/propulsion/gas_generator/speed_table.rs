use mbd_airdata::PiecewiseLinear;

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
