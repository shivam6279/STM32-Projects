# G2 / G3 arcs (bed-scan snake without stopping at row ends)

## Why
The bed scan runs one G1 per row with M240 captures and stops at every row end (Y step = corner).
That costs ~0.55 s x 8 turns per scan. With a half-turn arc of radius = half the row spacing
(7.9 mm) joining row k's end to row k+1's start, the head never stops.

## Goals
- G2 (CW) / G3 (CCW) in the XY plane, joined to the G1 before and after at speed, like G1 E junctions.
- The rows keep their M240 captures, timed exactly on their own S-curves, including a row that
  starts at speed after a turn and a row whose end gets re-planned into a turn.
- M400 waits for the whole chain. Stops / faults / M112 behave as for any move.
- An echo per arc with the speed it gets, so the first test can be checked.

## Non-goals
- Captures during an arc (M240 pending + G2/G3 = error).
- Helix (Z or other axes in the G2 line), other planes (G18 / G19), corner blending of G1s.

## Approaches
1. Per-axis U-turn (X reverses while Y steps, each on its own S-curve). Fastest, smoothest, but
   the path isn't a circle. Not picked.
2. **True G2 / G3 arcs (picked by the user).** Path speed through the arc is capped by the
   centripetal limit v^2 / r <= accel.
3. Blending short G1 polylines. Ruled out: the junction speed-jump limit makes it crawl.

## Design
**Syntax**: `G2|G3 X<end> Y<end> I<dx> J<dy> [F<mm/min>] [E<exit mm/s>]`, or `R<radius>` instead
of I/J (R > 0 = the shorter arc, R < 0 = the longer one, like Marlin). I/J are the centre relative
to the start, always (G90 / G91 only change X / Y). X / Y missing = full circle. F modal like G1.
E like G1: the next G1 / G2 / G3 can run into it at that speed.

**Path**: centre from I/J (or R), radius from the start point. The end radius may differ from the
start radius by step rounding; the radius blends linearly between them so the arc ends exactly on
the target steps. Mismatch over 0.05 mm (or 0.5 %) = error, nothing moves.

**Speed**: one S-curve along the arc length, exactly like a line (same v / a / j, F, M204, step-rate
limits). On top: v^2 / r <= the path acceleration (M204, else the lowest X / Y a_max). The
centripetal acceleration starts as a step at the arc's start (not jerk limited), like any
trapezoid planner. If that shakes the machine, the cap can be lowered by a setting later.

**Step segments**: the step generator only plays cubics with a fixed DIR. Each arc is cut into
pieces at the S-curve's phase boundaries, every <= ~20-40 deg (chosen from r so the cubic is off
the circle by < 0.005 mm), and where X or Y reverses (rounded to a tick, the axis is at rest there).
Each piece per axis is the cubic matching position and speed at both ends (Hermite). Step counts
are tracked exactly as the fill counts them, so the arc ends on the target steps. At most 24
pieces per arc.

**Junctions**: a move keeps its direction at the start and at the end (the tangent for an arc,
the line direction for a line). The existing corner test / speed-jump limit compares the last
move's end direction with the new one's start direction, so line -> arc -> line joins at speed
when the tangents match (they do for the snake). An arc's re-planned end (the next move joins it)
regenerates its pieces from the re-plan point. Room in the step queues is counted exactly
(segments taken back by the junction are freed first), since an arc uses more than 7 segments.
Junction counters (M820) count arcs too.

**Echo** after each G2 / G3 is queued: `echo:Arc r:7.925 180.0deg 24.90mm limit:105.3mm/s in:105.3mm/s`
(in = speed it starts at, 0 = from rest). The speed out shows up in M820 once the next move comes.

**Tests (host)**: arc pieces on the host fill: position off the circle, steps end on target,
reversal inside an arc, line -> arc -> line at speed with captures on both rows, R form, bad input.

## Left to the builder
Piece-angle formula, the exact echo format, where the arc geometry code lives (app/arc.c).
