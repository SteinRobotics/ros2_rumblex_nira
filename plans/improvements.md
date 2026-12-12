# Simplify Nira sequences

Reviewed all 34 top-level sequences in `nira_brain/config/sequences/`.

## Implemented

- Use `hold_pose_s` in `bow`, `strike_a_pose`, `high_five`, and `take_photo`.
  Keep the zero velocity and hold together in `take_photo`.
- Emit the same action from Python's `hold()` and unchanged Stage cues.
  Regenerate `curious_look`, `dance_rock`, and `dance_metal`. Keep explicit
  movements for cues that also save a pose.
- Define `open_front_legs` and `closed_front_legs` once in `clap.yaml`.
  Keep timing and interpolation at each use.

## Deferred

Keep `look_left` and `look_right` separate. Snippets resolve their own variables.
Revisit parameterized includes or a generator recipe if another mirrored pair
needs them. Keep `inspect_left` separate because it turns only the head and
reports the lidar reading before returning.

## Verification

Compare expanded action groups, durations, targets, interpolation, and concurrent
actions. Holds use zero relative offsets and `sin_squared` interpolation. The old
`high_five` hold defaulted to linear interpolation between identical endpoints.
Run the sequence parser, generator, choreography, and motion tests to check
timing, planted feet, and restoration.
