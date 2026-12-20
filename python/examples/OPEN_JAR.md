# Open a jar, then celebrate

Keep `flex_arm.urdf` loaded. Pause the existing choreography, choose
`open_jar.json` under **Choose JSON**, and click **Run editor**.

The arm reaches over an imagined jar, points its gripper downward, lowers onto
the lid, and closes its fingers. It twists, briefly backs off as if the lid is
stubborn, then twists farther and lifts the lid. It moves aside, releases the
lid, closes its gripper, and curls into a biceps flex held for 2.5 seconds. Finally it
returns home and repeats.

The robot description is unchanged. The jar and lid are mimed; no extra objects
or physics are needed. During twisting, the arm holds its position and the
`wrist_roll` joint rotates the gripper around a vertical axis.

Use a side view to see the lowering/lifting motion, and leave the orange fingers
visible to see the grip and release. Uncheck **Skeleton** for a cleaner recording.
Each full performance takes roughly a minute with the current servo speeds.

To customize, change `hold_seconds` for pauses or the wrist-roll targets for
twisting. The `make_fist` and `biceps_flex` states define the celebration. Omit `on_arrival` from `biceps_flex` if you want it to finish
there instead of looping.

After editing a file, choose it again and click **Run editor**. Refreshing the
page does not replace the FSM table already running in the demo. The corrected
table has 13 states and ends with `make_fist` → `biceps_flex` → `home`; there are
no fist-pump states. The simplified arm uses boxes for its links and orange spheres at its joints.
For the celebration, `make_fist` extends the upper arm horizontally, then
`biceps_flex` bends the elbow to 2.05 radians so the forearm curls up and back
toward the shoulder. The pose holds for 2.5 seconds before returning home.

The URDF uses the same compact style and three colors as `demo_arm.urdf`.
Decorative disc links have been removed; all nine moving joints, lengths, axes,
limits, and servo speeds are preserved, so the choreography needs no changes.
