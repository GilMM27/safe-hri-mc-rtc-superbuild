# Persistent last-known human pose

Live tracking now keeps the last accepted human mesh and capsules at full
opacity during invalid observations, timeouts and an invalid first packet from
a restarted producer. Only accepted valid geometry advances the pose revision.
Before the first known pose the surface remains hidden.

Geometric display queries continue using the held human pose and current robot
state. The GUI marks the human HELD and the held overlay amber. This is separate
from controller validity: stale/invalid human motion still makes controller
snapshots unavailable and SSM/PFL pauses. Holding the scene does not turn an old
observation into fresh tracking or remove the controller's input checks.

Four live tests passed, including opaque held geometry, unchanged joints,
available display distances, invalid/session restart handling and expiry.
A controlled real-process test paused only the pose producer and automatically
resumed it. At source age 1.608 seconds, geometry revision
87 and root [1.35415, -0.158512, 1.10366] stayed unchanged;
display geometry measurements were available and controller snapshots were
unavailable. Live input resumed after the test. Evidence:
`hold-tests.log`, `hold-restart-test.log`, `hold-dropout-validation.json`.

The live SSM/PFL simulator remains running with the restored table, floor,
lighting and background. This change addresses model/display dropout;
measurement noise and deliberate controller pauses can still affect the
speed-limit plot.
