# Cable payload support in the simulator

Hanging masses are separate point bodies with gravity, drag, wake and ground/building/drone contacts.
The cable pulls only when attachment-to-ball separation exceeds its rest length. A diagonal cable can
be taut before the hub reaches an altitude equal to its length; the geometric separation is what matters.

The rigid aircraft model excludes hanging masses from mass, centre of gravity and inertia. The program isn't told of the
load: its hover throttle and integrators take it up.
