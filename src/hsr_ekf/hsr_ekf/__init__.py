"""Physics-based error-state EKF for the sub.

Conventions, shared by every module:
  * Frames: world ``odom`` and body ``base_link``, x forward, y left, z UP (REP-103).
    Fossen's textbook uses z down, so its restoring-force signs differ.
  * Attitude is a unit quaternion q = [x, y, z, w] (scalar-last, Hamilton, body to
    world): v_world = R(q) v_body. No Euler angles.
  * State x = [p, q, v, w], 13 numbers: world position, attitude, body velocity, body rate.
  * Error state dx = [dp, dtheta, dv, dw], 12 numbers. The attitude error is a
    body-frame rotation vector: q_true = q * Exp(dtheta).
  * nu = [v, w]; tau = [force, torque] about the body origin, body frame.
  * SI units. Thruster commands are in kgf and are converted in the ROS node.

Only node.py imports ROS. The derivation is in src/localization/DERIVATION.md.
"""
