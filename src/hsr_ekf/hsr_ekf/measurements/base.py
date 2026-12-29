"""What the filter needs from a sensor."""


class Measurement:
    """One sensor. To add a sensor, subclass this in a new module; ekf.py does not change."""

    # Largest accepted NIS (squared distance from the prediction, in standard deviations).
    # Matches the 5.0 rejection thresholds in ekf.yaml.
    gate = 25.0

    def linearize(self, x, z, variance):
        """Compare reading z, with noise ``variance`` per axis, with state x.

        Returns y (reading minus prediction), H (dim x 12, the change of the prediction
        with the error state) and R (dim x dim, the reading's noise covariance).
        """
        raise NotImplementedError
