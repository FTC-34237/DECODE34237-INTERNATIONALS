package org.firstinspires.ftc.teamcode.util;

import java.util.ArrayList;
import java.util.Collections;

/**
 * Interpolating Lookup Table.
 *
 * Usage:
 *   InterpLUT lut = new InterpLUT();
 *   lut.add(24, 1800);   // distance 24in -> 1800 RPM
 *   lut.add(72, 2600);
 *   lut.createLUT();     // call once after all points added
 *   double rpm = lut.get(50);  // interpolates between points
 */
public class InterpLUT {
    private final ArrayList<double[]> points = new ArrayList<>();
    private double[] keys;
    private double[] values;
    private boolean built = false;

    /** Add a data point (key = distance, value = RPM or hood angle). */
    public void add(double key, double value) {
        points.add(new double[]{key, value});
        built = false;
    }

    /**
     * Finalize the LUT. Must be called after all add() calls.
     * Sorts points by key so interpolation works correctly.
     */
    public void createLUT() {
        Collections.sort(points, (a, b) -> Double.compare(a[0], b[0]));
        keys = new double[points.size()];
        values = new double[points.size()];
        for (int i = 0; i < points.size(); i++) {
            keys[i] = points.get(i)[0];
            values[i] = points.get(i)[1];
        }
        built = true;
    }

    /**
     * Get interpolated value for a given key (distance).
     * Clamps to min/max if key is out of range.
     */
    public double get(double key) {
        if (!built || keys.length == 0) return 0;
        if (key <= keys[0]) return values[0];
        if (key >= keys[keys.length - 1]) return values[keys.length - 1];

        for (int i = 0; i < keys.length - 1; i++) {
            if (key >= keys[i] && key <= keys[i + 1]) {
                double t = (key - keys[i]) / (keys[i + 1] - keys[i]);
                return values[i] + t * (values[i + 1] - values[i]);
            }
        }
        return values[values.length - 1];
    }
}
