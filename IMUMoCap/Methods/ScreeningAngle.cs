// IMUMoCap/Methods/ScreeningAngle.cs
namespace IMUMoCap.Methods
{
    /// <summary>One angle-estimation screening page: the angle shown and what the participant reported.</summary>
    public sealed class AngleEstimate
    {
        public double ShownDeg { get; set; }
        public double EstimateDeg { get; set; }
        /// <summary>Perceived-slant gain g implied by this answer (null = the model can't explain it, or no AR config).</summary>
        public double? Gain { get; set; }
    }

    public static class ScreeningAngle
    {
        /// <summary>
        /// Perceived-slant gain g from one answer. The AR app draws the in-plane angle θd with
        /// tan θd = tan θ·cos t / cos(g0·t) (t = ground tilt, g0 = the gain it used); a viewer who takes the plane to be
        /// tilted by g·t perceives tan θp = tan θ·cos(g·t) / cos(g0·t), so cos(g·t) = tan θp·cos(g0·t) / tan θ.
        /// g = 0: judged by the on-screen angle (full compensation is right); g = 1: judged as on a real floor.
        /// Null when the answer is outside the model (e.g. larger than shown under full compensation), the angle is 0
        /// or there is no tilt. Signs are ignored (toe-in pages are negative on the wire).
        /// </summary>
        public static double? EstimateSlantGain(double shownDeg, double estimateDeg, double tiltDeg, double gainUsedByAr)
        {
            double shown = System.Math.Abs(shownDeg), est = System.Math.Abs(estimateDeg);
            if (tiltDeg <= 0 || shown < 1e-6 || shown >= 90 || est >= 90) return null;
            double t = tiltDeg * System.Math.PI / 180;
            double ratio = System.Math.Tan(est * System.Math.PI / 180) * System.Math.Cos(gainUsedByAr * t)
                           / System.Math.Tan(shown * System.Math.PI / 180);
            if (ratio > 1 + 1e-9 || ratio <= 0) return null;
            return System.Math.Acos(System.Math.Min(ratio, 1)) / t;
        }
    }
}
