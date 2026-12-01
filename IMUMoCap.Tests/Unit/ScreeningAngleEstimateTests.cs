// IMUMoCap.Tests/Unit/ScreeningAngleEstimateTests.cs
using System;
using System.Collections.Generic;
using System.IO;
using System.Text.Json;
using IMUMoCap.Methods;
using Xunit;

namespace IMUMoCap.Tests.Unit
{
    /// <summary>
    /// 视觉筛查的角度估计页(2026-12-01):参与者说出看到的石头角度,由此估计感知倾斜增益 g,
    /// 用来检验 AR 的透视补偿(docs/study_design_ef_vs_if.md §3)。
    /// 模型:AR 画平面内角 θd,tan θd = tan θ·cos t / cos(g0·t)(t = 倾斜角,g0 = AR 当时用的 g);
    /// 参与者若按"倾斜 g·t"还原,感知角 tan θp = tan θd / cos t · cos(g·t) = tan θ·cos(g·t) / cos(g0·t)。
    /// </summary>
    public class ScreeningAngleEstimateTests : IDisposable
    {
        private readonly string _pid = "T_" + Guid.NewGuid().ToString("N")[..8];
        private string DataDir => Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "Data", $"P{_pid}");

        public void Dispose()
        {
            if (Directory.Exists(DataDir)) Directory.Delete(DataDir, recursive: true);
        }

        [Fact]
        public void Gain_IsZero_WhenTheEstimateEqualsTheShownAngle_UnderFullCompensation()
        {
            Assert.Equal(0.0, ScreeningAngle.EstimateSlantGain(10, 10, 55, 0)!.Value, 3);
        }

        [Fact]
        public void Gain_RecoversTheModelValue_FromASmallerEstimate()
        {
            // g = 0.5 at t = 55°, g0 = 0: tan θp = tan 10° · cos 27.5° → θp ≈ 8.92°
            double est = Math.Atan(Math.Tan(10 * Math.PI / 180) * Math.Cos(27.5 * Math.PI / 180)) * 180 / Math.PI;
            Assert.Equal(0.5, ScreeningAngle.EstimateSlantGain(10, est, 55, 0)!.Value, 3);
        }

        [Fact]
        public void Gain_AccountsForTheGainTheArAppAlreadyUsed()
        {
            // AR drew with g0 = 0.5; a participant whose g really is 0.5 reports the shown angle
            Assert.Equal(0.5, ScreeningAngle.EstimateSlantGain(10, 10, 55, 0.5)!.Value, 3);
        }

        [Fact]
        public void Gain_IsNull_WhenTheModelCannotExplainTheEstimate()
        {
            Assert.Null(ScreeningAngle.EstimateSlantGain(10, 12, 55, 0));   // larger than shown under full compensation
            Assert.Null(ScreeningAngle.EstimateSlantGain(10, 10, 0, 0));    // no tilt: nothing to estimate
            Assert.Null(ScreeningAngle.EstimateSlantGain(0, 0, 55, 0));     // 0° carries no information
        }

        [Fact]
        public void SaveScreeningResult_StoresEstimatesAndArConfig_InTheAttempt()
        {
            var est = new List<AngleEstimate> { new() { ShownDeg = 15, EstimateDeg = 14, Gain = 0.3 } };
            ExperimentRecorder.SaveScreeningResult(_pid, true, est, "{\"cmd\":\"arConfig\",\"groundTiltDeg\":55}");

            var rec = JsonSerializer.Deserialize<ScreeningRecord>(
                File.ReadAllText(Path.Combine(DataDir, $"P{_pid}_VisualScreening.json")))!;
            var a = Assert.Single(rec.Attempts);
            Assert.Equal("Pass", a.Result);
            var e = Assert.Single(a.AngleEstimates!);
            Assert.Equal(15, e.ShownDeg);
            Assert.Equal(14, e.EstimateDeg);
            Assert.Equal(0.3, e.Gain);
            Assert.Contains("groundTiltDeg", a.ArConfig);
        }

        [Fact]
        public void SaveScreeningResult_WithoutEstimates_StillWorks()
        {
            ExperimentRecorder.SaveScreeningResult(_pid, false);
            Assert.Equal("Fail", ExperimentRecorder.GetScreeningResult(_pid));
        }
    }
}
