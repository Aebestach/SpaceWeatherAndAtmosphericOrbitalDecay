using System;
using KSP.Localization;
using UnityEngine;

namespace SpaceWeatherAndAtmosphericOrbitalDecay
{
    public partial class OrbitalDecay
    {
        private int predictionFrame = -1;

        private struct PredictionInputs
        {
            public CelestialBody Body;
            public double Sma, Ecc, Mass, StormRate, StormMultiplier;
            public bool Storm;

            public double Pe => Sma * (1.0 - Ecc) - Body.Radius;
            public double Ap => Sma * (1.0 + Ecc) - Body.Radius;

            public bool Matches(PredictionInputs old)
            {
                // Compare with the last actual prediction, not the last UI refresh,
                // so a succession of small orbital changes also invalidates it.
                return ReferenceEquals(Body, old.Body) && Mass == old.Mass && Storm == old.Storm &&
                    Math.Abs(StormRate - old.StormRate) <= Math.Abs(old.StormRate) * 0.001 &&
                    Math.Abs(Pe - old.Pe) <= Body.atmosphereDepth * 0.001 &&
                    Math.Abs(Ap - old.Ap) <= old.Ap * 0.001;
            }
        }

        private void InvalidateDecayPredictions()
        {
            foreach (var row in vesselRows.Values)
                row.Pending = row.Predicted = default;
            uiCacheDirty = true;
        }

        private PredictionInputs GetPredictionInputs(Vessel v, bool storm, double stormRate, out bool natural)
        {
            natural = false;
            var settings = GetDecaySettings();
            if (!naturalDecayEnabled) settings.NaturalDecayMultiplier = 0.0;
            if (settings.NaturalDecayMultiplier <= 0.0 && stormRate == 0.0) return default;

            var input = new PredictionInputs
            {
                Body = v.mainBody,
                Sma = v.orbit.semiMajorAxis,
                Ecc = v.orbit.eccentricity,
                Mass = GetVesselMass(v),
                Storm = storm,
                StormRate = stormRate
            };
            var rates = AtmosphericDecayModel.EstimateDecayRates(
                input.Body, input.Sma, input.Ecc, input.Mass, settings, stormRate, out input.StormMultiplier);

            // Natural and storm drag share one quadrature. Apply the original
            // natural-only display threshold to the natural fraction of the rates.
            if (settings.NaturalDecayMultiplier > 0.0)
            {
                double threshold = 1e-12 * (1.0 + input.StormMultiplier / settings.NaturalDecayMultiplier);
                natural = Math.Abs(rates.DaDt) > threshold || Math.Abs(rates.DeDt) > threshold ||
                    Math.Abs(rates.PeriapsisDaDt) > threshold || Math.Abs(rates.ApoapsisDaDt) > threshold;
            }
            return rates.DaDt < 0.0 ? input : default;
        }

        private static void PreparePrediction(VesselDisplayState row, PredictionInputs input, bool inAtmosphere, float now)
        {
            if (input.Body == null)
            {
                row.Predicted = default;
                string status = Localizer.Format(inAtmosphere ? "#SWAOD_ReEntry" : "#SWAOD_NotAvailable");
                row.PeTimeText = row.ApTimeText = Localizer.Format("#SWAOD_DecayTime", status);
            }
            else if (!input.Matches(row.Predicted))
            {
                // Keep the queue position of a vessel already waiting for its first result.
                if (row.Pending.Body == null || row.Predicted.Body != null)
                    row.PredictionDue = now;
                row.Predicted = default;
                row.PeTimeText = row.ApTimeText = Localizer.Format("#SWAOD_DecayTime", "…");
            }
            row.Pending = input;
        }

        private void RefreshNextPrediction(float now, bool refreshedRows)
        {
            if (predictionFrame == Time.frameCount) return;
            predictionFrame = Time.frameCount;

            VesselDisplayState next = null;
            float earliest = float.PositiveInfinity;
            foreach (var row in cachedVisibleVessels)
            {
                if (ReferenceEquals(row.Pending.Body, null) || row.PredictionDue > now) continue;
                // A bounded head start keeps older off-screen rows from starving.
                float priority = row.PredictionDue -
                    (ReferenceEquals(row.Vessel, sortedActiveVessel) ? 2f : row.InViewport ? 1f : 0f);
                if (priority >= earliest) continue;
                earliest = priority;
                next = row;
            }
            if (next == null) return;

            // Recheck one deferred row before integrating. Its vessel may have
            // staged, entered the atmosphere or changed SOI since the list refresh.
            if (!refreshedRows && (!IsValidVessel(next.Vessel) || !TryBuildDisplayState(next, now)))
            {
                uiCacheDirty = true;
                return;
            }
            var input = next.Pending;
            if (input.Body == null) return;
            var settings = GetDecaySettings();
            if (!naturalDecayEnabled) settings.NaturalDecayMultiplier = 0.0;
            next.PeTimeText = PredictTime(input, settings, false);
            next.ApTimeText = PredictTime(input, settings, true);
            next.Predicted = input;
            next.PredictionDue = now + (input.Pe <= input.Body.atmosphereDepth * 1.2 ? 1f : 5f);
        }

        private string PredictTime(PredictionInputs input, AtmosphericDecayModel.DecaySettings settings, bool useApoapsis)
        {
            double seconds = AtmosphericDecayModel.EstimateTimeToAtmosphere(
                input.Body, input.Sma, input.Ecc, input.Mass, input.StormMultiplier, useApoapsis, settings);
            string time = double.IsInfinity(seconds) || double.IsNaN(seconds)
                ? Localizer.Format("#SWAOD_NotAvailable") : FormatTime(seconds);
            return Localizer.Format("#SWAOD_DecayTime", time);
        }
    }
}
