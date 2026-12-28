using System;
using System.Collections.Generic;
using UnityEngine;
using KSP.Localization;

namespace SpaceWeatherAndAtmosphericOrbitalDecay
{
    /// <summary>
    /// Decay physics and orbit modification logic (partial of OrbitalDecay).
    /// </summary>
    public partial class OrbitalDecay
    {
        // --- DECAY LOGIC ------------------------------------------------------------
        // Always called on the actual frame of entry, never on a delayed orbit tick.
        // Return true only for a surviving, unloaded aerobraking pass.
        private bool HandleAtmosphericEntry(Vessel v, double dt, double currentUT)
        {
            if (v.loaded)
            {
                if (!lowOrbitWarned.Contains(v.id))
                {
                    if (v.vesselType != VesselType.Debris)
                    {
                        ScreenMessages.PostScreenMessage(Localizer.Format("#SWAOD_Warning_EnteredAtm", v.vesselName), 5.0f, ScreenMessageStyle.UPPER_CENTER);
                    }
                    lowOrbitWarned.Add(v.id);
                }
                return false;
            }

            if (!pendingDestroyTimers.TryGetValue(v.id, out double timeLeft))
            {
                timeLeft = reentryDestroySeconds;
                pendingDestroyNextMessageTimes[v.id] = currentUT;
            }
            timeLeft -= dt;
            pendingDestroyTimers[v.id] = timeLeft;

            if (pendingDestroyNextMessageTimes.TryGetValue(v.id, out double nextMsgTime) && currentUT >= nextMsgTime)
            {
                if (v.vesselType != VesselType.Debris)
                {
                    string msg = Localizer.Format("#SWAOD_Msg_ReEntry_Body", v.vesselName, FormatTime(reentryDestroySeconds)) + "  T-" + FormatTime(Math.Max(0.0, timeLeft)) + "/" + FormatTime(reentryDestroySeconds);
                    ScreenMessages.PostScreenMessage(msg, 1.0f, ScreenMessageStyle.UPPER_CENTER);
                }
                pendingDestroyNextMessageTimes[v.id] = currentUT + 1.0;
            }

            if (timeLeft <= 0)
            {
                if (v.vesselType != VesselType.Debris)
                    ScreenMessages.PostScreenMessage(Localizer.Format("#SWAOD_Msg_Destroyed_Body", v.vesselName), 10.0f, ScreenMessageStyle.UPPER_CENTER);
                v.Die();
                pendingDestroyTimers.Remove(v.id);
                pendingDestroyNextMessageTimes.Remove(v.id);
                return false;
            }

            // Keep drag on real background aerobraking passes. A ballistic impact
            // still gets the countdown, but must not be reshaped into an ellipse.
            return v.orbit.PeA > 0.0;
        }

        private double GetStormRate(Vessel vessel)
        {
            if (!stormDistanceScaling)
                return stormDecayRate;

            double distance = Math.Max(GetDistanceToSun(vessel), 1000.0);
            return stormDecayRate * Math.Pow(AU / distance, 2);
        }

        private static bool BelowStepThreshold(double deltaSma, double deltaEcc)
        {
            return Math.Abs(deltaSma) < 1e-8 && Math.Abs(deltaEcc) < 1e-12;
        }

        private AtmosphericDecayModel.NaturalDecayRates ApplyNaturalDecay(
            Vessel v, double dt, double currentUT, double mass,
            bool stormActive, bool inAtmosphere, VesselSample batch = null)
        {
            Orbit o = v.orbit;
            double atmDepth = v.mainBody.atmosphereDepth;
            double stormRate = stormActive ? GetStormRate(v) : 0.0;
            AtmosphericDecayModel.DecaySettings decaySettings = GetDecaySettings();
            if (!naturalDecayEnabled)
                decaySettings.NaturalDecayMultiplier = 0.0;
            AtmosphericDecayModel.NaturalDecayRates rates = default;
            // Sample a slow batch at the weighted mean of the original Euler
            // step starts, including uneven frames. For a single step this is 0.
            double offset = batch == null ? 0.0 : batch.WeightedTime / dt;
            double originalSma = o.semiMajorAxis;
            double currentSma = originalSma;
            double currentEcc = o.eccentricity;
            double remainingDt = dt;
            int integrationSteps = 0;

            while (remainingDt > 0.0 && integrationSteps < 256)
            {
                double stepDt = remainingDt;

                if (stepDt > 3600.0) stepDt = 3600.0;

                double sampleSma = currentSma;
                double sampleEcc = currentEcc;
                if (batch != null && integrationSteps == 0)
                {
                    sampleSma += batch.Rates.DaDt * offset;
                    sampleEcc = Math.Max(0.0, sampleEcc + batch.Rates.DeDt * offset);
                }
                rates = AtmosphericDecayModel.EstimateDecayRates(
                    v.mainBody, sampleSma, sampleEcc, mass, decaySettings, stormRate,
                    out _, allowAtmosphericPass: inAtmosphere);
                if (Math.Abs(rates.DaDt) <= 1e-12 && Math.Abs(rates.DeDt) <= 1e-12)
                    break;

                double periapsisBuffer = currentSma * (1.0 - currentEcc) - v.mainBody.Radius - atmDepth;
                if (periapsisBuffer > 0.0 && rates.PeriapsisDaDt < 0.0)
                {
                    double maxSafeDrop = Math.Max(periapsisBuffer * 0.5, 10000.0);
                    double predictedPeDrop = -rates.PeriapsisDaDt * stepDt;
                    if (predictedPeDrop > maxSafeDrop)
                        stepDt *= maxSafeDrop / predictedPeDrop;
                }

                AtmosphericDecayModel.OrbitElements next =
                    AtmosphericDecayModel.ApplyDecayStep(
                        v.mainBody,
                        currentSma,
                        currentEcc,
                        rates.DaDt * stepDt,
                        rates.DeDt * stepDt,
                        stopAtAtmosphere: !inAtmosphere);
                if (BelowStepThreshold(next.SemiMajorAxis - currentSma, next.Eccentricity - currentEcc))
                    break;

                currentSma = next.SemiMajorAxis;
                currentEcc = next.Eccentricity;
                if (!inAtmosphere && next.PeriapsisRadius < v.mainBody.Radius + atmDepth)
                    break;

                remainingDt -= stepDt;
                integrationSteps++;
            }

            double criticalAlt = v.mainBody.atmosphereDepth * (1.0 + warningThreshold); // e.g. 1.2 * 70km = 84km
            if (warningEnabled && v.orbit.PeA < criticalAlt && !lowPeriapsisWarned.Contains(v.id))
            {
                if (v.vesselType != VesselType.Debris)
                {
                    ScreenMessages.PostScreenMessage(Localizer.Format("#SWAOD_Warning_LowOrbit", v.vesselName, FormatAltitude(criticalAlt)), 5.0f, ScreenMessageStyle.UPPER_CENTER);
                }
                lowPeriapsisWarned.Add(v.id);
            }

            double deltaSMA = currentSma - originalSma;
            if (Math.Abs(deltaSMA) < 1e-10 && Math.Abs(currentEcc - o.eccentricity) < 1e-12)
                return rates;

            if (v.loaded && !v.packed)
                ApplyDecayToVessel(v, o, deltaSMA);
            else
            {
                double anomaly = o.meanAnomaly;
                if (batch != null)
                {
                    // KSP propagated the whole interval with the old mean motion.
                    // Include the accumulated phase change and any time between
                    // the last physics tick and a save or load callback.
                    double lead = offset + Math.Max(0.0, currentUT - batch.LastUT - dt);
                    anomaly = o.getMeanAnomalyAtUT(currentUT)
                        + (o.GetMeanMotion(currentSma) - o.GetMeanMotion(originalSma)) * lead;
                }
                ModifyOrbitToElements(o, currentSma, currentEcc, currentUT, anomaly);
            }
            return rates;
        }

        private static void ApplyDecayToVessel(Vessel v, Orbit o, double deltaSMA)
        {
            if (Math.Abs(deltaSMA) < 1e-10) return;

            double a = o.semiMajorAxis;
            double r = v.altitude + v.mainBody.Radius;
            double mu = v.mainBody.gravParameter;
            double speed = Math.Sqrt(Math.Max(0, mu * (2.0 / r - 1.0 / a)));
            if (speed > 1e-6)
            {
                Vector3d velocity = v.obt_velocity;
                if (velocity.sqrMagnitude > 1e-10)
                {
                    double dv = (mu / (2.0 * a * a * speed)) * deltaSMA;
                    v.ChangeWorldVelocity(velocity.normalized * dv);
                }
            }
        }

        private double GetExosphericDensity(CelestialBody body, double altitude)
        {
            return AtmosphericDecayModel.GetDensity(body, altitude, GetDecaySettings());
        }

        private void ModifyOrbitToElements(Orbit o, double newA, double newE, double currentUT, double currentMeanAnomaly)
        {
            if (newE < 0.0) newE = 0.0;
            if (newE >= 1.0) newE = 0.999999;

            o.semiMajorAxis = newA;
            o.eccentricity = newE;

            o.epoch = currentUT;
            o.meanAnomalyAtEpoch = currentMeanAnomaly;

            o.Init();
            o.UpdateFromUT(currentUT);
        }

        private double EstimateDecayTime(Vessel v, bool useApoapsis, double extraDragMultiplier)
        {
            if (!AtmosphericDecayModel.CanAverageOrbit(v))
                return double.PositiveInfinity;

            double mass = GetVesselMass(v);
            AtmosphericDecayModel.DecaySettings decaySettings = GetDecaySettings();
            if (!naturalDecayEnabled)
                decaySettings.NaturalDecayMultiplier = 0.0;

            return AtmosphericDecayModel.EstimateTimeToAtmosphere(
                v.mainBody,
                v.orbit.semiMajorAxis,
                v.orbit.eccentricity,
                mass,
                extraDragMultiplier,
                useApoapsis,
                decaySettings);
        }
    }
}
