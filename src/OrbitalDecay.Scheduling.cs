using System;
using System.Collections.Generic;
using UnityEngine;

namespace SpaceWeatherAndAtmosphericOrbitalDecay
{
    public partial class OrbitalDecay
    {
        // Mass and storm reads are shared by physics and the UI for this frame only.
        // A deferred interval belongs to one unchanged, unloaded orbit.
        private sealed class VesselSample
        {
            public Vessel Vessel;
            public int MassFrame = -1;
            public int StormFrame = -1;
            public double Mass;
            public bool Storm;
            public Orbit Orbit;
            public CelestialBody Body;
            public double Sma, Ecc, LastUT, DueUT, LastMass;
            public AtmosphericDecayModel.NaturalDecayRates Rates;
            public double WeightedTime;

            public bool Matches(Vessel v)
            {
                return Orbit != null && Orbit == v.orbit && Body == v.mainBody &&
                       Sma == Orbit.semiMajorAxis && Ecc == Orbit.eccentricity;
            }
        }

        private readonly Dictionary<Guid, VesselSample> vesselSamples = new Dictionary<Guid, VesselSample>();

        private VesselSample GetSample(Vessel v)
        {
            if (!vesselSamples.TryGetValue(v.id, out VesselSample sample) || sample.Vessel != v)
            {
                sample = new VesselSample { Vessel = v };
                vesselSamples[v.id] = sample;
            }
            return sample;
        }

        private double GetVesselMass(Vessel v, VesselSample sample = null)
        {
            sample = sample ?? GetSample(v);
            int frame = Time.frameCount;
            if (sample.MassFrame != frame)
            {
                double mass = v.GetTotalMass();
                sample.Mass = mass <= 0.001 ? 0.1 : mass;
                sample.MassFrame = frame;
            }
            return sample.Mass;
        }

        private bool IsStormInProgress(Vessel v, VesselSample sample = null)
        {
            if (!KerbalismIntegration.IsAvailable) return false;
            sample = sample ?? GetSample(v);
            int frame = Time.frameCount;
            if (sample.StormFrame != frame)
            {
                sample.Storm = KerbalismIntegration.IsStormInProgress(v);
                sample.StormFrame = frame;
            }
            return sample.Storm;
        }

        private void ForgetVessel(Vessel v)
        {
            if (v == null) return;
            vesselSamples.Remove(v.id);
            pendingDestroyTimers.Remove(v.id);
            pendingDestroyNextMessageTimes.Remove(v.id);
            lowOrbitWarned.Remove(v.id);
            lowPeriapsisWarned.Remove(v.id);
            vesselDecayDisabled.Remove(v.id);
        }

        private void OnSceneLoadRequested(GameScenes scene) => FlushBackgroundDecay();

        private void FlushBackgroundDecay()
        {
            foreach (VesselSample sample in vesselSamples.Values)
                if (sample.Orbit != null)
                    FlushBackgroundDecay(sample.Vessel);
        }

        private void FlushBackgroundDecay(Vessel v)
        {
            if (v == null || !vesselSamples.TryGetValue(v.id, out VesselSample sample) ||
                sample.Vessel != v || sample.Orbit == null)
                return;

            bool unchanged = sample.Matches(v);
            sample.Orbit = null;
            if (unchanged && lastUT > sample.LastUT && (!v.loaded || v.packed) &&
                v.state != Vessel.State.DEAD && TryGetUniversalTime(out double now) && now >= lastUT &&
                AtmosphericDecayModel.CanAverageOrbit(v, now))
                ApplyNaturalDecay(v, lastUT - sample.LastUT, now, sample.LastMass, false, false, sample);
        }

        private void UpdateVesselDecay(Vessel v, double dt, double now, bool forceStorm)
        {
            if (v == null) return;
            if (!IsValidVessel(v) || v.mainBody == null || !v.mainBody.atmosphere ||
                v.orbit == null || vesselDecayDisabled.Contains(v.id))
            {
                vesselSamples.Remove(v.id);
                if (pendingDestroyTimers.Remove(v.id))
                    pendingDestroyNextMessageTimes.Remove(v.id);
                return;
            }

            double depth = v.mainBody.atmosphereDepth;
            bool inAtmosphere = v.altitude < depth;
            if ((!inAtmosphere || v.loaded) && pendingDestroyTimers.Remove(v.id))
                pendingDestroyNextMessageTimes.Remove(v.id);
            if (!inAtmosphere)
            {
                // Exit and SOI checks must run even while an ordinary orbit waits.
                if (v.orbit.PeA > depth * naturalDecayAltitudeCutoff ||
                    !AtmosphericDecayModel.CanAverageOrbit(v, now))
                {
                    vesselSamples.Remove(v.id);
                    return;
                }
            }

            // A storm can start or end between two scheduled ticks. Kerbalism
            // already caches its flag. Sample it once per eligible vessel/frame.
            VesselSample sample = GetSample(v);
            bool storm = forceStorm || IsStormInProgress(v, sample);
            // The model first switches to higher-order quadrature at e = 0.20.
            bool ordinary = !inAtmosphere && !v.loaded && !storm && dt < 1.0 &&
                v.orbit.eccentricity < 0.20 && v.orbit.PeA > depth * 1.20 &&
                (!v.PatchedConicsAttached || v.orbit.patchEndTransition == Orbit.PatchTransitionType.FINAL);
            bool continuing = !inAtmosphere && sample.Matches(v);
            double pending = continuing ? (now - dt) - sample.LastUT : 0.0;
            // Preserve the integrator's per-step cutoff even for distant orbits.
            // Several individually negligible frames must not become one impulse.
            bool negligible = ordinary && continuing && BelowStepThreshold(
                (sample.Sma + sample.Rates.DaDt * dt) - sample.Sma,
                Math.Max(0.0, sample.Ecc + sample.Rates.DeDt * dt) - sample.Ecc);
            if (ordinary && continuing && now < sample.DueUT)
            {
                if (!negligible)
                {
                    sample.WeightedTime += pending * dt;
                    return;
                }
                if (pending <= 0.0)
                {
                    sample.LastUT = now;
                    return;
                }
            }

            sample.Orbit = null;
            if (!naturalDecayEnabled && !storm) return;

            if (inAtmosphere && !HandleAtmosphericEntry(v, dt, now))
                return;

            double mass = GetVesselMass(v, sample);
            double frameDt = dt;
            VesselSample batch = null;
            if (pending > 0.0 && (!v.loaded || v.packed))
            {
                if (ordinary && !negligible && mass == sample.LastMass && now - sample.LastUT <= 1.0)
                {
                    sample.WeightedTime += pending * dt;
                    dt = now - sample.LastUT;
                    batch = sample;
                }
                else
                    // Never attribute old elapsed time to a new mass, storm, or warp step.
                    ApplyNaturalDecay(v, pending, now, sample.LastMass, false, false, sample);
            }

            var rates = ApplyNaturalDecay(v, dt, now, mass, storm, inAtmosphere, batch);
            if (!ordinary || !naturalDecayEnabled) return;

            // Keep drift below 0.01% of the minimum exosphere scale height per
            // deferred interval. At high rates the original step cadence wins.
            double maxDrift = depth * exosphereScaleHeightMin * 1e-4;
            double rate = Math.Max(Math.Abs(rates.PeriapsisDaDt), Math.Abs(rates.ApoapsisDaDt));
            double interval = rate > 0.0 ? Math.Min(1.0, maxDrift / rate) : 1.0;
            if (interval <= frameDt) return;

            sample.Orbit = v.orbit;
            sample.Body = v.mainBody;
            sample.Sma = v.orbit.semiMajorAxis;
            sample.Ecc = v.orbit.eccentricity;
            sample.LastUT = now;
            sample.LastMass = mass;
            sample.Rates = rates;
            sample.WeightedTime = 0.0;
            // Give each vessel a stable first phase, avoiding a once-per-second spike.
            double phase = continuing ? 1.0 : ((v.id.GetHashCode() & 0xffff) + 1) / 65536.0;
            sample.DueUT = now + interval * phase;
        }
    }
}
