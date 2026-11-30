using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using MakemitAGA.ActiveRagdollLab.Physics;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Gate = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact;

namespace ARL.Contracts
{
    internal static class LeftReleaseContactContracts
    {
        internal static void Run()
        {
            Check.Run("left release selectors isolate one physical change", Selectors);
            Check.Run("idle same-solve callback, exit and bilateral identity", Identity);
            Check.Run("left entry and exit geometry at exact thresholds", Geometry);
            Check.Run("unloaded receipts and variable fixed-step lifetime", Receipts);
            Check.Run("formal handoff separates fresh callback, load and solved impulse", Handoff);
            Check.Run("historic paired starts and successful native control", Replay);
        }

        internal static Gate.Frame Sample(int local = 40, int shared = 80, int source = 55, int body = -12, float dt = .02f)
        {
            return new Gate.Frame {
                Step = new PhysicsStepContext { Epoch = 4, Sequence = shared, SourceSequence = source,
                    FixedTime = shared * .020f, UnscaledTime = shared * .020f, Dt = dt },
                Source = new SourceStepContext { Epoch = 4, Sequence = source, Time = source * .016f, Dt = .016f },
                Local = local, Root = -10, Body = body, Floor = -15, Continuity = 3, FreshSequence = true,
                Exact = true, CurrentGait = true, Footprint = true, TangentOnly = true, Age = .012f,
                Min = .0001f, Gap = .001f, CornerV = -.01f, SourceNormal = -.04f, Ankle = new Vector3(.3f, .1f, .15f)
            };
        }

        internal static Gate.Frame Next(Gate.Frame f, float dt = .02f)
        {
            f.Local++; f.Step.Sequence++; f.Step.Dt = dt; f.Step.FixedTime += dt; f.Step.UnscaledTime += dt;
            f.Source.Time += f.Source.Dt; f.Source.Sequence++; f.Step.SourceSequence = f.Source.Sequence;
            return f;
        }

        private static Gate Seed(Gate.Role role, Gate.Frame before, Action<string> log = null)
        {
            var guard = new Gate(log);
            guard.Select(role);
            guard.FormalSolve(before, true);
            guard.FormalHit(before.Step, before.Local, before.Floor);
            return guard;
        }

        private static Gate Open(Gate.Frame before, Gate.Frame release, Action<string> log = null)
        {
            var guard = Seed(Gate.Role.Retain, before, log);
            Check.That(guard.Propose(release) && guard.Physical && guard.Pending, "reservation before peer");
            Check.That(guard.VerifyUnloaded(release.Step, release.Local, true) && guard.Resolve(true), "verified before solve");
            return guard;
        }

        private static void Selectors()
        {
            string a = PelvisDynamicReceiverIsolation.DynamicHipArmA, b = PelvisDynamicReceiverIsolation.DynamicHipArmB;
            Check.That(Gate.SelectRole(a, "LEFT") == Gate.Role.Retain && Gate.SelectRole(b, "LEFT") == Gate.Role.Retain, "both arms share verified retention");
            Check.That(Gate.SelectRole(a, "RIGHT") == Gate.Role.Peer && Gate.SelectRole(b, "RIGHT") == Gate.Role.Peer, "peer has no reservation");
            Check.That(Gate.SelectRole(null, "LEFT") == Gate.Role.Off && Gate.SelectRole(b, null) == Gate.Role.Off, "unknown scope");
            Check.That(RightFootPrecontact.ForArm(a) == RightFootPrecontact.ForArm(b), "right selection identical");
        }

        private static void Identity()
        {
            var before = Sample(); var at = Next(before);
            var left = new Gate(); left.Select(Gate.Role.Retain);
            left.FormalSolve(before, false); left.FormalHit(before.Step, before.Local, before.Floor);
            Check.That(!left.Propose(at) && !left.Pending, "previous IDLE required");
            left.FormalSolve(before, true); left.FormalHit(before.Step, before.Local - 1, before.Floor);
            Check.That(!left.Propose(at), "prior callback must belong to matching local");
            left.FormalHit(before.Step, before.Local, before.Floor); left.FormalExit(before.Step, before.Local, before.Floor);
            Check.That(!left.Propose(at), "EXIT after STAY cancels previous support");
            left.FormalHit(before.Step, before.Local, before.Floor); left.FormalExit(before.Step, before.Local, before.Floor - 1);
            var rBefore = before; rBefore.Body--; var peer = Seed(Gate.Role.Peer, rBefore);
            var rAt = Next(rBefore); rAt.SourceNormal = .1f;
            Check.That(!peer.Propose(rAt) && !peer.Physical && !peer.NeedsPeer, "peer contributes a release receipt only");
            Check.That(left.Propose(at) && left.MatchesPeer(at.Step, peer.Release, rAt.Local), "same solve and source, distinct bodies");
            for (int i = 0; i < 8; i++)
            {
                var r = peer.Release;
                switch (i) {
                    case 0: r.Step.Epoch++; break; case 1: r.Step.Sequence--; break; case 2: r.Source.Time += .01f; break;
                    case 3: r.Body = at.Body; break; case 4: r.Root--; break; case 5: r.Floor--; break;
                    case 6: r.Local++; break; case 7: r.Step.Dt *= .5f; break;
                }
                Check.That(!left.MatchesPeer(at.Step, r, rAt.Local), "misjoined peer rejected " + i);
            }
            var offsetBefore = rBefore; offsetBefore.Local += 17;
            var offsetPeer = Seed(Gate.Role.Peer, offsetBefore); var offset = Next(offsetBefore); offsetPeer.Propose(offset);
            Check.That(left.MatchesPeer(at.Step, offsetPeer.Release, offset.Local), "independent leg ordinals agree on the same shared solve");
            Check.That(!left.Resolve(true) && left.Pending && left.Resolve(false) && !left.Physical, "missing receipt rolls back before solve");
            Check.That(!left.Propose(at) && !left.Resolve(true) && left.Summary().Contains("proposed-rejectedByPeer=1|1"), "one attempt per release");
            var dropped = at; dropped.Continuity++;
            Check.That(!Seed(Gate.Role.Retain, before).Propose(dropped), "render discontinuity");
            var held = at; held.Source = before.Source; held.Step.SourceSequence = held.Source.Sequence;
            Check.That(Seed(Gate.Role.Retain, before).Propose(held), "current held packet with unchanged identity");
        }

        private static void Geometry()
        {
            var before = Sample(); var at = Next(before); at.Gap = .005f; at.Min = -.002f; at.SourceNormal = 0f;
            Check.That(Seed(Gate.Role.Retain, before).Propose(at), "inclusive lower, gap and normal limits");
            at.Min = .002f;
            Check.That(Seed(Gate.Role.Retain, before).Propose(at), "inclusive upper entry height");
            for (int i = 0; i < 11; i++)
            {
                var bad = at;
                switch (i) {
                    case 0: bad.Min = -.00201f; break; case 1: bad.Gap += .00001f; break; case 2: bad.Min += .00001f; break;
                    case 3: bad.SourceNormal = .00001f; break; case 4: bad.CornerV = float.NaN; break;
                    case 5: bad.Footprint = false; break; case 6: bad.TangentOnly = false; break;
                    case 7: bad.Exact = false; break; case 8: bad.Age = FootContactGeometryLimits.RecoveryMaxSourceAgeSeconds + .001f; break;
                    case 9: bad.Ankle.x = float.PositiveInfinity; break; case 10: bad.CurrentGait = false; break;
                }
                Check.That(!Seed(Gate.Role.Retain, before).Propose(bad), "no physical reservation " + i);
            }
            var guard = Open(before, at);
            Gate.End[] reasons = { Gate.End.Depth, Gate.End.Height, Gate.End.Gap, Gate.End.Lift, Gate.End.Stale, Gate.End.Geometry, Gate.End.Clock };
            for (int i = 0; i < reasons.Length; i++)
            {
                var f = Next(at);
                switch (i) {
                    case 0: f.Min = -.00201f; break; case 1: f.Min = .02501f; break; case 2: f.Gap = .030f; break;
                    case 3: f.Min = .0021f; f.CornerV = .0001f; break; case 4: f.FreshSequence = false; break;
                    case 5: f.Exact = false; break; case 6: f.Body--; break;
                }
                Check.That(guard.Advance(f) == reasons[i], "exit before next solve " + reasons[i]);
            }
            var ok = Next(at); ok.Min = .002f; ok.CornerV = .001f; ok.TangentOnly = false;
            Check.That(guard.Advance(ok) == Gate.End.None, "below lift boundary may stay during normal gait transition");
        }

        private static void Receipts()
        {
            var before = Sample(); var at = Next(before, .10f); var g = Open(before, at);
            var later = Next(at, .125f);
            Check.That(g.Advance(later) == Gate.End.None && !g.VerifyUnloaded(later.Step, later.Local, false), "loaded schedule is a violation");
            Check.That(g.Advance(Next(later)) == Gate.End.Fault, "missing preceding unloaded proof");
            Check.That(!g.VerifyUnloaded(at.Step, later.Local, true) && g.VerifyUnloaded(later.Step, later.Local, true) &&
                !g.VerifyUnloaded(later.Step, later.Local, true), "exactly one verification per solve");
            later = Next(later, .125f);
            Check.That(g.Advance(later) == Gate.End.None && g.VerifyUnloaded(later.Step, later.Local, true), "350 milliseconds inclusive across unequal steps");
            var end = Next(later, .001f);
            Check.That(g.Advance(end) == Gate.End.Timeout, "no solve extends past 350 ms");
            g.EndWindow(Gate.End.Timeout, end); g.DisableSelection();
            Check.That(g.Selected == Gate.Role.Off && !g.Physical && !g.FollowingFormal && g.Summary().Contains("verifiedSolves-violations=3|3"), "stop preserves signed-off summary");
            g.Select(Gate.Role.Observe); Check.That(g.Summary().Contains("paired-eligible-retained=0|0|0"), "new run clears counters");
        }

        private static void Handoff()
        {
            var logs = new List<string>(); var before = Sample(); var at = Next(before); var g = Open(before, at, logs.Add);
            Check.That(g.ReadyForSolve(at.Step) && !g.ReadyForSolve(Next(at).Step), "bilateral final check requires this verified solve");
            g.ResetTrace(); Check.That(g.ReadyForSolve(at.Step) && g.Summary().Contains("window-formalAtTraceStart=True|False"),
                "trace counters reset without removing the live physical receipt");
            g.Callback(at, float.NaN); g.Callback(at, 0f); g.Callback(at, .42f);
            var wrong = at; wrong.Floor--; g.Callback(wrong, 10f);
            var f = Next(at); f.Ankle.x += .015f; Check.That(g.Advance(f) == Gate.End.None, "ordinary entry solve can be considered");
            g.EndWindow(Gate.End.Handoff, f); g.Callback(at, .42f);
            Check.That(g.FollowingFormal && !g.Physical && logs.Last().Contains("callbacks-nonzero-unread=3|1|1"), "old receipt cannot count as formal");
            string[] contact = logs.Last().Split("callbackIntervals-ankleTravelMm-peakAbsNormalNs=")[1].Split('/')[0].Split('|');
            Check.That(contact[0] == "1", "one completed touching solve");
            Check.Near(float.Parse(contact[1], CultureInfo.InvariantCulture), 15f, .001f, "callback-tagged PRE-to-PRE ankle displacement");
            Check.Near(float.Parse(contact[2], CultureInfo.InvariantCulture), .42f, .00001f, "peak authorized impulse");
            Check.That(!g.FormalCallbackMatches(f.Step, f.Local, f.Floor), "handoff needs the new formal pre-solve receipt");
            g.ObserveLoad(f, false); Check.That(g.FormalCallbackMatches(f.Step, f.Local, f.Floor) && !g.FormalCallbackMatches(at.Step, at.Local, at.Floor), "new formal callback clock");
            g.Callback(at, 2f); g.Callback(f, 0f); g.Callback(f, 0f);
            Check.That(logs.Count(s => s.Contains("event=Callback/")) == 1 && !logs.Any(s => s.Contains("event=Nonzero/")), "fresh zero-force callback tracked once");
            f = Next(f); g.ObserveLoad(f, false); g.Callback(f, .02f);
            Check.That(logs.Any(s => s.Contains("event=Nonzero/")) && !logs.Any(s => s.Contains("event=Loaded/")), "formal impulse and full loading are distinct");
            f = Next(f); g.ObserveLoad(f, true); var previous = f; f = Next(f);
            g.ObserveLoad(f, true); g.Callback(previous, 3f);
            Check.That(!logs.Any(s => s.Contains("event=LoadedImpulse/")), "late impulse cannot attach to new solve");
            g.Callback(f, .7f); g.Callback(f, .1f);
            Check.That(logs.Count(s => s.Contains("event=LoadedImpulse/")) == 1, "authenticated loaded solve and nonzero impulse joined");
            f.Root--; g.ObserveLoad(f, true);
            Check.That(!g.FollowingFormal && logs.Last().Contains("event=Released/"), "identity loss ends handoff");
        }

        // Exported pre-solve fields. Shared root, continuity and dt are supplied as valid test inputs.
        // Older logs do not contain native pair readback for the proposed policy.
        private static void Replay()
        {
            using var stream = typeof(LeftReleaseContactContracts).Assembly.GetManifestResourceStream("ARL.Contracts.LeftPairRelease185");
            using var reader = new StreamReader(stream);
            var cols = reader.ReadLine().Split('\t');
            int total = 0, recent = 0, control = 0, excluded = 0;
            string line;
            while ((line = reader.ReadLine()) != null)
            {
                var cells = line.Split('\t');
                var row = cols.Zip(cells).ToDictionary(p => p.First, p => p.Second);
                int I(string k) => int.Parse(row[k], CultureInfo.InvariantCulture);
                float F(string k) => float.Parse(row[k], CultureInfo.InvariantCulture);
                total++;
                var prev = Sample(I("local") - 1, I("shared") - 1, I("previousSource"), I("leftBody"));
                prev.Floor = I("floor"); prev.Step.Epoch = prev.Source.Epoch = I("epoch");
                var rightPrev = prev; rightPrev.Body = I("rightBody");
                Gate.Frame Origin(Gate.Frame old)
                {
                    var f = Next(old);
                    f.Step.SourceSequence = f.Source.Sequence = I("source"); f.Source.Time = f.Source.Sequence * .016f;
                    f.Age = F("ageMs") * .001f; return f;
                }
                var left = Origin(prev); left.Min = F("leftMinMm") * .001f; left.Gap = F("leftGapMm") * .001f;
                left.Footprint = I("leftInside") == 1; left.SourceNormal = F("leftSourceNormal");
                left.Exact = I("exactLeft") == 1; left.TangentOnly = I("leftTangent") == 1;
                var right = Origin(rightPrev); right.Exact = I("exactRight") == 1;
                right.SourceNormal = F("rightSourceNormal"); right.TangentOnly = I("rightTangent") == 1;
                bool idleFormal = I("fromIdle") == 1 && I("priorFormal") == 1;
                Gate Arm(Gate.Role which, Gate.Frame prior, string hit)
                {
                    var g = new Gate(); g.Select(which); g.FormalSolve(prior, idleFormal);
                    if (I(hit) == 1) g.FormalHit(prior.Step, prior.Local, prior.Floor);
                    return g;
                }
                var peer = Arm(Gate.Role.Peer, rightPrev, "rightHit"); peer.Propose(right);
                var b = Arm(Gate.Role.Retain, prev, "leftHit"); bool retained = b.Propose(left);
                var a = Arm(Gate.Role.Observe, prev, "leftHit");
                Check.That(!a.Propose(left) && I("bothRelease") == 1 && a.MatchesPeer(left.Step, peer.Release, right.Local) &&
                    b.MatchesPeer(left.Step, peer.Release, right.Local) && a.Resolve(true), row["run"] + " paired native release and A stays off");
                if (retained) Check.That(b.VerifyUnloaded(left.Step, left.Local, true), "injected unloaded test receipt");
                Check.That(b.Resolve(true) && b.Physical == retained, "resolved B selection");
                if (row["run"] == "177B")
                {
                    Check.That(left.Local == 4100 && I("nativeFirst") == 4115 && retained, "formerly successful native control is exposed");
                    control++;
                }
                else if (retained) recent++;
                else { excluded++; Check.That(row["run"] == "183A" && left.Local == 4054 && left.Gap > .005f, "exact excluded recent event"); }
            }
            Check.That(total == 20 && recent == 18 && excluded == 1 && control == 1, "entry exposure only across four runs plus control");
        }
    }
}
