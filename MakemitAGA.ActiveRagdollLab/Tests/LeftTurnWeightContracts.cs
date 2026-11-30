using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Physics;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Loads = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;
using LowerWriter = MakemitAGA.ActiveRagdollLab.Physics.LowerSelfWeightSupportNormalLoadTransferIsolation;
using UpperWriter = MakemitAGA.ActiveRagdollLab.Physics.UpperSelfWeightSupportNormalLoadTransferIsolation;
using Rise = MakemitAGA.ActiveRagdollLab.Physics.LeftSupportAnkleRise;
using Relief = MakemitAGA.ActiveRagdollLab.Physics.LeftTurnWeightRelief;
using Clock = ARL.Contracts.LeftReleaseContactContracts;

namespace ARL.Contracts
{
    internal static class LeftTurnWeightContracts
    {
        internal static void Run()
        {
            Check.Run("243 actual 240 B1/B2 gate prefixes and all four 242 B releases select the predeclared solves", Archived);
            Check.Run("243 real lower and upper owners issue the paired forces, keep native gravity and restore nominal load", Owners);
            Check.Run("243 writer rollback, wrong side, wrong body and unauthorized scope", RejectedWrites);
            Check.Run("243 current release, stale source, lost impulse, reversing trend and manual stop", Boundaries);
            Check.Run("243 diagnostic capacity cannot disable a late legitimate physical request", Capacity);
        }

        private const int UpperId = -555;
        private static float F(string s) => float.Parse(s, CultureInfo.InvariantCulture);
        private static Vector3 Point(string s)
        {
            var v = s.Split(',');
            return .001f * new Vector3(F(v[0]), F(v[1]), F(v[2]));
        }
        private static string Report(Relief r) { var b = new StringBuilder(); r.Append(b); return b.ToString(); }

        private static Frame Recorded(string[] r)
        {
            var f = Clock.Sample(local:int.Parse(r[1]), shared:int.Parse(r[2]), source:int.Parse(r[3]),
                body:int.Parse(r[6]), dt:F(r[10]) * .001f);
            f.Step.Epoch = f.Source.Epoch = int.Parse(r[4]);
            f.Root = int.Parse(r[5]); f.Floor = int.Parse(r[7]); f.Continuity = int.Parse(r[9]);
            f.Source.Time = F(r[11]); f.Source.Dt = F(r[12]) * .001f;
            f.Age = F(r[13]) * .001f; f.Gap = F(r[19]) * .001f;
            f.Ankle = Point(r[20]);
            return f;
        }

        private static void Archived()
        {
            var cases = new List<List<string[]>>();
            foreach (var row in LeftLoadedBrakeContracts.Fixture("LeftTurnWeight243"))
            {
                if (row[0] == "W") cases.Add(new List<string[]>());
                cases.Last().Add(row);
            }
            Check.That(cases.Count == 6, "two native gates and four independent normal controls");
            foreach (var rows in cases)
            foreach (bool apply in new[] { false, true })
            {
                var h = rows[0];
                int entry = int.Parse(h[2]), origin = int.Parse(h[3]), lower = int.Parse(h[4]), gate = int.Parse(h[6]);
                var rise = new Rise();
                var relief = new Relief(apply);
                var selected = new List<int>();
                float nativeJ = 0f;
                for (int i = 1; i < rows.Count - 1; i++)
                {
                    var r = rows[i];
                    var f = Recorded(r);
                    var mask = (Loads)int.Parse(r[17]);
                    var p = new Rise.PreRow { Frame=f, Target=origin, Lower=lower, Authorized=int.Parse(r[8]),
                        Strong=bool.Parse(r[15]), Formal=bool.Parse(r[16]), Motion=r[14], Known=true, Full=mask == Loads.Full,
                        Ordinary=f.Local == entry };
                    var c = relief.Select(p, UpperId, bool.Parse(r[18]));
                    if (c.Reduced) selected.Add(f.Local);
                    rise.Pre(p);
                    // Archive forces and following endpoints are the original nominal plant only.
                    // A speculative B command is checked, without feeding its scale into the archive as a real receipt.
                    relief.Receipt(p, mask, 120f, 210f, -30f);
                    if (!p.Full) continue;
                    var next = rows[i + 1];
                    Frame e;
                    if (next[0] == "P") e = Recorded(next);
                    else
                    {
                        e = Clock.Next(f, f.Step.Dt);
                        e.Step.Sequence = int.Parse(next[2]); e.Step.SourceSequence = e.Source.Sequence = int.Parse(next[3]);
                        e.Source.Time = F(next[4]); e.Source.Dt = .001f * F(next[5]); e.Age = .001f * F(next[6]);
                        e.Ankle = Point(next[7]); e.Gap = e.Ankle.magnitude;
                    }
                    var s = new Rise.Solve { From=f.Local, To=e.Local, Before=f.Ankle, After=e.Ankle,
                        LowerY=.001f*F(r[21]), FootY=.001f*F(r[22]), ComY=.001f*F(r[23]), LeverY=.001f*F(r[24]),
                        ReadImpulse=true, GroundY=F(r[25]) };
                    nativeJ += s.GroundY;
                    relief.Settle(e, lower, f.Floor, true, s);
                    var sig = rise.Settle(e, lower, f.Floor, true, s);
                    relief.Seed(sig, e, lower, s.After.magnitude);
                    if (next[0] == "E")
                    {
                        var boundary = p; boundary.Frame = e; boundary.Formal = gate != 0;
                        relief.Boundary(boundary, gate != 0);
                    }
                }
                string report = Report(relief);
                int first = gate == 2589 ? 2583 : gate == 2648 ? 2645 : 0;
                if (first > 0)
                {
                    Check.That(report.Contains("release-entry-seed=" + origin + "|" + entry + "|" + first) &&
                        report.Contains("end-local-gate=AnkleGate|" + gate + "|" + gate), "actual gate and same-PRE prospective onset");
                    Check.That(apply ? selected.SequenceEqual(new[]{first}) : selected.Count == 0, "B proposes only against valid native history");
                    Check.That(report.Contains(apply ? "selected-reducedIssued-reducedSettled=1|0|0" :
                        "selected-reducedIssued-reducedSettled=" + (gate - first) + "|0|0"), "unissued B cannot claim changed contact");
                }
                else Check.That(selected.Count == 0 && report.Contains("signals-saved-omitted=0|0|0"), "no reduction for normal support");
                if (entry == 3480) Check.Near(nativeJ, 81.3541f, .001f, "fourteen unmodified real support impulses");
            }
        }

        private sealed class Plant
        {
            internal readonly Rigidbody Lower = new() { Id=-13, mass=4f, useGravity=true },
                Upper = new() { Id=UpperId, mass=7f }, Shoe = new() { Id=-12, mass=1f, useGravity=true };
            internal readonly LowerWriter L = new();
            internal readonly UpperWriter U = new();
            internal readonly SingleLegChainReport Leg = new();
            internal readonly FootAnkleFoundationReport Foot = new();
            internal Frame F = Clock.Sample();

            internal Plant()
            {
                Check.That(L.SetArm(LowerWriter.ArmB, Leg, out _) && U.Select(UpperWriter.ArmB, Upper), "actual weight selectors");
                Leg.Side = "LEFT"; Leg.StanceFootLowerReciprocalArm = FootLowerSupportNormalReciprocalLoadTransferIsolation.ArmA;
                Leg.StanceFootLowerReciprocalFinite = true; Leg.StanceFootLowerReciprocalEnabled = Leg.StanceFootLowerReciprocalCurrentApplied = false;
                Leg.StanceFootLowerReciprocalCurrentFixed = 0;
                Leg.StanceLowerNativeGravityLowerMass = Lower.mass; Foot.StanceFootNativeGravityFootMass = Shoe.mass;
                Leg.HipTranslationTetherUpperOnlyEnabled = Leg.HipCharacterJointResponseIsolationEnabled = true;
                Leg.HipAnchorLinearTransportCurrentAppliedAccelerationWorld = Vector3.zero;
                Leg.StanceLowerNativeGravityGravityWorld = Foot.StanceFootNativeGravityGravityWorld = UnityEngine.Physics.gravity;
                Leg.KneeSupportReaction = new KneeSupportNormalReactionReport { Arm=KneeSupportNormalReactionIsolation.ArmB,
                    Finite=true, CurrentNormalWorld=Vector3.up, CurrentUpperMass=Upper.mass, CurrentLowerMass=Lower.mass };
                Stamp(true);
            }
            internal void Stamp(bool stance)
            {
                Leg.RuntimeContext = Foot.RuntimeContext = F.Step; Foot.RuntimeSourceContext = F.Source;
                Leg.FixedUpdateSequence = Foot.FootControllerLastCompletedFixedSequence = Leg.HipAnchorLinearTransportCurrentFixed = F.Local;
                Leg.KneeSupportReaction.CurrentFixed = F.Local;
                Leg.KneeSupportReaction.CurrentApplied = Leg.KneeSupportReaction.CurrentNormalConstraint = stance;
                Foot.StanceFootNativeGravityCurrentScheduledFixed = Leg.StanceLowerNativeGravityCurrentScheduledFixed = stance ? F.Local : 0;
                Foot.StanceFootNativeGravityCurrentApplied = Leg.StanceLowerNativeGravityCurrentApplied = stance;
                Lower.useGravity = Shoe.useGravity = stance;
            }
            internal Relief.Command Reduced => new(F, Lower.Id, Upper.Id);
            internal bool WriteLower(Relief.Command c, bool stance = true) =>
                L.Step(true, F.Local, stance, true, Lower, Shoe, Vector3.up, F.Step.Dt, Leg, c);
            internal bool WriteUpper(bool stance = true, PelvisRunScope scope = PelvisRunScope.DynamicLegHipAnchorCouplingContact) =>
                U.Schedule(true, F.Local, stance, true, Upper, Lower, Shoe, Vector3.up, F.Step.Dt, Leg, Foot, Vector3.zero, scope);
            internal bool Match(bool stance) => UpperWriter.DynamicCommandMatches(U.Report, Leg, Foot, F.Local, stance);
        }

        private static void Owners()
        {
            var p = new Plant();
            foreach (bool reduced in new[]{true, false})
            {
                float k = reduced ? .5f : 1f;
                p.Upper.ForceSum = p.Lower.ForceSum = p.Shoe.ForceSum = Vector3.zero;
                Check.That(p.WriteLower(reduced ? p.Reduced : default) && p.WriteUpper() && p.Match(true), "paired physical writes and independent readback");
                var u = p.U.Report;
                Check.Near(p.Lower.ForceSum.y, 120f*k, 1e-5f, "lower pair and cancelling upper serial legs");
                Check.Near(p.Upper.ForceSum.y, 210f*k, 1e-5f, "thigh compensation");
                Check.Near(p.Shoe.ForceSum.y, -330f*k, 1e-5f, "total static transfer onto shoe");
                Check.That(u.CurrentLowerKneeForce == -u.CurrentUpperForce && u.CurrentLowerAnkleForce == u.CurrentUpperForce &&
                    u.CurrentFootForce == -u.CurrentUpperForce && p.Upper.useGravity && p.Lower.useGravity && p.Shoe.useGravity,
                    "all serial writes and three native gravities are retained");
                Check.Near(p.Foot.StanceFootNativeGravityFootMass * p.Foot.StanceFootNativeGravityGravityWorld.y, -30f, 1e-5f, "own shoe gravity");
                if (reduced)
                {
                    var saved = p.Leg.StanceLowerSelfWeightTransferCurrentForceWorld;
                    p.Leg.StanceLowerSelfWeightTransferCurrentForceWorld *= 2;
                    Check.That(!p.Match(true), "nominal lower plus reduced upper cannot pass readback");
                    p.Leg.StanceLowerSelfWeightTransferCurrentForceWorld = saved;
                    u.CurrentLowerAnkleForce *= 2;
                    Check.That(!p.Match(true), "mixed upper force pair rejected");
                    u.CurrentLowerAnkleForce = u.CurrentUpperForce;
                }
                p.U.CompleteHipLedger(p.Upper, p.F.Local, true, p.F.Step.Dt, p.Leg, Vector3.zero);
                var ledger = u.Ring[(u.Next + u.Ring.Length - 1) % u.Ring.Length];
                Check.Near(ledger.WeightJ.y, (210f*k)*p.F.Step.Dt, 1e-5f, "upper ledger records actual returned force");
                Check.Near(ledger.GravityJ.y, -210f*p.F.Step.Dt, 1e-5f, "gravity ledger retains the whole thigh mass");
                p.F = Clock.Next(p.F); p.Stamp(true);
                Check.That(p.U.PrepareControllerStep(p.Upper, p.F.Local), "settle and clear old gravity");
            }
            p.Stamp(false);
            Check.That(p.WriteLower(default,false) && p.WriteUpper(false) && p.Match(false) &&
                !p.Leg.LeftStaticWeightCommand.Reduced && !p.Upper.useGravity, "release clears the native schedule and reduction");
        }

        private static void RejectedWrites()
        {
            var p = new Plant(); var start = p.Reduced;
            p.Leg.Side = "RIGHT";
            Check.That(!p.WriteLower(start) && p.Lower.ForceCalls == 0, "right leg rejects a left command");
            p = new Plant(); var wrong = new Relief.Command(p.F, p.Shoe.Id, p.Upper.Id);
            Check.That(!p.WriteLower(wrong) && p.Shoe.ForceCalls == 0, "wrong lower identity");
            p = new Plant();
            Check.That(p.WriteLower(p.Reduced) && !p.WriteLower(p.Reduced) && p.Shoe.ForceCalls == 1,
                "a duplicate physical PRE cannot issue its lower pair twice");
            p = new Plant(); p.Shoe.FailForceCalls.Add(1);
            Check.That(!p.WriteLower(p.Reduced) && p.Lower.ForceSum == Vector3.zero && !p.Leg.LeftStaticWeightCommand.Reduced,
                "failed lower pair rolls back returned force and clears receipt");
            p = new Plant(); Check.That(p.WriteLower(p.Reduced), "lower before upper failure");
            p.Shoe.FailForceCalls.Add(2);
            Check.That(!p.WriteUpper() && p.Upper.ForceSum == Vector3.zero && !p.Upper.useGravity &&
                p.Lower.ForceSum == 60f*Vector3.up, "upper failure undoes only its own returned writes");
            p = new Plant(); Check.That(p.WriteLower(p.Reduced) && !p.WriteUpper(scope:PelvisRunScope.DynamicLegUpperSelfWeightContact),
                "a reduced command cannot enter a different scope");
            p = new Plant(); Check.That(p.WriteLower(p.Reduced), "current bodies before changed upper");
            p.Upper.Id--;
            Check.That(!p.WriteUpper() && p.Upper.ForceCalls == 0, "swapped thigh rejected before writing");
        }

        private static Rise.PreRow Current(Frame f) => new() { Frame=f, Formal=true, Known=true, Full=true, Strong=true,
            Target=10, Lower=-13, Authorized=f.Floor, Motion="TURN" };
        private static LeftTurnLoadPrefix.Signal Signal(Frame f) => new() { FiveLoaded=true, Target=10, Entry=20, Local=f.Local };
        private static Rise.Solve Solved(Frame f) => new() { From=f.Local, To=f.Local+1, Before=Vector3.up*.012f,
            After=Vector3.up*.014f, LowerY=.002f, FootY=0f, ComY=.002f, ReadImpulse=true, GroundY=3.2f };

        private static void Boundaries()
        {
            var gateRelief = new Relief(true); var seed = Clock.Sample(); var gate = Current(seed);
            gateRelief.Seed(Signal(seed),seed,gate.Lower,-.001f);
            Check.That(!gateRelief.Tracking,"a negative length is an invalid seed");
            gateRelief.Seed(Signal(seed),seed,gate.Lower,.012f);
            gate.Formal=false; gateRelief.Boundary(gate,false); gateRelief.Boundary(gate,true);
            Check.That(Report(gateRelief).Contains("end-local-gate=AnkleGate|"+seed.Local+"|"+seed.Local), "same PRE ankle stop takes precedence over an already recorded release");
            var invalidReceipt = new Relief(true); var bad = Current(seed);
            invalidReceipt.Seed(Signal(seed),seed,bad.Lower,.012f);
            invalidReceipt.Select(bad, UpperId, true);
            invalidReceipt.Receipt(bad, Loads.Full, 120, 210, -30);
            invalidReceipt.Receipt(bad, Loads.Full | Loads.ReducedTransfer, 60, 105, -30);
            Check.That(Report(invalidReceipt).Contains("selected-reducedIssued-reducedSettled=1|0|0"),
                "retrying a mismatched receipt on the same PRE cannot authorize a reduced solve");
            var supported = Current(Clock.Sample());
            supported.Full = false; supported.Reduced = true;
            var brake = new LeftLoadedAnkleAudit(); brake.Pre(supported);
            Check.That(brake.WantsSettled, "the existing knee controller still follows a real reduced support solve");
            var original = new Rise(); supported.Ordinary = true; original.Pre(supported);
            Check.That(!original.WantsSettled, "a reduced solve cannot count toward five nominal supports");
            foreach (string problem in new[]{"horizon","wrongFloor","clock","lostImpulse","stale","reverse","reentry","release","stop","missingReceipt"})
            {
                var r = new Relief(true); var f = Clock.Sample(); var p = Current(f);
                r.Seed(Signal(f), f, p.Lower, .012f);
                for (int i = 0; i < 8; i++)
                {
                    if (i == 1)
                    {
                        if (problem == "clock") p.Frame.Step.Sequence++;
                        if (problem == "wrongFloor") p.Frame.Floor--;
                        if (problem == "stale") p.Frame.Age = .101f;
                        if (problem == "reentry") p.Ordinary = true;
                        if (problem == "release") p.Formal = false;
                        if (problem == "stop") r.Close("Stop", 0);
                    }
                    var cmd = r.Select(p, UpperId, true);
                    bool expected = i == 0 || problem == "horizon" && i < Relief.MaxSolves;
                    Check.That(cmd.Reduced == expected, "one horizon, no rearm after " + problem);
                    if (cmd.Reduced)
                        Check.That(r.Select(p, UpperId, true).Reduced, "reading a selected decision twice preserves the command");
                    if (problem != "missingReceipt" || i > 0)
                        r.Receipt(p, cmd.Reduced ? Loads.Full | Loads.ReducedTransfer : Loads.Full, 60f, 105f, -30f);
                    var next = Clock.Next(f); var solve = Solved(f);
                    if (problem == "lostImpulse") solve.ReadImpulse = false;
                    if (problem == "reverse") solve.LowerY = -.001f;
                    r.Settle(next, p.Lower, f.Floor, true, solve); f = next; p = Current(f);
                }
                if (problem == "horizon")
                    Check.That(Report(r).Contains("selected-reducedIssued-reducedSettled=6|6|6"), "six matched physical receipts");
            }
        }

        private static void Capacity()
        {
            var trace = new Rise(); var f = Clock.Sample();
            for (int i = 0; i < Rise.Capacity; i++)
            {
                var p = Current(f); p.Ordinary = true; p.Full = false; trace.Pre(p);
                f = Clock.Next(f); p.Frame = f; p.Formal = false; trace.Lifecycle(p); f = Clock.Next(f);
            }
            var opening = Current(f); opening.Ordinary = true; opening.Full = false; trace.Pre(opening);
            f = Clock.Next(f);
            int first = 0;
            for (int k = 0; k < 8; k++)
            {
                var p = Current(f); trace.Pre(p); var end = Clock.Next(f);
                var solve = Solved(f); solve.Before = Vector3.up*(.003f+.003f*k); solve.After = solve.Before+Vector3.up*.003f;
                solve.LowerY = solve.ComY = .003f;
                if (trace.Settle(end,p.Lower,p.Frame.Floor,true,solve).FiveLoaded) first = end.Local;
                f = end;
            }
            Check.That(first > opening.Frame.Local, "65th handoff still emits a present-time trigger");
            var b = new StringBuilder(); trace.Seal(); trace.Append(b);
            Check.That(b.ToString().Contains("dropped-invalidEntry-readFaults=1|0|0"), "printed archive stays bounded");
        }
    }
}
