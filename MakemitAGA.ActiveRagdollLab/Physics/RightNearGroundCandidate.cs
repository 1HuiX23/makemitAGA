using System;
using UnityEngine;
using Height = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // A two-solve alternative for the two existing COM tethers. At each PRE the native lateral
    // and angular commands are conditioned on their receipts. Offsets are measured relative to
    // that native trajectory. A callback on an altered trajectory is never synthesized.
    internal static class RightNearGroundCandidate
    {
        internal const float MaxShift = .003f;
        internal const float AimTop = StanceLoadAdmission.MaxGapMeters - .00005f;
        internal const float HardMargin = .000001f;
        internal enum Status { NotExamined, Hold, Shift, MissingReceipt, Clock, Identity, Evidence, NativeLoad,
            HipBudget, Peer, Law, HardGap, LowOrGapOnly, Footprint, Range, AnkleBudget, KneeOrAnkleGap,
            ContactUnknown, GateNotReady, GeometryOutside, VerifiedGeometry, EndOfWindow, KneeBudget,
            KneeLateralChange, AnkleLateralChange }

        internal struct Parts
        {
            internal bool FootKnown, LowerKnown;
            internal RightCallbackAnkle AnkleY;
            internal float FootCoast, FootTether, SoleRotation;
            internal float LowerCoast, LowerCommon, LowerSpring, LowerDamper, LowerFeedforward, LowerRotation;
        }

        internal struct Offset
        {
            internal float LowerY, LowerV, FootY, FootV;
            internal bool Altered;
        }

        internal struct Trial
        {
            internal Status State;
            internal Offset End;
            internal float KneeY, FootY, Min, Projected, Gap;
            internal bool Issued => State == Status.Hold || State == Status.Shift;
        }

        internal struct Read
        {
            internal Status State;
            internal float Min, Projected, Gap;
        }

        internal struct Interval
        {
            internal float Low, High;
            internal Interval(float lo, float hi) { Low = lo; High = hi; }
            internal void Restrict(float lo, float hi) { Low = MathF.Max(Low,lo); High = MathF.Min(High,hi); }
            internal bool Valid => float.IsFinite(Low) && float.IsFinite(High) && Low <= High;
            internal float Closest(float v) => Math.Clamp(v, Low, High);
        }

        internal static Status Evidence(in Row row, in Height.Input i)
        {
            var f = row.Frame;
            if (!f.ClockValid || !i.Step.Matches(f.Step) || !i.Source.Matches(f.Source) || i.Local != f.Local ||
                !(f.Step.Dt > 0f && f.Step.Dt <= .1f) || !f.FreshSequence || f.Continuity <= 0 || !float.IsFinite(f.Age) || f.Age < 0f || f.Age > StanceLoadAdmission.MaxAgeSeconds)
                return Status.Clock;
            if (!row.Formal || f.Floor == 0 || row.Authorized != f.Floor || !row.Strong || !row.Identity ||
                !row.FivePoints || !row.Inside || row.Geometry == null || row.GeometryReadFault ||
                !float.IsFinite(row.Min) || !float.IsFinite(row.Pred) || !float.IsFinite(row.GapXZ) || row.GapXZ < 0f ||
                !float.IsFinite(row.GapY) || !float.IsFinite(f.Gap) || f.Gap < 0f) return Status.Evidence;
            if (i.State != Height.Status.Captured && i.State != Height.Status.Endpoint) return Status.MissingReceipt;
            if (i.Foot != f.Body || i.Lower == 0 || i.Upper == 0 || i.Hips.Right != i.Upper || i.Lower == i.Upper ||
                i.Foot == i.Upper || i.Foot == i.Lower || !HipPointPairMobility.V(i.KneeGap)) return Status.Identity;
            if (!i.Hips.Bounded) return Status.HipBudget;
            var p = i.Right;  // Opposite foot for this capture (left).
            if (!p.Foot.Valid || !p.Foot.Step.Matches(f.Step) || !p.Foot.Source.Matches(f.Source) ||
                p.Foot.Root != f.Root || p.Foot.Body == f.Body || p.Foot.Floor != f.Floor) return Status.Peer;
            if (p.Loaded && (!p.Foot.Active || !p.Normal || !p.Geometry || !p.Inside || !float.IsFinite(p.Min) ||
                !float.IsFinite(p.Gap) || p.Gap < 0f || p.Gap >= FootContactGeometryLimits.AnchorValidityMeters)) return Status.Peer;
            return Status.Hold;
        }

        internal static Status CommandEvidence(in Height.Input i)
        {
            if (i.State!=Height.Status.Captured || !i.Knee.Valid || !i.Ankle.Valid || !i.Knee.InBase || !i.Ankle.InBase ||
                !HipPointPairMobility.V(i.FreeKnee) || !HipPointPairMobility.V(i.FreeDelta) ||
                !float.IsFinite(i.FreeSole) || !float.IsFinite(i.FreeProjected)) return Status.Law;
            return i.FreeFootprint.ContainsShift(Vector3.zero) ? Status.Hold : Status.Footprint;
        }

        internal static bool InBand(float v) => v >= -StanceLoadAdmission.MaxPenetrationMeters &&
            v <= StanceLoadAdmission.MaxGapMeters;
        internal static float Room(float radius, Vector3 v) =>
            MathF.Sqrt(radius * radius - v.x * v.x - v.z * v.z);
        internal static float Length(Vector3 v, float dy) { v.y += dy; return v.magnitude; }
        private static Trial Cut(Status state) => new Trial { State = state };

        internal static bool AdmissionGeometry(string gate) => gate == "WAIT_CLEARANCE" || gate == "WAIT_PREDICTED_CLEARANCE" ||
            gate == "WAIT_ANCHOR" || gate == "WAIT_TWO_FIXED_SAMPLES" || gate == "ADMITTED";

        internal static bool ReadyGeometry(in Row r) => r.Geometry == "GATE" && r.Inside && r.Strong && r.FivePoints && r.Identity &&
            InBand(r.Min) && InBand(r.Pred) && r.Frame.Gap <= StanceLoadAdmission.MaxAnchorMeters;

        internal static bool HasFirst(in Row r) => r.Base == "READY" && r.Gate == "WAIT_TWO_FIXED_SAMPLES" &&
            r.Ready == 1 && !r.Eligible && ReadyGeometry(r);

        internal static bool NewlyAdmitted(in Row row) => row.Full && row.Gate == "ADMITTED" && row.Ready == StanceLoadAdmission.ReadySamples;

        internal static Trial Plan(in Row r, in Height.Input i, in Offset before, bool ordinaryEntry)
        {
            if (!r.LoadsKnown || r.Loads != Load.Collider || r.Eligible) return Cut(Status.NativeLoad);
            var status = Evidence(r,i);
            if (status != Status.Hold) return Cut(status);
            bool newCallback = ordinaryEntry && (r.Base == "AWAIT_FRESH_FORMAL_CALLBACK" || r.Base == "NO_ACTIVE_CALLBACK");
            if (!(newCallback && r.Gate == "NO_AUTHORIZED_CONTACT" || r.Base == "READY" && r.Geometry == "GATE" && AdmissionGeometry(r.Gate))) return Cut(Status.Evidence);
            return ProjectUnloaded(r,i,before);
        }

        // Kinematics only. The caller owns contact identity, load state and peer checks.
        // The pre-contact observer can compare the same issued laws without granting admission.
        internal static Trial ProjectUnloaded(in Row r, in Height.Input i, in Offset before)
        {
            var k = i.Knee; var a = i.Ankle;
            var status=CommandEvidence(i);
            if (status!=Status.Hold) return Cut(status);
            float gapY = r.GapY + before.FootY - before.LowerY;
            if (Length(i.KneeGap,before.LowerY) >= k.Hard || r.GapXZ*r.GapXZ + gapY*gapY >= a.Hard*a.Hard)
                return Cut(Status.HardGap);
            float dt = r.Frame.Step.Dt;
            float df = MathF.Max(0f,1f-a.Drag*dt), dk = MathF.Max(0f,1f-k.Drag*dt);
            float rf = dt*dt*df, rk = dt*dt*dk;
            if (!(rf > 0f && rk > 0f)) return Cut(Status.Law);
            float coastF = before.FootY + before.FootV*dt*df;
            float coastK = before.LowerY + before.LowerV*dt*dk;
            float s = i.FreeSole + coastF, p = i.FreeProjected + 2f*coastF-before.FootY;
            bool naturalBand = InBand(s) && InBand(p);
            if (naturalBand && Length(i.FreeDelta,coastF-coastK) <= StanceLoadAdmission.MaxAnchorMeters &&
                Length(i.FreeKnee,coastK) < k.Hard && MathF.Abs(coastF) <= MaxShift && MathF.Abs(coastK) <= MaxShift)
                return Result(i,before,coastF,coastK,coastF,coastK,rf,rk,dt);
            // A low forecast or isolated ankle error calls for its own experiment.
            if (!before.Altered && s <= StanceLoadAdmission.MaxGapMeters && p <= StanceLoadAdmission.MaxGapMeters)
                return Cut(Status.LowOrGapOnly);

            // u is the shoe's cumulative vertical displacement at PRE N+1. Its predicted
            // minimum at that PRE changes by 2u - previousY when projected over this dt.
            var shoe = new Interval(-MaxShift,0f);
            shoe.Restrict(-i.FreeSole, AimTop-i.FreeSole);
            shoe.Restrict((Height.GuardLow-i.FreeProjected+before.FootY)*.5f,
                          (AimTop-i.FreeProjected+before.FootY)*.5f);
            if (!shoe.Valid) return Cut(Status.Range);
            shoe.Restrict(coastF+(-a.LimitY-a.Issued.y)*rf, coastF+(a.LimitY-a.Issued.y)*rf);
            if (!shoe.Valid) return Cut(Status.AnkleBudget);
            var lower = new Interval(-MaxShift,MaxShift);
            lower.Restrict(coastK+(-k.LimitY-k.Issued.y)*rk,coastK+(k.LimitY-k.Issued.y)*rk);
            float kneeRoom = Room(k.Hard-HardMargin,i.FreeKnee);
            float ankleRoom = Room(Height.GuardGap,i.FreeDelta);
            lower.Restrict(-kneeRoom-i.FreeKnee.y,kneeRoom-i.FreeKnee.y);
            if (!lower.Valid || !float.IsFinite(ankleRoom)) return Cut(Status.KneeOrAnkleGap);
            shoe.Restrict(lower.Low-i.FreeDelta.y-ankleRoom,lower.High-i.FreeDelta.y+ankleRoom);
            if (!shoe.Valid) return Cut(Status.KneeOrAnkleGap);
            float footY = shoe.Closest(coastF);
            lower.Restrict(i.FreeDelta.y+footY-ankleRoom,i.FreeDelta.y+footY+ankleRoom);
            if (!lower.Valid) return Cut(Status.KneeOrAnkleGap);
            return Result(i,before,footY,lower.Closest(coastK),coastF,coastK,rf,rk,dt);
        }

        internal static Trial Result(in Height.Input i, in Offset before, float fy, float ky,
            float coastF, float coastK, float rf, float rk, float dt)
        {
            bool change = fy != coastF || ky != coastK;
            var foot = i.Ankle.Issued; var knee = i.Knee.Issued;
            foot.y += (fy-coastF)/rf; knee.y += (ky-coastK)/rk;
            if (!HipPointPairMobility.V(foot) || !HipPointPairMobility.V(knee) ||
                foot.magnitude > i.Ankle.Cap+.00001f || knee.magnitude > i.Knee.Cap+.00001f)
                return Cut(Status.AnkleBudget);
            var end = new Offset { FootY=fy, FootV=(fy-before.FootY)/dt, LowerY=ky,
                LowerV=(ky-before.LowerY)/dt, Altered=before.Altered || change };
            return new Trial { State=change ? Status.Shift : Status.Hold, End=end, KneeY=knee.y, FootY=foot.y,
                Min=i.FreeSole+fy, Projected=i.FreeProjected+fy+end.FootV*dt, Gap=Length(i.FreeDelta,fy-ky) };
        }

        // This is called only after N has solved. No future pose, callback or load bit
        // enters Plan. A measured zero is an explicit condition, not a predicted impulse.
        internal static Read ReadNext(in Row from, in Height.Input old, in Trial trial, in Row to, in Height.Input next)
        {
            var r = new Read { State=trial.State, Min=float.NaN, Projected=float.NaN, Gap=float.NaN };
            if (!trial.Issued) return r;
            if (from.Next != to.Frame.Local || !to.Frame.Follows(from.Frame))
            { r.State=Status.Clock; return r; }
            if (!from.HasReading || from.Unread != 0 || from.Rejected != 0 || from.Exit != 0 || (trial.End.Altered && from.Nonzero != 0))
            { r.State=Status.ContactUnknown; return r; }
            r.State = Evidence(to,next);
            if (r.State != Status.Hold) return r;
            if (next.Upper != old.Upper || next.Lower != old.Lower || next.Foot != old.Foot ||
                next.Hips.Parent != old.Hips.Parent || next.Hips.Left != old.Hips.Left || !next.Right.Foot.Follows(old.Right.Foot))
            { r.State=Status.Identity; return r; }
            if (old.Right.Loaded && !next.Right.Loaded) { r.State=Status.Peer; return r; }
            if (to.Base != "READY" || to.Geometry != "GATE" || !AdmissionGeometry(to.Gate) || !to.LoadsKnown ||
                !(to.Loads == Load.Collider && !to.Eligible || to.Full))
            { r.State=Status.GateNotReady; return r; }
            var e = trial.End;
            r.Min=to.Min+e.FootY; r.Projected=to.Pred+e.FootY+e.FootV*to.Frame.Step.Dt;
            float dy=to.GapY+e.FootY-e.LowerY;
            r.Gap=MathF.Sqrt(to.GapXZ*to.GapXZ+dy*dy);
            if (Length(next.KneeGap,e.LowerY) >= old.Knee.Hard || r.Gap >= old.Ankle.Hard)
            { r.State=Status.HardGap; return r; }
            r.State=InBand(r.Min) && InBand(r.Projected) && r.Gap <= StanceLoadAdmission.MaxAnchorMeters ?
                Status.VerifiedGeometry : Status.GeometryOutside;
            if (r.State == Status.VerifiedGeometry && !e.Altered && !HasFirst(to) && !NewlyAdmitted(to))
                r.State = Status.GateNotReady;
            return r;
        }
    }
}
