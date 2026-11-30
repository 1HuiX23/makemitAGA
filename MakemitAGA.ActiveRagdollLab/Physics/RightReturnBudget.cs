using System;
using UnityEngine;
using Height = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffHeight;
using Near = MakemitAGA.ActiveRagdollLab.Physics.RightNearGroundCandidate;
using Row = MakemitAGA.ActiveRagdollLab.Physics.RightFormalLoadAudit.Step;
using Load = MakemitAGA.ActiveRagdollLab.Physics.LeftHandoffAudit.Load;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // This observer replays immutable PRE receipts at stop. A decision consumes the current
    // PRE and earlier closed solves only. PhysX contacts and other body commands are conditioned.
    internal static class RightReturnBudget
    {
        internal const float StepLimit = RightBeforeFirstAudit.ExpandedMaxDrop;
        private const float Top = StanceLoadAdmission.MaxGapMeters;
        internal const float StartAbove = Top + StepLimit;
        internal const int MaxSolves = 3;
        internal enum Policy { Free, Projected, Recheck }

        internal static bool LowEntry(float min) => float.IsFinite(min) &&
            min >= -StanceLoadAdmission.MaxPenetrationMeters && min <= Top + Near.MaxShift;

        // A remaining excess smaller than a single bounded correction is left to the native return.
        // Evaluate the native free forecast while it still belongs to this PRE.
        internal static bool Returning(bool rose,float priorMin,in Row r) =>
            rose && r.Motion == "STEADY" && r.Base == "READY" && r.Geometry == "GATE" &&
            (r.Gate == "WAIT_CLEARANCE" || r.Gate == "WAIT_PREDICTED_CLEARANCE") && r.Ready == 0 &&
            r.Min > Top && priorMin > r.Min;
        internal static bool SlowReturn(float current,float free) => free<current && AboveStart(free);
        internal static bool AboveStart(float clearance) => float.IsFinite(clearance) && clearance>StartAbove;

        private static Near.Status ScreenPose(in Row r)
        {
            var f=r.Frame;
            if (!f.FreshSequence || f.Continuity<=0 || !(f.Step.Dt>0f && f.Step.Dt<=.1f) ||
                !(f.Age>=0f && f.Age<=StanceLoadAdmission.MaxAgeSeconds)) return Near.Status.Clock;
            if (!r.Formal || r.Authorized!=f.Floor || f.Floor==0 || !r.Strong || !r.FivePoints ||
                !r.Inside || r.Geometry==null || r.GeometryReadFault || !float.IsFinite(r.Min))
                return Near.Status.Evidence;
            return Near.Status.Hold;
        }

        private struct Axis
        {
            internal float Coast, Response, Passive, DeltaAy;
            internal Near.Interval Allowed;
        }

        private static Near.Status Response(in Height.Law law,float y,float v,float feedback,float dt,bool knee,out Axis a)
        {
            a=default;
            float drag=MathF.Max(0f,1f-law.Drag*dt);
            a.Response=dt*dt*drag;
            if (!(a.Response>0f)) return Near.Status.Law;
            float delta=0f;
            if (feedback!=0f)
            {
                var raw=law.Raw;
                raw.y+=feedback;
                var pd=Vector3.ClampMagnitude(raw,law.Selected);
                var native=Vector3.ClampMagnitude(law.Raw,law.Selected);
                // A rotated saturation vector would change X/Z. Keep the recorded native command
                // as the zero-offset origin, including its accepted readback round-off.
                if (!HipPointPairMobility.V(pd) || MathF.Abs(pd.x-native.x)>1e-5f ||
                    MathF.Abs(pd.z-native.z)>1e-5f) return knee ? Near.Status.KneeLateralChange : Near.Status.AnkleLateralChange;
                delta=pd.y-native.y;
            }
            a.DeltaAy=delta;
            a.Coast=y+v*dt*drag;
            a.Passive=a.Coast+delta*a.Response;
            a.Allowed=new Near.Interval(a.Passive-StepLimit,a.Passive+StepLimit);
            a.Allowed.Restrict(a.Coast-StepLimit,a.Coast+StepLimit);
            a.Allowed.Restrict(a.Coast+(-law.LimitY-law.Issued.y)*a.Response,
                                a.Coast+(law.LimitY-law.Issued.y)*a.Response);
            return a.Allowed.Valid ? Near.Status.Hold : knee ? Near.Status.KneeBudget : Near.Status.AnkleBudget;
        }

        private static Near.Trial Cut(Near.Status reason) => new Near.Trial { State=reason };

        // Displacements are relative to the recorded trajectory, accelerations are net world Y.
        // Compare endpoints directly to distinguish ordinary PD from any additional command.
        internal struct Ordinary
        {
            internal float ShinY, ShoeY, KneeAy, ShoeAy, KneeRawAy, ShoeRawAy;
        }

        internal static Near.Trial Plan(in Row row,in Height.Input i,in Near.Offset before,bool preparation) =>
            Plan(row,i,before,preparation,out _);

        internal static Near.Trial Plan(in Row row,in Height.Input i,in Near.Offset before,bool preparation,out Ordinary pd)
        {
            pd=default;
            var evidence=Near.Evidence(row,i);
            if (evidence!=Near.Status.Hold) return Cut(evidence);
            if (row.Base!="READY" || row.Geometry!="GATE" || !Near.AdmissionGeometry(row.Gate)) return Cut(Near.Status.GateNotReady);
            if (!row.LoadsKnown || row.Loads!=Load.Collider || row.Eligible) return Cut(Near.Status.NativeLoad);
            evidence=Near.CommandEvidence(i);
            if (evidence!=Near.Status.Hold) return Cut(evidence);
            float dt=row.Frame.Step.Dt;
            float dy=row.GapY+before.FootY-before.LowerY;
            if (Near.Length(i.KneeGap,before.LowerY)>=i.Knee.Hard || row.GapXZ*row.GapXZ+dy*dy>=i.Ankle.Hard*i.Ankle.Hard)
                return Cut(Near.Status.HardGap);

            // PD reacts to the propagated displacement and velocity error. Native parent transport,
            // hip commands, common accelerations, orientations and X/Z remain observed inputs.
            float kneeFeedback=-i.Knee.Kp*before.LowerY-i.Knee.Kd*before.LowerV;
            float ankleFeedback=i.Ankle.Kp*(before.LowerY-before.FootY)+i.Ankle.Kd*(before.LowerV-before.FootV);
            var allowed=Response(i.Knee,before.LowerY,before.LowerV,kneeFeedback,dt,true,out var k);
            if (allowed!=Near.Status.Hold) return Cut(allowed);
            allowed=Response(i.Ankle,before.FootY,before.FootV,ankleFeedback,dt,false,out var a);
            if (allowed!=Near.Status.Hold) return Cut(allowed);

            pd=new Ordinary { ShinY=k.Passive, ShoeY=a.Passive,
                KneeAy=i.Knee.Issued.y+k.DeltaAy, ShoeAy=i.Ankle.Issued.y+a.DeltaAy,
                KneeRawAy=i.Knee.Raw.y+kneeFeedback, ShoeRawAy=i.Ankle.Raw.y+ankleFeedback };

            var shin=k.Allowed; var shoe=a.Allowed;
            shin.Restrict(-Near.MaxShift,Near.MaxShift);
            shoe.Restrict(-Near.MaxShift,0f);
            float kneeRoom=Near.Room(i.Knee.Hard-Near.HardMargin,i.FreeKnee);
            float ankleRoom=Near.Room(Height.GuardGap,i.FreeDelta);
            shin.Restrict(-kneeRoom-i.FreeKnee.y,kneeRoom-i.FreeKnee.y);
            if (!shin.Valid || !float.IsFinite(ankleRoom)) return Cut(Near.Status.KneeOrAnkleGap);
            shoe.Restrict(shin.Low-i.FreeDelta.y-ankleRoom,shin.High-i.FreeDelta.y+ankleRoom);
            if (!shoe.Valid) return Cut(Near.Status.KneeOrAnkleGap);
            shoe.Restrict(-i.FreeSole,float.PositiveInfinity);
            shoe.Restrict((Height.GuardLow-i.FreeProjected+before.FootY)*.5f,float.PositiveInfinity);
            if (!shoe.Valid) return Cut(Near.Status.Range);

            // The upper bound enforces both the actual and velocity-projected corner for the
            // next PRE. Only the first solve may make partial progress towards this bound.
            float goal=MathF.Min(Near.AimTop-i.FreeSole,(Near.AimTop-i.FreeProjected+before.FootY)*.5f);
            if (shoe.Low>goal && (!preparation || shoe.Low>=a.Passive)) return Cut(Near.Status.Range);
            float foot=shoe.Closest(MathF.Min(a.Passive,goal));
            shin.Restrict(i.FreeDelta.y+foot-ankleRoom,i.FreeDelta.y+foot+ankleRoom);
            if (!shin.Valid) return Cut(Near.Status.KneeOrAnkleGap);
            return Near.Result(i,before,foot,shin.Closest(k.Passive),a.Coast,k.Coast,a.Response,k.Response,dt);
        }

        internal enum End { Open, NoSlowReturn, OutsideEntryBand, OtherMotion, MissingReceipt, Clock, Evidence,
            ContactUnknown, NativeNonzero, NativeIntervention, NativeAdmission, BudgetRejected, ReadRejected, Horizon, Pair, ReleaseBeforePair, Censored }

        internal struct Lane
        {
            internal End Reason;
            internal int Seed, First, Second, Commands, Last;
            internal int Vetoes, FirstVeto, NonzeroLocal;
            internal int Reviews, ReviewFrom, SeedFromVeto;
            internal float SeedFree, SeedProjected, VetoFree, VetoProjected;
            internal double NonzeroImpulse;
            internal bool Altered, DidRead, DidPlan;
            internal Near.Trial Trial;
            internal Near.Read Read;
            private Row _previous;
            private Height.Input _old;
            private float _entry;
            private bool _rose;
            private int _consecutive;
            private int _lastVeto;

            // Called only after an adjacent PRE (including an ordinary release) closes the solve.
            private bool EndAtReceipt()
            {
                if (_previous.ShoeWriteAttempt) Reason=End.NativeIntervention;
                else if (!_previous.HasReading || _previous.Unread!=0 || _previous.Rejected!=0 ||
                         _previous.Exit!=0 || !double.IsFinite(_previous.Impulse)) Reason=End.ContactUnknown;
                else if (_previous.Nonzero>0)
                {
                    NonzeroLocal=_previous.Frame.Local;
                    NonzeroImpulse=_previous.Impulse;
                    Reason=End.NativeNonzero; // Individual nonzero callbacks can have a signed sum of zero.
                }
                return Reason!=End.Open;
            }

            internal void Visit(in Row row,bool captured,in Height.Input i,Policy policy=Policy.Free)
            {
                DidRead=DidPlan=false;
                ReviewFrom=0;
                if (Reason!=End.Open) return;
                Last=row.Frame.Local;
                if (!row.Frame.ClockValid) { Reason=End.Clock; return; }
                bool initial=!_previous.Frame.ClockValid;
                if (initial)
                {
                    _entry=row.Min;
                    if (row.Motion!="STEADY") { Reason=End.OtherMotion; return; }
                    if (!LowEntry(_entry)) { Reason=float.IsFinite(_entry) ? End.OutsideEntryBand : End.Evidence; return; }
                }
                else
                {
                    if (_previous.Next!=Last || !row.Frame.Follows(_previous.Frame)) { Reason=End.Clock; return; }
                    if (EndAtReceipt()) return;
                    // A veto buys exactly the next PRE, after its solve closed with readable zero contact.
                    // Comparing local ids also expires the opportunity on a nonqualifying PRE.
                    if (policy==Policy.Recheck && _lastVeto!=0 && _lastVeto==_previous.Frame.Local)
                    {
                        ReviewFrom=_lastVeto;
                        Reviews++;
                    }
                }
                if (row.Motion!="STEADY") { Reason=End.OtherMotion; return; }

                if (Seed>0)
                {
                    if (!captured) { Reason=End.MissingReceipt; return; }
                    DidRead=true;
                    Read=Near.ReadNext(_previous,_old,Trial,row,i);
                    if (Read.State!=Near.Status.VerifiedGeometry && Read.State!=Near.Status.GeometryOutside)
                    { Reason=End.ReadRejected; return; }
                    if (Read.Min<Height.GuardLow || Read.Projected<Height.GuardLow || Read.Gap>Height.GuardGap)
                    { Reason=End.ReadRejected; return; }
                    if (Read.State==Near.Status.VerifiedGeometry)
                    {
                        if (_consecutive++==0) First=Last;
                        else { Second=Last; Reason=End.Pair; return; }
                    }
                    else { _consecutive=0; First=0; }
                    if (Commands>=MaxSolves || Commands>=2 && _consecutive==0) { Reason=End.Horizon; return; }
                }
                else
                {
                    // Prior to the seed the entire trajectory is native. Observing a rise needs
                    // measured geometry, not an unrelated knee command at the original entry.
                    var ev=ScreenPose(row);
                    if (ev!=Near.Status.Hold)
                    { Read=new Near.Read { State=ev }; Reason=End.Evidence; return; }
                    if (row.LoadsKnown && (Near.HasFirst(row) || row.Full)) { Reason=End.NativeAdmission; return; }
                }
                if (!row.LoadsKnown) { Reason=End.Evidence; return; }
                if (row.Loads!=Load.Collider || row.Eligible) { Reason=End.NativeAdmission; return; }
                bool returning=Seed==0 && !initial && Returning(_rose,_previous.Min,row);
                if (returning && (!captured || i.State!=Height.Status.Captured || !float.IsFinite(i.FreeSole) ||
                    i.Local!=Last || !i.Step.Matches(row.Frame.Step) || !i.Source.Matches(row.Frame.Source) || i.Foot!=row.Frame.Body))
                { Reason=End.MissingReceipt; return; }
                bool start=returning && SlowReturn(row.Min,i.FreeSole);
                bool rebound=returning && ReviewFrom!=0 && i.FreeSole>row.Min && AboveStart(i.FreeSole);
                if ((start || rebound) && policy!=Policy.Free)
                {
                    if (!float.IsFinite(i.FreeProjected)) { Reason=End.MissingReceipt; return; }
                    if (AboveStart(i.FreeProjected))
                    {
                        if (rebound)
                        {
                            if (!_previous.Identity || !row.Identity) { Reason=End.Evidence; return; }
                            SeedFromVeto=ReviewFrom;
                            start=true;
                        }
                    }
                    else if (start)
                    {
                        if (Vetoes++==0) { FirstVeto=Last; VetoFree=i.FreeSole; VetoProjected=i.FreeProjected; }
                        _lastVeto=Last;
                        start=false;
                    }
                }
                if (Seed>0 || start)
                {
                    bool first=Seed==0;
                    if (first) { Seed=Last; SeedFree=i.FreeSole; SeedProjected=i.FreeProjected; }
                    DidPlan=true;
                    Trial=Plan(row,i,first ? default : Trial.End,first);
                    if (!Trial.Issued) { Reason=End.BudgetRejected; return; }
                    Commands++; Altered|=Trial.End.Altered;
                }
                _rose|=row.Min>_entry && !initial && row.Min>_previous.Min;
                _previous=row; _old=i;
            }

            internal void Close(bool complete)
            {
                if (Reason!=End.Open) return;
                if (!complete || !_previous.Frame.ClockValid || _previous.Next!=_previous.Frame.Local+1)
                { Reason=End.Censored; return; }
                if (EndAtReceipt()) return;
                Reason=Seed==0 ? End.NoSlowReturn : End.ReleaseBeforePair;
            }
        }
    }
}
