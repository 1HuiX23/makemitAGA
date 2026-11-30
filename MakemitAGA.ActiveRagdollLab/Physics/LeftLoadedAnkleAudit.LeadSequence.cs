using System;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Motion = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.SourceKind;
using Rise = MakemitAGA.ActiveRagdollLab.Physics.LeftSupportAnkleRise;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class LeftLoadedAnkleAudit
    {
        private struct Offset
        {
            internal Vector3 Position, Velocity;
            internal void Advance(Vector3 acceleration,float dt,float drag)
            {
                Velocity=(Velocity+dt*acceleration)*MathF.Max(0f,1f-drag*dt);
                Position+=dt*Velocity;
            }
        }

        private static Brake.Context Rebase(in Brake.Context original,in Offset lower,in Offset upper)
        {
            var c=original;
            Vector3 dp=lower.Position-upper.Position, dv=lower.Velocity-upper.Velocity;
            c.Knee+=dp; c.KneeV+=dv; c.Hip+=upper.Position; c.HipV+=upper.Velocity;
            c.LowerV+=lower.Velocity;
            var feedback=-dp*KneeSupportNormalFeedback.PositionSpring-dv*KneeSupportNormalFeedback.VelocityDamper;
            c.Raw+=KneeSupportNormalFeedback.Raw(feedback,-dp,-dv,c.Normal,c.Mass,c.UpperMass);
            c.Issued=Vector3.ClampMagnitude(c.Raw,c.Cap);
            c.KneeImpulse=c.Issued*(c.Mass*c.Frame.Step.Dt);
            c.UpperImpulse=-Vector3.Dot(c.KneeImpulse,c.Normal)*c.Normal;
            c.KnownImpulse+=c.KneeImpulse-original.KneeImpulse;
            return c;
        }


        private enum KneePhase { Ordinary, Brake, Limit1, Limit2, Carry, ReturnCheck }
        private enum TurnLane { None, Confirmed, FiveLoads }
        private struct NativePair
        {
            internal KneePhase Phase;
            internal Brake.Issue Issue;
            internal Brake.Trial Trial;
            internal bool Known => Issue is Brake.Issue.None or Brake.Issue.Applied or Brake.Issue.Rejected or Brake.Issue.Observed;
        }

        // Context carries the pristine, already issued knee command. These receipts identify what
        // the force owners subsequently added on THIS solve. A failed pair has no reconstructible net.
        private NativePair NativePairAt(in Brake.Context c)
        {
            if (Brake.Failed(_fatal)) return new NativePair { Issue=_fatal };
            if (_activePhysical<0) return default;
            ref var e=ref _physical[_activePhysical];
            if (Same(e.Origin,c.Frame))
                return new NativePair { Phase=KneePhase.Brake, Trial=e.Trial,
                    Issue=e.Consumed ? e.Issue : Brake.Issue.OwnerUnavailable };
            int h=c.Frame.Local-e.Origin.Local;
            if (e.Solves!=h || h is <1 or >3 || e.Last!=c.Frame.Local || e.Origin.Step.Epoch!=c.Frame.Step.Epoch) return default;
            ref var s=ref LimitSlot(ref e,h);
            if (s.Local==0) return default;
            return new NativePair { Phase=h==1 ? KneePhase.Limit1 : h==2 ? KneePhase.Limit2 : KneePhase.Carry,
                Issue=s.Local==c.Frame.Local && s.Source==c.Frame.Source.Sequence ? s.Issue : Brake.Issue.OwnerUnavailable, Trial=s.Trial };
        }

        // Capture only prospectively selected Early bouts. Evaluate at report time, after both feet
        // have supplied their endpoints. This observer has no force owner and cannot submit a pair.
        private sealed partial class LeadSequence
        {
            private const int Horizon=8;
            private sealed class Window
            {
                internal Frame Start, Last;
                internal int Lower, Count, Entry;
                internal float Rate;
                internal Vector3 OriginAnkle;
                internal string End;
                internal bool Gate, Released;
                internal readonly Row[] Rows;
                internal Window(int horizon) { Rows=new Row[horizon]; }
            }
            private struct Row
            {
                internal Observation Read;
                internal NativePair Native;
            }
            private readonly Window[] _windows=new Window[DetailCapacity];
            private readonly Brake.Mode _reserve;
            private Window _active, _latest, _previous;
            private int _count, _omitted;
            internal bool Active => _active!=null;
            private readonly TurnLane _turn;
            internal LeadSequence(Brake.Mode reserve,TurnLane turn=TurnLane.None) { _reserve=reserve; _turn=turn; }

            internal void Start(in Frame f,in Interval now,float rate,int entry=0)
            {
                Close("NewEarly");
                if (_count==_windows.Length) { _omitted++; return; }
                _previous=_latest;
                _active=_latest=new Window(_turn==TurnLane.None ? Horizon : 16) { Start=f, Last=f, Entry=entry, Lower=now.Pre.Lower, Rate=rate, OriginAnkle=now.Solve.After };
                _windows[_count++]=_active;
            }
            internal bool WantsCommand(in Frame f) => Active && Same(_active.Last,f) && _active.Count<_active.Rows.Length &&
                !_active.Rows[_active.Count].Read.Commands.Frame.ClockValid;
            internal void Command(in Brake.Context c,in NativePair native)
            {
                if (!WantsCommand(c.Frame) || _active.Lower!=c.Lower) return;
                ref var row=ref _active.Rows[_active.Count];
                row.Read.Commands=c; row.Native=native;
            }
            internal void Settle(in Interval i)
            {
                if (!Active) return;
                if (!Same(_active.Last,i.Pre.Frame) || _active.Lower!=i.Pre.Lower) { Close("Clock"); return; }
                ref var o=ref _active.Rows[_active.Count++].Read;
                o.Interval=i;
                if (o.RightVisited && (!o.RightEndStep.Matches(i.End.Step) || !o.RightEndSource.Matches(i.End.Source)))
                    o.RightVisited=o.RightAnkleKnown=o.RightImpulseKnown=false;
                _active.Last=i.End;
                if (FootLandingOpportunityAudit.ClassifySource(i.Pre.Motion)!=Motion.Motion) Close("MotionExit");
                else if (!i.Solve.ReadImpulse || !float.IsFinite(i.Solve.GroundY)) Close("GroundUnread");
                else if (i.Solve.GroundY<=0f) Close("NonPositiveGround");
                else if (_active.Count==_active.Rows.Length) Close("Horizon");
            }
            private static int PeerIndex(Window w,in PhysicsStepContext step)
            {
                if (w==null || step.Epoch!=w.Start.Step.Epoch) return -1;
                int index=step.Sequence-w.Start.Step.Sequence-1;
                if (index<0 || index>=w.Rows.Length || index>w.Count) return -1;
                ref var o=ref w.Rows[index].Read;
                return o.Commands.Right.Foot.Valid && !o.RightVisited ? index : -1;
            }
            internal bool WantsPeer(in PhysicsStepContext step) => PeerIndex(_latest,step)>=0 || PeerIndex(_previous,step)>=0;
            private static void Peer(Window w,in Frame f,bool captured,in Rise.Solve solve)
            {
                int index=PeerIndex(w,f.Step);
                if (index<0) return;
                ref var o=ref w.Rows[index].Read;
                if (o.Interval.Known && (!o.Interval.End.Step.Matches(f.Step) || !o.Interval.End.Source.Matches(f.Source))) return;
                ReadPeer(ref o,f,captured,solve);
            }
            internal void Peer(in Frame f,bool captured,in Rise.Solve solve)
            { Peer(_latest,f,captured,solve); Peer(_previous,f,captured,solve); }
            internal void ReleaseAt(in Frame f,int lower)
            {
                if (_latest==null || _latest.Lower!=lower || !Same(_latest.Last,f) ||
                    (_latest!=_active && _latest.End is not ("Horizon" or "NonPositiveGround" or "GroundUnread" or "MotionExit" or "AnkleGate" or "Release"))) return;
                _latest.Released=true;
                if (Active) Close("Release");
            }
            internal void Gate(in Frame f,int lower)
            {
                if (_latest==null || (_latest!=_active && _latest.End is not ("Horizon" or "GroundUnread" or "NonPositiveGround" or "MotionExit") && !(_turn!=TurnLane.None && _latest.End=="Release")) ||
                    lower!=_latest.Lower || !Same(_latest.Last,f) || (_latest.Count==0 && _turn==TurnLane.None)) return;
                _latest.Gate=true;
                if (Active) Close("AnkleGate"); else _latest.End="AnkleGate";
            }
            private void Close(string reason)
            {
                if (!Active) return;
                _active.End=reason; _active=null;
            }
            internal void Break(End reason) { if (Active) Close(reason.ToString()); }

            [Flags]
            private enum EndpointLimit { None=0, Ankle=1, Knee=2, Hip=4 }

            private struct Replay
            {
                internal Offset Lower, Upper;
                internal Vector3 Before, After;
                internal float PreviousDt;
                internal Brake.Context Previous;
                internal CarryFollowUp FollowUp;
                internal int Count, FirstOver, NativeReturn, CandidateReturn;
                internal EndpointLimit FirstOverJoint;
                internal bool FirstApplied, SecondApplied, FirstReserve, NativeAmended;
            }

            private static bool SameOwners(in Brake.Context a,in Brake.Context b) =>
                a.Frame.Follows(b.Frame) && a.Right.Foot.Follows(b.Right.Foot) && a.Lower==b.Lower && a.Upper==b.Upper &&
                a.Hips.Parent==b.Hips.Parent && a.Hips.Right==b.Hips.Right && a.Mass==b.Mass && a.UpperMass==b.UpperMass &&
                a.LowerDrag==b.LowerDrag && a.UpperDrag==b.UpperDrag;

            private static string Evidence(in Row row,in Replay r,ref Brake.Context c)
            {
                ref readonly var o=ref row.Read;
                ref readonly var i=ref o.Interval;
                if (i.Pre.Reduced) return "ReducedStaticTransfer";
                if (!c.Frame.ClockValid || !c.Commands) return "MissingCommand";
                if (!Same(c.Frame,i.Pre.Frame) || c.Lower!=i.Pre.Lower || c.Frame.Step.Dt>.1f ||
                    (r.Count>0 && !SameOwners(c,r.Previous))) return "ClockOrOwner";
                if (!row.Native.Known || (row.Native.Issue==Brake.Issue.Applied && !Brake.ValidPair(c,row.Native.Trial)))
                    return "NativePairUnknown";
                if (r.Count==0 && (c.OnPhysicalTrajectory || row.Native.Issue==Brake.Issue.Applied)) return "OriginAlreadyAmended";
                if (FootLandingOpportunityAudit.ClassifySource(i.Pre.Motion)!=Motion.Motion) return "MotionExit";
                if (!i.Solve.ReadImpulse || !(float.IsFinite(i.Solve.GroundY) && i.Solve.GroundY>0f)) return "Ground";
                if (!i.Points.Known || !HipPointPairMobility.V(i.Points.Knee) || !HipPointPairMobility.V(i.Points.Hip)) return "JointEndpoint";
                if (!Brake.RightUnloaded(c) || !o.RightVisited || !o.RightEndStep.Matches(i.End.Step) || !o.RightEndSource.Matches(i.End.Source) ||
                    !o.RightAnkleKnown || !float.IsFinite(o.RightAnkle)) return "PeerMissingOrLoaded";
                if (o.RightAnkle>=Brake.Gate) return "PeerGate";
                c.HistoryGround=true; // The selector checked the required positive prefix. Each replayed solve closes with positive ground impulse.
                var valid=Brake.ValidateCommand(c,i.Solve.Before);
                if (valid!=Brake.Status.Feasible) return "Native"+valid;
                // A pristine paired receipt must also agree with the measured knee point velocities
                // before its PD derivative can be reused on a displaced state.
                var expected=KneeSupportNormalFeedback.Raw(c.Raw,-c.Knee,-c.KneeV,c.Normal,c.Mass,c.UpperMass);
                float tolerance=.0002f*(1f+MathF.Abs(Vector3.Dot(c.Raw,c.Normal)));
                return (expected-c.Raw).magnitude<=tolerance ? null : "NativeKneeFeedback";
            }

            private Brake.Trial Choose(KneePhase phase,in Brake.Context c,float rate,ref Replay r,out Brake.Status reserve)
            {
                reserve=Brake.Status.Missing;
                if (phase==KneePhase.Brake) return _turn==TurnLane.None
                    ? Brake.ChooseBuffered(c,r.After,rate) : Brake.ChooseTurnPrefix(c,r.After,rate);
                if (phase==KneePhase.Ordinary) return default;
                var limit=Brake.ChooseUpwardLimit(c,r.Before,r.After);
                if (phase!=KneePhase.Limit2 && _reserve!=Brake.Mode.Off)
                {
                    var extra=Brake.ChooseReserve(c,r.Before,r.After,r.PreviousDt,limit,phase==KneePhase.Limit1,out _,out _);
                    reserve=extra.State;
                    if (phase==KneePhase.Limit1) r.FirstReserve=extra.State==Brake.Status.Feasible;
                    if (phase==KneePhase.Carry || (_reserve==Brake.Mode.Apply && extra.State==Brake.Status.Feasible)) return extra;
                }
                return limit;
            }

            private static KneePhase Phase(int h,in Replay r) => h switch {
                0 => KneePhase.Brake, 1 => KneePhase.Limit1, 2 => KneePhase.Limit2,
                3 when r.FirstApplied && r.SecondApplied && r.FirstReserve => KneePhase.Carry,
                _ => KneePhase.Ordinary
            };

            private string Step(StringBuilder b,Window w,int h,ref Replay r,bool compareCarry=false)
            {
                ref var row=ref w.Rows[h];
                ref readonly var i=ref row.Read.Interval;
                var original=row.Read.Commands;
                if (_turn!=TurnLane.None && h==0 && (!i.Pre.Frame.CurrentGait || !i.Pre.Strong || !LeftTurnLoadPrefix.TurnOrStart(i.Pre.Motion)))
                    return "SeedNoLongerTurning";
                var failure=Evidence(row,r,ref original);
                if (failure!=null) return failure;
                var c=Rebase(original,r.Lower,r.Upper);
                var valid=Brake.ValidateCommand(c,r.After);
                if (valid!=Brake.Status.Feasible) return "Candidate"+valid;
                var phase=Phase(h,r);
                if (compareCarry && h==4 && r.FollowUp.ExtraPre!=0) phase=KneePhase.ReturnCheck;
                var decision=default(CarryDecision);
                Brake.Status reserve=Brake.Status.Missing;
                var trial=compareCarry && (phase is KneePhase.Carry or KneePhase.ReturnCheck)
                    ? ChooseCarry(phase,c,r,out decision)
                    : Choose(phase,c,w.Rate,ref r,out reserve);
                bool amplitude=trial.State==Brake.Status.Feasible && (phase!=KneePhase.Carry || _reserve==Brake.Mode.Apply);
                if (amplitude && !Brake.ValidPair(c,trial)) return "CandidatePairInvalid";
                if (h==0 && !amplitude) return "Seed"+trial.State;
                if (phase!=KneePhase.Ordinary && !amplitude && trial.State is not (Brake.Status.NoUpwardCommand or
                    Brake.Status.AnkleNotSeparating or Brake.Status.SpeedLimit or Brake.Status.Budget or Brake.Status.KneeLimit or
                    Brake.Status.HipLimit or Brake.Status.WithinReserve or Brake.Status.Feasible or Brake.Status.AnkleDirection))
                    return "Candidate"+trial.State;
                if (h==1) r.FirstApplied=amplitude;
                if (h==2) r.SecondApplied=amplitude;
                var nativeNet=row.Native.Issue==Brake.Issue.Applied ? row.Native.Trial.Net : original.Issued;
                var candidateNet=amplitude ? trial.Net : c.Issued;
                // Subtract the native FINAL pair, including its Upper reaction, exactly once.
                var change=candidateNet-nativeNet;
                float dt=c.Frame.Step.Dt;
                r.Lower.Advance(change,dt,c.LowerDrag);
                r.Upper.Advance(-Vector3.Dot(change,c.Normal)*(c.Mass/c.UpperMass)*c.Normal,dt,c.UpperDrag);
                r.Before=r.After; r.After=i.Solve.After+r.Lower.Position;
                var knee=i.Points.Knee+r.Lower.Position-r.Upper.Position;
                var hip=i.Points.Hip+r.Upper.Position;
                float ankle=r.After.magnitude, kneeGap=knee.magnitude, hipGap=hip.magnitude;
                if (!float.IsFinite(ankle) || !float.IsFinite(kneeGap) || !float.IsFinite(hipGap)) return "NonfiniteEndpoint";
                if (r.FirstOver==0 && (ankle>=Brake.Gate || kneeGap>=c.KneeLimit || hipGap>=c.HipLimit))
                {
                    r.FirstOver=i.End.Local;
                    if (ankle>=Brake.Gate) r.FirstOverJoint|=EndpointLimit.Ankle;
                    if (kneeGap>=c.KneeLimit) r.FirstOverJoint|=EndpointLimit.Knee;
                    if (hipGap>=c.HipLimit) r.FirstOverJoint|=EndpointLimit.Hip;
                }
                float nativeNormal=Vector3.Dot(nativeNet,c.Normal), candidateNormal=Vector3.Dot(candidateNet,c.Normal);
                if (r.NativeAmended && r.NativeReturn==0 && row.Native.Phase==KneePhase.Ordinary && nativeNormal>0f) r.NativeReturn=c.Frame.Local;
                r.NativeAmended|=row.Native.Issue==Brake.Issue.Applied;
                if (r.CandidateReturn==0 && phase==KneePhase.Ordinary && candidateNormal>0f) r.CandidateReturn=c.Frame.Local;
                if (compareCarry)
                {
                    r.FollowUp.Observe(phase,decision,amplitude,c.Frame.Local,i.End.Local,candidateNormal,r.Before.magnitude,ankle);
                    AppendCarryStep(b,w.Start.Local,c.Frame.Local,i.End.Local,phase,decision,amplitude,c,candidateNormal,
                        r.Before.magnitude,ankle,kneeGap,hipGap,row.Read.RightAnkle);
                }
                else if (_turn!=TurnLane.None)
                {
                    b.Append("\nLEFT_SUPPORT_RISE_TURN_STEP_V042340/lane=").Append(_turn)
                        .Append("/entry-origin-pre-end=").Append(w.Entry).Append('|').Append(w.Start.Local).Append('|').Append(c.Frame.Local).Append('|').Append(i.End.Local)
                        .Append("/nativePhase-issue=").Append(row.Native.Phase).Append('|').Append(row.Native.Issue)
                        .Append("/candidatePhase-choice-amended=").Append(phase).Append('|').Append(trial.State).Append('|').Append(amplitude)
                        .Append("/nativeNet-candidateNet-requestedDownA=").Append(V(nativeNet)).Append('|').Append(V(candidateNet)).Append('|').Append(amplitude ? N(trial.DownA) : "NA")
                        .Append("/native-candidateAnkle-knee-hip-peerMm=").Append(Mm(i.Solve.After.magnitude)).Append('|').Append(Mm(ankle)).Append('|')
                        .Append(Mm(kneeGap)).Append('|').Append(Mm(hipGap)).Append('|').Append(Mm(row.Read.RightAnkle))
                        .Append("/nativeGroundNs=").Append(N(i.Solve.GroundY));
                }
                else b.Append("\nLEFT_LEAD_SEQUENCE_STEP_V042110/origin-pre-end=").Append(w.Start.Local).Append('|').Append(c.Frame.Local).Append('|').Append(i.End.Local)
                    .Append("/nativePhase-issue=").Append(row.Native.Phase).Append('|').Append(row.Native.Issue)
                    .Append("/nativeChoice=").Append(row.Native.Trial.State)
                    .Append("/candidatePhase-choice-reserve-amended=").Append(phase).Append('|').Append(trial.State).Append('|').Append(reserve).Append('|').Append(amplitude)
                    .Append("/normalA-nativeOrdinary-nativeNet-candidateOrdinary-candidateNet=").Append(N(Vector3.Dot(original.Issued,c.Normal))).Append('|')
                    .Append(N(nativeNormal)).Append('|').Append(N(Vector3.Dot(c.Issued,c.Normal))).Append('|').Append(N(candidateNormal))
                    .Append("/ankleMm-native-candidate=").Append(Mm(i.Solve.After.magnitude)).Append('|').Append(Mm(ankle))
                    .Append("/candidateKnee-hip-nativeRightAnkleMm=").Append(Mm(kneeGap)).Append('|').Append(Mm(hipGap)).Append('|').Append(Mm(row.Read.RightAnkle))
                    .Append("/leftGroundNs=").Append(N(i.Solve.GroundY))
                    .Append("/nativeHipRatioL-R=").Append(N(original.Hips.LeftRatio)).Append('|').Append(N(original.Hips.RightRatio));
                r.Count++; r.Previous=original; r.PreviousDt=dt;
                return null;
            }

            internal void Append(StringBuilder b)
            {
                int gates=0, through=0, within=0;
                bool compareCarry=_reserve==Brake.Mode.Apply;
                var totals=new CarryTotals();
                for (int n=0;n<_count;n++)
                {
                    var w=_windows[n]; var r=new Replay { After=w.OriginAnkle };
                    var candidate=r;
                    string cut=null, candidateCut=null;
                    for (int h=0;h<w.Count;h++)
                    {
                        if (cut==null) cut=Step(b,w,h,ref r);
                        // Both paths share the first three commands. Beyond that point a rejected
                        // budget, missing receipt or limit crossing belongs to its own trajectory.
                        if (!compareCarry) { if (cut!=null) break; continue; }
                        if (h<3) { candidate=r; candidateCut=cut; }
                        else if (candidateCut==null) candidateCut=Step(b,w,h,ref candidate,compareCarry:true);
                        if (cut!=null && candidateCut!=null) break;
                    }
                    bool complete=w.Gate && cut==null && r.Count==w.Count && r.Count>0;
                    if (w.Gate) gates++;
                    if (complete) through++;
                    if (complete && r.FirstOver==0) within++;
                    b.Append("\nLEFT_LEAD_SEQUENCE_WINDOW_V042110/origin-end=").Append(w.Start.Local).Append('|').Append(w.Last.Local)
                        .Append("/closure=").Append(w.End ?? "Active").Append("/solves-replayed=").Append(w.Count).Append('|').Append(r.Count)
                        .Append("/cut=").Append(cut ?? "None").Append("/cutPre=").Append(cut!=null ? w.Rows[r.Count].Read.Interval.Pre.Frame.Local : 0).Append("/firstOver-nativePositiveOrdinary-candidatePositiveOrdinary=")
                        .Append(r.FirstOver).Append('|').Append(r.NativeReturn).Append('|').Append(r.CandidateReturn)
                        .Append("/gateResult=").Append(!w.Gate ? "NoNativeGate" : r.FirstOver>0 ? "OverLimit" : !complete ? "Incomplete" : "ConditionallyWithin");
                    if (compareCarry) AppendCarryWindow(b,w,r,candidate,candidateCut,ref totals);
                }
                b.Append("\nLEFT_LEAD_SEQUENCE_SUMMARY_V042110/early-recorded-omitted=").Append(_count+_omitted).Append('|').Append(_count).Append('|').Append(_omitted)
                    .Append("/nativeGates-through-within=").Append(gates).Append('|').Append(through).Append('|').Append(within)
                    .Append("/authority=READ_ONLY/held=CONTACT_IMPULSE_FOOT_PELVIS_ROTATION_OTHER_COMMANDS");
                if (compareCarry) totals.Append(b,_count,_omitted,_reserve);
            }
        }
    }
}
