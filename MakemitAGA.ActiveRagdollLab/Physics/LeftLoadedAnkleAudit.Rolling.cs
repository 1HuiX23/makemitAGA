using System;
using System.Text;
using UnityEngine;
using MakemitAGA.ActiveRagdollLab.Runtime;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Rise = MakemitAGA.ActiveRagdollLab.Physics.LeftSupportAnkleRise;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class LeftLoadedAnkleAudit
    {
        // One origin per positive native PRE. Up to three are awaiting responses and a
        // fourth can start while the right controller is finishing the oldest H3.
        private sealed partial class Rolling
        {
            private struct Window
            {
                internal Frame Start;
                internal int Number, Lower, Solves;
                internal OriginKind Kind;
                internal LeadGroup Group;
                internal int Bout;
                internal FiveGround History;
                internal float Forecast3;
                internal Vector3 Ankle;
                internal float Rate, Forecast;
                internal bool HistoryGround;
                internal Brake.Trial Two, Three;
                internal Observation First, Second, Third;
                internal End Closure;
                internal PointWindow Point;
            }

            private const int TailCount=3, PrefixCount=DetailCapacity-TailCount;
            private static int DetailIndex(int number) => number<=PrefixCount ? number-1 :
                PrefixCount+(number-PrefixCount-1)%TailCount;

            private readonly Window[] _live=new Window[4], _details;
            private readonly int[] _closures=new int[(int)End.Clear3+1];
            private readonly int[] _choices=new int[Enum.GetValues(typeof(Brake.Status)).Length];
            private readonly int[] _gateMasks=new int[8];
            private int _liveCount, _origins, _overflow, _complete, _threeWithin, _threeNativeMatched, _gateWithin, _gateGeometry;
            internal bool NeedsPoints => _liveCount!=0;

            private static ref Observation At(ref Window w,int horizon)
            {
                if (horizon==1) return ref w.First;
                if (horizon==2) return ref w.Second;
                return ref w.Third;
            }

            private static bool AtNextPre(ref Window w,in Frame f)
            {
                if (w.Number==0 || w.Closure!=End.Open || w.Solves==3) return false;
                return w.Solves==0 ? Same(f,w.Start) : Same(f,At(ref w,w.Solves).Interval.End);
            }

            internal void Open(in Frame f,in Interval before,in Interval now,float rate,float forecast,OriginKind kind=OriginKind.TwoStepWarning,LeadGroup group=LeadGroup.None, in LoadedAnklePoint.Motion point=default)
            {
                // Any closed window from an earlier step can no longer receive its same-step peer.
                DrainBefore(f);
                for (int j=0;j<_live.Length;j++)
                {
                    if (_live[j].Number!=0) continue;
                    _live[j]=new Window { Number=++_origins, Start=f, Lower=now.Pre.Lower, Ankle=now.Solve.After,
                        HistoryGround=NonzeroGround(before.Solve) && NonzeroGround(now.Solve), Rate=rate, Forecast=forecast,
                        Forecast3=now.Solve.After.magnitude+3f*f.Step.Dt*rate, Kind=kind, Group=group, Bout=_leadBook?.Bout??0 };
                    if (_pointMode) _live[j].Point.Motion=point;
                    if (_referenceMode) MarkOrigin(ref _live[j]);
                    _liveCount++; return;
                }
                _overflow++; // observable coverage failure if the three-horizon scheduling invariant is broken
            }

            internal bool WantsContext(in Frame f)
            {
                if (_liveCount==0) return false;
                for (int j=0;j<_live.Length;j++)
                {
                    ref var w=ref _live[j];
                    if (AtNextPre(ref w,f) && !At(ref w,w.Solves+1).Commands.Frame.ClockValid) return true;
                }
                return false;
            }

            internal void Context(in Brake.Context c,Brake.Trial? edge, in NativePair native=default)
            {
                if (_liveCount==0) return;
                for (int j=0;j<_live.Length;j++)
                {
                    ref var w=ref _live[j];
                    if (!AtNextPre(ref w,c.Frame) || c.Lower!=w.Lower) continue;
                    ref var o=ref At(ref w,w.Solves+1);
                    if (o.Commands.Frame.ClockValid) continue;
                    o.Commands=c;
                    if (_pointMode)
                    {
                        if (w.Solves==0) o.Commands.HistoryGround=w.HistoryGround;
                        w.Point.Record(w.Solves,native,c);
                        continue;
                    }
                    if (w.Solves!=0) continue;
                    o.Commands.HistoryGround=w.HistoryGround;
                    if (IsControl(w.Kind)) continue; // collect the original commands and all three native endpoints
                    w.Two=edge ?? Brake.Choose(o.Commands,w.Ankle,w.Rate);
                    w.Three=Brake.ChooseBuffered(o.Commands,w.Ankle,w.Rate);
                }
            }

            internal void Settle(in Interval interval)
            {
                if (_liveCount==0) return;
                DrainBefore(interval.End);
                for (int j=0;j<_live.Length;j++)
                {
                    ref var w=ref _live[j];
                    if (!AtNextPre(ref w,interval.Pre.Frame)) continue;
                    At(ref w,++w.Solves).Interval=interval;
                }
            }

            internal void NormalPre(in Frame f)
            {
                if (_liveCount==0) return;
                DrainBefore(f);
                for (int j=0;j<_live.Length;j++)
                {
                    ref var w=ref _live[j];
                    if (w.Number!=0 && w.Closure==End.Open && w.Solves==3 && Same(w.Third.Interval.End,f))
                        w.Closure=End.Clear3;
                }
            }

            private static int PeerStep(ref Window w,in PhysicsStepContext step)
            {
                if (w.Number==0 || !step.Valid || step.Epoch!=w.Start.Step.Epoch) return 0;
                int h=step.Sequence-w.Start.Step.Sequence;
                if (h<1 || h>3 || (w.Closure!=End.Open && h>w.Solves)) return 0;
                ref var o=ref At(ref w,h);
                return !o.RightVisited && o.Commands.Right.Foot.Valid ? h : 0;
            }

            internal bool WantsPeer(in PhysicsStepContext step)
            {
                if (_liveCount==0) return false;
                for (int j=0;j<_live.Length;j++) if (PeerStep(ref _live[j],step)!=0) return true;
                return false;
            }

            internal void Peer(in Frame f,bool captured,in Rise.Solve s)
            {
                if (_liveCount==0) return;
                for (int j=0;j<_live.Length;j++)
                {
                    ref var w=ref _live[j];
                    int h=PeerStep(ref w,f.Step);
                    if (h!=0) ReadPeer(ref At(ref w,h),f,captured,s);
                }
            }

            internal void Gate(in Frame f,int lower)
            {
                _leadBook?.Gate(f,lower);
                int mask=0;
                for (int j=0;j<_live.Length && _liveCount!=0;j++)
                {
                    ref var w=ref _live[j];
                    if (w.Number==0 || w.Closure!=End.Open || w.Solves==0 || w.Lower!=lower ||
                        !Same(At(ref w,w.Solves).Interval.End,f)) continue;
                    int h=w.Solves;
                    w.Closure=h==3 ? End.Gate3 : h==2 ? End.Gate2 : End.Gate1;
                    if (!IsControl(w.Kind)) mask|=1<<(h-1);
                }
                _gateMasks[mask]++; // overlapping origins still describe exactly one native gate
            }

            internal void Break(End reason)
            {
                _groundRun=0;
                _pointControlSeen=false;
                _leadBook?.Break(reason);
                if (_liveCount==0) return;
                for (int j=0;j<_live.Length;j++)
                    if (_live[j].Number!=0 && _live[j].Closure==End.Open) _live[j].Closure=reason;
            }

            private void DrainBefore(in Frame f)
            {
                for (int j=0;j<_live.Length;j++)
                {
                    ref var w=ref _live[j];
                    if (w.Number==0 || w.Closure==End.Open) continue;
                    var last=w.Solves==0 ? w.Start.Step : At(ref w,w.Solves).Interval.End.Step;
                    if (!last.Matches(f.Step)) Retire(ref w);
                }
            }
            internal void Seal()
            {
                for (int j=0;j<_live.Length;j++)
                    if (_live[j].Number!=0) Retire(ref _live[j]);
            }

            private static bool SameActuator(in Brake.Context origin,in Observation o)
            {
                var c=o.Commands;
                return c.Commands && o.Interval.Known && Same(c.Frame,o.Interval.Pre.Frame) &&
                    c.Lower==origin.Lower && c.Upper==origin.Upper && c.Mass==origin.Mass && c.UpperMass==origin.UpperMass &&
                    c.LowerDrag==origin.LowerDrag && c.UpperDrag==origin.UpperDrag &&
                    c.Hips.Known && c.Hips.Parent==origin.Hips.Parent && c.Hips.Right==origin.Hips.Right &&
                    c.Hips.Left==origin.Hips.Left && c.KneeLimit==origin.KneeLimit && c.HipLimit==origin.HipLimit;
            }

            // One amendment at the origin only. Each later interval inherits the velocity
            // remaining after its own drag and dt. The measured native response is held fixed.
            private static bool Conditional(ref Window w,int h,in Brake.Trial t,out Vector3 gap)
            {
                gap=default;
                if (t.State!=Brake.Status.Feasible || h>w.Solves) return false;
                ref var start=ref w.First.Commands;
                for (int n=1;n<=h;n++)
                    if (At(ref w,n).Interval.Pre.Reduced || At(ref w,n).Commands.OnPhysicalTrajectory || !SameActuator(start,At(ref w,n))) return false;
                ref var i=ref At(ref w,h).Interval;
                float first=start.Frame.Step.Dt, second=h>=2 ? w.Second.Interval.Pre.Frame.Step.Dt : 0f;
                float third=h==3 ? w.Third.Interval.Pre.Frame.Step.Dt : 0f;
                var lower=-Vector3.up*(t.DownA*Brake.Displacement(start.LowerDrag,first,second,third));
                var upper=t.UpperDeltaA*Brake.Displacement(start.UpperDrag,first,second,third);
                gap=new Vector3((i.Solve.After+lower).magnitude,
                    i.Points.Known ? (i.Points.Knee+lower-upper).magnitude : float.NaN,
                    i.Points.Known ? (i.Points.Hip+upper).magnitude : float.NaN);
                return float.IsFinite(gap.x);
            }

            private enum Native { Missing, Concurrent, StanceOrAge, PeerHistory, Hip, LeftImpulse, PeerEndpoint, PeerImpulse, Matched, PhysicalBrake, ReducedStaticTransfer }
            private static Native Comparison(ref Window w,int h)
            {
                if (h>w.Solves) return Native.Missing;
                for (int n=1;n<=h;n++) if (At(ref w,n).Interval.Pre.Reduced) return Native.ReducedStaticTransfer;
                for (int n=1;n<=h;n++) if (At(ref w,n).Commands.OnPhysicalTrajectory) return Native.PhysicalBrake;
                ref var o=ref At(ref w,h); ref var c=ref o.Commands;
                if (!SameActuator(w.First.Commands,o)) return Native.Missing;
                if (c.Concurrent) return Native.Concurrent;
                if (!c.LeftStrong || !(c.Frame.Age>=0f && c.Frame.Age<=FootContactGeometryLimits.RecoveryMaxSourceAgeSeconds)) return Native.StanceOrAge;
                if (!c.Hips.Bounded) return Native.Hip;
                if (!Brake.PeerKnown(c)) return Native.PeerHistory;
                if (h>1)
                {
                    ref var prior=ref At(ref w,h-1).Commands;
                    if (!c.Right.Foot.Follows(prior.Right.Foot) || c.RightMask!=prior.RightMask ||
                        c.Right.Foot.Active!=prior.Right.Foot.Active || c.Right.Foot.Precontact!=prior.Right.Foot.Precontact)
                        return Native.PeerHistory;
                }
                if (!NonzeroGround(o.Interval.Solve)) return Native.LeftImpulse;
                if (!o.RightVisited) return Native.PeerEndpoint;
                if (c.Right.Loaded && (!o.RightImpulseKnown || o.RightImpulse==0f)) return Native.PeerImpulse;
                return Native.Matched;
            }

            private static bool Within(in Vector3 gap,in Brake.Context c) =>
                gap.x<Brake.Gate && gap.y<c.KneeLimit && gap.z<c.HipLimit;
            private void Retire(ref Window w)
            {
                if (_pointMode)
                {
                    KeepPoint(ref w);
                    w=default; _liveCount--; return;
                }
                if (_leadBook!=null)
                {
                    _leadBook.Record(ref w);
                    w=default; _liveCount--; return;
                }
                _closures[(int)w.Closure]++; _choices[(int)w.Three.State]++;
                bool bounded=true, matched=true;
                for (int h=1;h<=w.Solves;h++)
                {
                    bool known=Conditional(ref w,h,w.Three,out var gap);
                    bounded &= known && Within(gap,w.First.Commands);
                    matched &= Comparison(ref w,h)==Native.Matched;
                    if (h==w.Solves && w.Closure is End.Gate1 or End.Gate2 or End.Gate3 && known)
                    { _gateGeometry++; if (bounded) _gateWithin++; }
                }
                if (w.Solves==3)
                {
                    _complete++;
                    if (bounded) { _threeWithin++; if (matched) _threeNativeMatched++; }
                }
                if (_referenceMode) CountReference(ref w,matched);
                // Preserve all three possible leads into a terminal gate even after a long run.
                // Windows closed together may reach this slot in a different order from their start.
                int index=DetailIndex(w.Number);
                if (_details[index].Number<w.Number) _details[index]=w;
                w=default; _liveCount--;
            }

            private static string JointMm(Vector3 gap) => Mm(gap.x)+"|"+Mm(gap.y)+"|"+Mm(gap.z);
            private static void Endpoint(StringBuilder b,ref Window w,int h)
            {
                ref var o=ref At(ref w,h);
                var i=o.Interval; var c=o.Commands;
                bool old=Conditional(ref w,h,w.Two,out var oldGap), buffered=Conditional(ref w,h,w.Three,out var newGap);
                b.Append(w.Kind==OriginKind.TwoStepWarning ? "\nLEFT_LOADED_ROLL_STEP_V042010/origin-h=" : "\nLEFT_LOADED_REFERENCE_STEP_V042020/origin-h=").Append(w.Start.Local).Append('|').Append(h)
                    .Append("/pre-end-dtMs=").Append(i.Solve.From).Append('|').Append(i.Solve.To).Append('|').Append(Mm(i.Pre.Frame.Step.Dt))
                    .Append("/source-motion-gait-ageMs=").Append(i.Pre.Frame.Source.Sequence).Append('|').Append(i.Pre.Motion).Append('|').Append(i.Pre.Gait).Append('|').Append(Mm(i.Pre.Frame.Age))
                    .Append("/actualAnkle-knee-hipMm=").Append(Mm(i.Solve.After.magnitude)).Append('|').Append(i.Points.Known ? Mm(i.Points.Knee.magnitude)+"|"+Mm(i.Points.Hip.magnitude) : "NA|NA")
                    .Append("/actualAnkle-knee-hipXYZm=").Append(V(i.Solve.After)).Append('|').Append(i.Points.Known ? V(i.Points.Knee)+"|"+V(i.Points.Hip) : "NA|NA")
                    .Append("/leftGroundY_Ns=").Append(i.Solve.ReadImpulse ? N(i.Solve.GroundY) : "NA")
                    .Append("/rightMask-visited-groundY_Ns=").Append(c.PeerMaskKnown ? ((int)c.RightMask).ToString() : "NA").Append('|').Append(o.RightVisited).Append('|').Append(o.RightImpulseKnown ? N(o.RightImpulse) : "NA")
                    .Append("/rightSettledAnkleMm=").Append(o.RightAnkleKnown ? Mm(o.RightAnkle) : "NA")
                    .Append("/rightAction-pelvisPulse-hipLN-hipRN=").Append(c.Frame.ClockValid ? c.RightDecision+"|"+c.PelvisPulse : "NA|NA").Append('|').Append(c.Hips.Known ? N(c.Hips.LeftN)+"|"+N(c.Hips.RightN) : "NA|NA")
                    .Append("/nativeEvidence=").Append(Comparison(ref w,h))
                    .Append("/conditionalTwoAnkle-knee-hipMm=").Append(old ? JointMm(oldGap) : "NA|NA|NA")
                    .Append("/conditionalThreeAnkle-knee-hipMm=").Append(buffered ? JointMm(newGap) : "NA|NA|NA")
                    .Append("/threeGateMarginMm=").Append(buffered ? Mm(Brake.Gate-newGap.x) : "NA");
            }

            internal void Append(StringBuilder b,int pairs)
            {
                for (int j=0;j<Math.Min(_origins,DetailCapacity);j++)
                {
                    int number=j<PrefixCount ? j+1 : Math.Max(PrefixCount+1,_origins-TailCount+1)+j-PrefixCount;
                    ref var w=ref _details[DetailIndex(number)];
                    if (w.Number!=number) continue;
                    ref var c=ref w.First.Commands;
                    b.Append(_referenceMode ? "\nLEFT_LOADED_REFERENCE_V042020/epoch-shared-local-source-root-lower-foot-floor=" : "\nLEFT_LOADED_ROLL_V042010/epoch-shared-local-source-root-lower-foot-floor=").Append(w.Start.Step.Epoch).Append('|').Append(w.Start.Step.Sequence).Append('|').Append(w.Start.Local).Append('|').Append(w.Start.Source.Sequence).Append('|').Append(w.Start.Root).Append('|').Append(w.Lower).Append('|').Append(w.Start.Body).Append('|').Append(w.Start.Floor)
                        .Append("/gap-forecast2Mm=").Append(Mm(w.Ankle.magnitude)).Append('|').Append(Mm(w.Forecast)).Append("/rateMps=").Append(N(w.Rate))
                        .Append("/closure-solves=").Append(w.Closure).Append('|').Append(w.Solves)
                        .Append("/two-three=").Append(IsControl(w.Kind) ? "ReferenceOnly" : w.Two.State.ToString()).Append('|').Append(IsControl(w.Kind) ? "ReferenceOnly" : w.Three.State.ToString())
                        .Append("/two-threeDownA=").Append(w.Two.State==Brake.Status.Feasible ? N(w.Two.DownA) : "NA").Append('|').Append(w.Three.State==Brake.Status.Feasible ? N(w.Three.DownA) : "NA")
                        .Append("/ankleXYZm=").Append(V(w.Ankle)).Append("/originDtMs=").Append(Mm(w.Start.Step.Dt))
                        .Append("/raw-issued-cap=").Append(c.Commands ? V(c.Raw)+"|"+V(c.Issued)+"|"+N(c.Cap) : "NA|NA|NA")
                        .Append("/normal-lowerV-knownLowerJ-kneeJ-upperJ=").Append(c.Commands ? V(c.Normal)+"|"+V(c.LowerV)+"|"+V(c.KnownImpulse)+"|"+V(c.KneeImpulse)+"|"+V(c.UpperImpulse) : "NA|NA|NA|NA|NA")
                        .Append("/knee-kneeV-hip-hipV=").Append(c.Commands ? V(c.Knee)+"|"+V(c.KneeV)+"|"+V(c.Hip)+"|"+V(c.HipV) : "NA|NA|NA|NA")
                        .Append("/mass-upperMass-drag-upperDrag=").Append(c.Commands ? N(c.Mass)+"|"+N(c.UpperMass)+"|"+N(c.LowerDrag)+"|"+N(c.UpperDrag) : "NA|NA|NA|NA")
                        .Append("/sphereDownA-speedLimitA-ankleNeedA=").Append(w.Three.BudgetKnown ? N(w.Three.Available)+"|"+N(w.Three.VelocityLimit) : "NA|NA").Append('|').Append(w.Three.AnkleNeedKnown ? N(w.Three.AnkleNeed) : "NA")
                        .Append("/threeForecastAnkleMm=").Append(w.Three.State==Brake.Status.Feasible ? Mm(w.Three.Ankle1)+"|"+Mm(w.Three.Ankle2)+"|"+Mm(w.Three.Ankle3) : "NA|NA|NA");
                    if (_referenceMode) AppendOrigin(b,w);
                    bool walkingControl=_referenceMode && w.Kind==OriginKind.MotionControl && w.Closure==End.Clear3 && w.Solves==3;
                    if (walkingControl)
                        for (int h=1;h<=3;h++)
                        {
                            ref readonly var i=ref At(ref w,h).Interval;
                            walkingControl &= Comparison(ref w,h)==Native.Matched && i.Solve.GroundY>0f && i.Points.Known &&
                                Within(new Vector3(i.Solve.After.magnitude,i.Points.Knee.magnitude,i.Points.Hip.magnitude),w.First.Commands);
                        }
                    for (int h=1;h<=w.Solves;h++)
                    {
                        Endpoint(b,ref w,h);
                        if (walkingControl) new TravelRow(At(ref w,h).Interval).Append(b,w.Start.Local,"MotionControl","Clear3");
                    }
                }
                if (_referenceMode) { AppendReferenceSummary(b,pairs); return; }
                b.Append("\nLEFT_LOADED_ROLL_SUMMARY_V042010/pairs-origins=").Append(pairs).Append('|').Append(_origins)
                    .Append("/threeSolved-within-withNativeEvidence=").Append(_complete).Append('|').Append(_threeWithin).Append('|').Append(_threeNativeMatched)
                    .Append("/gateAnkleKnown-withinAllJointsThroughGate=").Append(_gateGeometry).Append('|').Append(_gateWithin)
                    .Append("/uniqueGateLeadMasks0to7=").Append(string.Join("|",_gateMasks))
                    .Append("/active-overflow=").Append(_liveCount).Append('|').Append(_overflow)
                    .Append("/detailOmitted=").Append(Math.Max(0,_origins-DetailCapacity)).Append("/closures=");
                foreach (End end in Enum.GetValues(typeof(End))) if (end!=End.Open && _closures[(int)end]>0) b.Append(end).Append('=').Append(_closures[(int)end]).Append(',');
                b.Append("/bufferedChoices=");
                foreach (Brake.Status status in Enum.GetValues(typeof(Brake.Status))) if (_choices[(int)status]>0) b.Append(status).Append('=').Append(_choices[(int)status]).Append(',');
                b.Append("/targetsMm=29.90|29.00/horizons=2|3/authority=READ_ONLY_SINGLE_PULSE/conditional=FROZEN_OTHER_INPUTS_AND_CONTACT_RESPONSE");
            }
        }
    }
}
