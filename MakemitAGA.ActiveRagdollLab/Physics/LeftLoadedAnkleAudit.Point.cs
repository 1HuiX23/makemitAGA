using System;
using System.Text;
using System.Collections.Generic;
using UnityEngine;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Rise = MakemitAGA.ActiveRagdollLab.Physics.LeftSupportAnkleRise;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class LeftLoadedAnkleAudit
    {
        private sealed partial class Rolling
        {
            private readonly bool _pointMode;
            private bool _pointControlSeen;
            private int _pointMeasureMissing;

            private struct PointReceipt
            {
                internal bool Known, Amended;
                internal Vector3 Final;
            }

            private struct PointWindow
            {
                internal LoadedAnklePoint.Motion Motion;
                private PointReceipt _first, _second, _third;
                internal void Record(int index,in NativePair pair,in Brake.Context c)
                {
                    bool applied=pair.Issue==Brake.Issue.Applied;
                    var receipt=new PointReceipt { Known=c.Commands && pair.Known && (!applied || Brake.ValidPair(c,pair.Trial)),
                        Amended=applied, Final=applied ? pair.Trial.Net : c.Issued };
                    if (index==0) _first=receipt;
                    else if (index==1) _second=receipt;
                    else _third=receipt;
                }
                internal PointReceipt At(int h) => h==1 ? _first : h==2 ? _second : _third;
            }

            internal void SelectPoint(in Frame f,in Interval previous,in Interval now,float rate,float forecast)
            {
                if (!Rise.IsMoving(now.Pre.Motion) || !Rise.IsMoving(previous.Pre.Motion) ||
                    !NonzeroGround(previous.Solve) || previous.Solve.GroundY<=0f ||
                    !NonzeroGround(now.Solve) || now.Solve.GroundY<=0f)
                { _pointControlSeen=false; return; }
                if (!LoadedAnklePoint.Measure(now.Solve,now.Pre.Frame.Step.Dt,out var motion))
                { _pointMeasureMissing++; return; }
                bool near=LoadedAnklePoint.NearGate(motion,now.Solve.After,f.Step.Dt);
                if (!near && _pointControlSeen) return;
                if (!near) _pointControlSeen=true;
                Open(f,previous,now,rate,forecast,near ? OriginKind.ThreeStepLead : OriginKind.MotionControl,point:motion);
            }

            private void KeepPoint(ref Window w)
            {
                int slot=DetailIndex(w.Number);
                if (_details[slot].Number<w.Number) _details[slot]=w;
            }

            // Reconstruct the already issued lower/upper pair. Additional force is relative
            // to this final command, even on a solve amended by the existing physical brake.
            private static Brake.Context Published(in Brake.Context pristine,in PointReceipt receipt)
            {
                var c=pristine;
                if (!receipt.Amended) return c;
                c.Raw=c.Issued=receipt.Final;
                c.KneeImpulse=receipt.Final*(c.Mass*c.Frame.Step.Dt);
                c.UpperImpulse=-Vector3.Dot(c.KneeImpulse,c.Normal)*c.Normal;
                c.KnownImpulse+=c.KneeImpulse-pristine.KneeImpulse;
                return c;
            }

            private struct PointReadback
            {
                internal Offset Lower, Upper;
                internal float Ankle, Knee, Hip;
                internal int Reads, FirstOver;
                internal bool PeerAndGround;
                internal string Cut;
            }

            private static bool SupportAt(ref Window w,int h,in Observation o)
            {
                var c=o.Commands;
                if (!c.LeftStrong || !(c.Frame.Age>=0f && c.Frame.Age<=FootContactGeometryLimits.RecoveryMaxSourceAgeSeconds) ||
                    !Rise.IsMoving(o.Interval.Pre.Motion) || !c.Hips.Bounded || !Brake.RightUnloaded(c) || c.Concurrent ||
                    !o.RightVisited || !o.RightEndStep.Matches(o.Interval.End.Step) || !o.RightEndSource.Matches(o.Interval.End.Source) ||
                    !o.RightAnkleKnown || !(o.RightAnkle<Brake.Gate) || !NonzeroGround(o.Interval.Solve) || o.Interval.Solve.GroundY<=0f) return false;
                return h==1 || c.Right.Foot.Follows(At(ref w,h-1).Commands.Right.Foot);
            }

            private static string AdvancePoint(ref Window w,int h,in Brake.Trial pulse,ref PointReadback result)
            {
                ref var o=ref At(ref w,h);
                var c=o.Commands;
                ref var i=ref o.Interval;
                var receipt=w.Point.At(h);
                if (!receipt.Known || !SameActuator(w.First.Commands,o) || !i.Points.Known ||
                    !HipPointPairMobility.V(i.Points.Knee) || !HipPointPairMobility.V(i.Points.Hip)) return "MissingCommandOrEndpoint";
                result.PeerAndGround &= SupportAt(ref w,h,o);
                Vector3 net;
                if (h==1) net=pulse.Net;
                else
                {
                    if (receipt.Amended) return "LaterPhysicalAmendment";
                    c.HistoryGround=true;
                    if (Brake.ValidateCommand(c,i.Solve.Before)!=Brake.Status.Feasible) return "NativeCommandOrContext";
                    var originalFeedback=KneeSupportNormalFeedback.Raw(c.Raw,-c.Knee,-c.KneeV,c.Normal,c.Mass,c.UpperMass);
                    if (!HipPointPairMobility.V(originalFeedback) || (originalFeedback-c.Raw).magnitude>
                        .0002f*(1f+MathF.Abs(Vector3.Dot(c.Raw,c.Normal)))) return "KneeFeedback";
                    var shifted=Rebase(c,result.Lower,result.Upper);
                    if (!HipPointPairMobility.V(shifted.Issued) || shifted.Issued.magnitude>c.Cap+.00001f) return "KneeBudget";
                    net=shifted.Issued;
                }
                var change=net-receipt.Final;
                float dt=c.Frame.Step.Dt;
                result.Lower.Advance(change,dt,c.LowerDrag);
                result.Upper.Advance(-Vector3.Dot(change,c.Normal)*c.Normal*(c.Mass/c.UpperMass),dt,c.UpperDrag);
                float ankle=(i.Solve.After+result.Lower.Position).magnitude;
                float knee=(i.Points.Knee+result.Lower.Position-result.Upper.Position).magnitude;
                float hip=(i.Points.Hip+result.Upper.Position).magnitude;
                if (!float.IsFinite(ankle) || !float.IsFinite(knee) || !float.IsFinite(hip)) return "Nonfinite";
                result.Ankle=ankle; result.Knee=knee; result.Hip=hip; result.Reads=h;
                if (result.FirstOver==0 && (ankle>=Brake.Gate || knee>=c.KneeLimit || hip>=c.HipLimit)) result.FirstOver=h;
                return null;
            }

            // An overlapping warning may use the same native solve at H1, H2 and H3.
            // Retain its input once during report assembly, after all callbacks have closed.
            private static void AppendPointInput(StringBuilder b,in Observation o,in PointReceipt receipt,string tag="LEFT_LOADED_POINT_INPUT_V042300")
            {
                ref readonly var i=ref o.Interval;
                ref readonly var c=ref o.Commands;
                b.Append('\n').Append(tag).Append("/epoch-shared-local-source=").Append(i.Pre.Frame.Step.Epoch).Append('|')
                    .Append(i.Pre.Frame.Step.Sequence).Append('|').Append(i.Solve.From).Append('|').Append(i.Pre.Frame.Source.Sequence)
                    .Append("/root-lower-upper-shoe-floor=").Append(i.Pre.Frame.Root).Append('|').Append(i.Pre.Lower).Append('|').Append(c.Upper).Append('|').Append(i.Pre.Frame.Body).Append('|').Append(i.Pre.Frame.Floor)
                    .Append("/dtMs=").Append(Mm(i.Pre.Frame.Step.Dt)).Append("/ankleBefore-afterM=").Append(V(i.Solve.Before)).Append('|').Append(V(i.Solve.After))
                    .Append("/actualCom-lever-lower-shoeMm=").Append(Mm(i.Solve.ComY)).Append('|').Append(Mm(i.Solve.LeverY)).Append('|').Append(Mm(i.Solve.LowerY)).Append('|').Append(Mm(i.Solve.FootY))
                    .Append("/groundNs=").Append(i.Solve.ReadImpulse ? N(i.Solve.GroundY) : "NA");
                if (i.Points.Known) b.Append("/endKnee-hipM=").Append(V(i.Points.Knee)).Append('|').Append(V(i.Points.Hip));
                if (!c.Commands || !Same(c.Frame,i.Pre.Frame)) { b.Append("/command=Missing"); return; }
                b.Append("/raw-issued-finalA=").Append(V(c.Raw)).Append('|').Append(V(c.Issued)).Append('|').Append(receipt.Known ? V(receipt.Final) : "NA")
                    .Append("/amended=").Append(receipt.Amended).Append("/lowerV-knownImpulse-normal=").Append(V(c.LowerV)).Append('|').Append(V(c.KnownImpulse)).Append('|').Append(V(c.Normal))
                    .Append("/knee-kneeV-hip-hipV=").Append(V(c.Knee)).Append('|').Append(V(c.KneeV)).Append('|').Append(V(c.Hip)).Append('|').Append(V(c.HipV))
                    .Append("/massUpperLower-dragUpperLower-cap-kneeLimit-hipLimit=").Append(N(c.UpperMass)).Append('|').Append(N(c.Mass)).Append('|')
                    .Append(N(c.UpperDrag)).Append('|').Append(N(c.LowerDrag)).Append('|').Append(N(c.Cap)).Append('|').Append(N(c.KneeLimit)).Append('|').Append(N(c.HipLimit))
                    .Append("/sourceAgeMs-rightMask-rightAnkleMm-hipRatios=").Append(Mm(c.Frame.Age)).Append('|').Append(c.PeerMaskKnown ? ((int)c.RightMask).ToString() : "NA")
                    .Append('|').Append(o.RightAnkleKnown ? Mm(o.RightAnkle) : "NA").Append('|').Append(c.Hips.Known ? N(c.Hips.LeftRatio)+"|"+N(c.Hips.RightRatio) : "NA|NA");
            }

            internal static void AppendTurnInput(StringBuilder b,in Observation o,in NativePair pair)
            {
                bool amended=pair.Issue==Brake.Issue.Applied;
                var receipt=new PointReceipt { Known=pair.Known && (!amended || Brake.ValidPair(o.Commands,pair.Trial)),
                    Amended=amended, Final=amended ? pair.Trial.Net : o.Commands.Issued };
                AppendPointInput(b,o,receipt,"LEFT_SUPPORT_RISE_TURN_INPUT_V042340");
            }

            internal void AppendPoint(StringBuilder b)
            {
                var printed=new HashSet<(int Epoch,int Shared,int Lower,int Shoe,int Floor)>();
                int saved=Math.Min(_origins,DetailCapacity), selected=0, gateOrigins=0, covered=0, within=0;
                for (int j=0;j<saved;j++)
                {
                    int number=j<PrefixCount ? j+1 : Math.Max(PrefixCount+1,_origins-TailCount+1)+j-PrefixCount;
                    ref var w=ref _details[DetailIndex(number)];
                    if (w.Number!=number) continue;
                    var receipt=w.Point.At(1);
                    var c=Published(w.First.Commands,receipt);
                    var path=default(LoadedAnklePoint.Path);
                    bool forecast=receipt.Known && Same(w.Start,c.Frame) && LoadedAnklePoint.Forecast(w.Point.Motion,w.Ankle,c,out path);
                    int horizon=forecast ? path.FirstGate : 0;
                    var t=default(Brake.Trial);
                    string decision=forecast ? "BelowGate" : "MissingForecast";
                    if (horizon>0)
                    {
                        var validate=Brake.ValidateCommand(w.First.Commands,w.Ankle);
                        if (validate==Brake.Status.Feasible) t=Brake.ChoosePoint(c,w.Ankle,path);
                        else t.State=validate;
                        decision=t.State.ToString();
                    }
                    bool applied=t.State==Brake.Status.Feasible && Brake.ValidPair(c,t) && Brake.RightUnloaded(c);
                    if (t.State==Brake.Status.Feasible && !applied) decision="PairOrPeerUnavailable";
                    var limit=default(Brake.Trial);
                    if (horizon>0 && Brake.RightUnloaded(c) && Brake.ValidateCommand(w.First.Commands,w.Ankle)==Brake.Status.Feasible)
                        limit=Brake.PointBudgetLimit(c,w.Ankle,horizon);
                    bool boundedPulse=limit.State==Brake.Status.Feasible;
                    var limitResult=new PointReadback { PeerAndGround=true };
                    if (applied) selected++;
                    bool gate=w.Closure is End.Gate1 or End.Gate2 or End.Gate3;
                    if (gate) gateOrigins++;
                    var result=new PointReadback { PeerAndGround=true };
                    b.Append("\nLEFT_LOADED_POINT_WINDOW_V042300/origin=").Append(w.Start.Local)
                        .Append("/epoch-shared-source-root-lower-foot-floor=").Append(w.Start.Step.Epoch).Append('|').Append(w.Start.Step.Sequence)
                        .Append('|').Append(w.Start.Source.Sequence).Append('|').Append(w.Start.Root).Append('|').Append(w.Lower).Append('|').Append(w.Start.Body).Append('|').Append(w.Start.Floor)
                        .Append("/near=").Append(!IsControl(w.Kind)).Append("/com-leverVyMps=").Append(N(w.Point.Motion.RelativeComVy)).Append('|').Append(N(w.Point.Motion.RelativeLeverVy))
                        .Append("/origin-gap-forecast123Mm=").Append(Mm(w.Ankle.magnitude)).Append('|')
                        .Append(forecast ? JointMm(new Vector3(path.One.magnitude,path.Two.magnitude,path.Three.magnitude)) : "NA|NA|NA")
                        .Append("/planarVxz-lastLowerVy=").Append(N(w.Point.Motion.PlanarVelocity.x)).Append('|').Append(N(w.Point.Motion.PlanarVelocity.z)).Append('|').Append(N(w.Point.Motion.LastLowerVy))
                        .Append("/firstRisk-choice=").Append(horizon).Append('|').Append(decision)
                        .Append("/need-speedCap-sphereCap-usedA=").Append(t.AnkleNeedKnown ? N(t.AnkleNeed) : "NA").Append('|')
                        .Append(t.BudgetKnown ? N(t.VelocityLimit) : "NA").Append('|').Append(t.BudgetKnown ? N(t.Available) : "NA")
                        .Append('|').Append(applied ? N(t.DownA) : "NA").Append("/closure-solves=").Append(w.Closure).Append('|').Append(w.Solves);
                    b.Append("/limitChoice-limitA=").Append(limit.State).Append('|').Append(boundedPulse ? N(limit.DownA) : "NA");
                    for (int h=1;h<=w.Solves;h++)
                    {
                        ref var o=ref At(ref w,h);
                        if (applied && result.Cut==null) result.Cut=AdvancePoint(ref w,h,t,ref result);
                        if (boundedPulse && limitResult.Cut==null) limitResult.Cut=AdvancePoint(ref w,h,limit,ref limitResult);
                        b.Append("/H").Append(h).Append("-end-native-error-ankle-knee-hipMm-groundNs-support=")
                            .Append(o.Interval.End.Local).Append('|').Append(Mm(o.Interval.Solve.After.magnitude))
                            .Append('|').Append(forecast ? Mm(path.At(h).magnitude-o.Interval.Solve.After.magnitude) : "NA").Append('|')
                            .Append(result.Reads==h ? JointMm(new Vector3(result.Ankle,result.Knee,result.Hip)) : "NA|NA|NA")
                            .Append('|').Append(o.Interval.Solve.ReadImpulse ? N(o.Interval.Solve.GroundY) : "NA").Append('|').Append(SupportAt(ref w,h,o))
                            .Append("/limitH").Append(h).Append("-ankle-knee-hipMm=").Append(limitResult.Reads==h ?
                                JointMm(new Vector3(limitResult.Ankle,limitResult.Knee,limitResult.Hip)) : "NA|NA|NA");
                    }
                    bool complete=applied && w.Solves>0 && result.Reads==w.Solves;
                    bool bounded=complete && result.FirstOver==0 && result.PeerAndGround;
                    if (gate && complete) covered++;
                    if (gate && bounded) within++;
                    b.Append("/limitReads-cut-firstOver=").Append(limitResult.Reads).Append('|').Append(limitResult.Cut??"None").Append('|').Append(limitResult.FirstOver);
                    b.Append("/cut-firstOver-evidence=").Append(result.Cut??"None").Append('|').Append(result.FirstOver).Append('|')
                        .Append(!complete ? "NoCompleteTrial" : result.FirstOver!=0 ? "OverLimit" : !result.PeerAndGround ? "SupportChangedOrUnknown" :
                            !gate && w.Solves<3 ? "PrefixOnly" : "ConditionallyWithin");
                    if (horizon>0 || gate)
                        for (int h=1;h<=w.Solves;h++)
                        {
                            ref var obs=ref At(ref w,h);
                            var f=obs.Interval.Pre.Frame;
                            if (printed.Add((f.Step.Epoch,f.Step.Sequence,obs.Interval.Pre.Lower,f.Body,f.Floor)))
                                AppendPointInput(b,obs,w.Point.At(h));
                        }
                }
                b.Append("\nLEFT_LOADED_POINT_SUMMARY_V042300/origins-saved-overflow=").Append(_origins).Append('|').Append(saved).Append('|').Append(_overflow)
                    .Append("/missingTravel=").Append(_pointMeasureMissing).Append("/gateLeadMasks0to7=").Append(string.Join("|",_gateMasks))
                    .Append("/saved-selected-gateOrigins-through-withSupportWithin=").Append(saved).Append('|').Append(selected).Append('|').Append(gateOrigins).Append('|').Append(covered).Append('|').Append(within)
                    .Append("/authority=READ_ONLY/held=NATIVE_ANGULAR_MOTION_CONTACT_PELVIS_AND_OTHER_COMMANDS/noLoadCredit=True");
            }
        }
    }
}
