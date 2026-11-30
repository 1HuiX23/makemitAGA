using System;
using System.Collections.Generic;
using System.Text;
using UnityEngine;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Seq = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence.Receipt;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightPostPrecontactAudit
    {
        private sealed partial class Segment
        {
            private readonly struct Point
            {
                internal readonly int Local;
                private readonly int _shared,_source,_heldRenders,_openDepth,_floor,_hits,_latch,_speedStart,_strongStart,_issued;
                private readonly float _dt,_renderDt,_age,_tangent,_normal,_clear,_box,_pred,_gap,_center,_spread,_selected,_base,_kp,_kd,_baseline;
                private readonly double _speedSec,_strongSec;
                private readonly bool _fresh,_five,_qualified,_held,_ready,_confirmed,_strong,_miss,_free,_geometry,_command,_pair,_hasEntry;
                private readonly string _blocked,_motion;
                private readonly FootLandingOpportunityAudit.Phase _phase;
                private readonly FootGaitEvidence.Trigger _swing;
                private readonly Vector3 _raw,_net,_footCom,_shinCom,_foot,_shin,_w,_shinW;
                private readonly Quaternion _shoeR,_shinR;
                internal Point(in Tick t,Frame f,Segment s,bool free,string why)
                {
                    Local=t.Local;_shared=t.Step.Sequence;_source=t.Source.Clock.Sequence;_floor=t.Gait.Surface;_hits=t.Gait.Hits;
                    _dt=t.Step.Dt;_renderDt=t.Source.Clock.Dt;_heldRenders=t.Held;_openDepth=t.RightOpenDepth;_age=t.Age;_fresh=t.Fresh;_motion=t.Motion;_phase=t.Phase;_tangent=t.Gait.Tangent;_normal=t.Gait.SignedNormal;
                    _clear=t.Gait.Clearance;_swing=t.Gait.Swing;_strong=Seq.Strong(t);_free=free;_miss=t.Miss;_latch=t.NativeDepthLatch;
                    _speedStart=s.Source.Start;_speedSec=s.Source.Seconds;_strongStart=s.NativeStrong.Start;_strongSec=s.NativeStrong.Seconds;
                    _box=t.BoxMin;_gap=(t.Foot-t.Lower).magnitude;_five=t.Full;_qualified=t.QualifiedIdentity;
                    _center=t.RightIdentity.Observed?t.RightIdentity.Center:float.NaN;_spread=t.RightIdentity.Observed?t.RightIdentity.Spread:float.NaN;
                    _hasEntry=RightPostPrecontactReplay.HasEntry(t);
                    _held=_hasEntry && t.Entry.IdentityHeld; _ready=_hasEntry && t.Entry.LegacyReady;_confirmed=_hasEntry && t.Entry.Confirmed;
                    _geometry=f?.Geometry==true;_command=f?.Predicted==true;_pair=f?.PairReady==true;
                    _blocked=why??(free && !_command ? f?.Missing??"NoCurrentReceipt" : free && !_pair ? f?.PairIssue??"NoCurrentPair" : null);
                    _pred=_command?f.Issued.Box:float.NaN;_foot=t.Foot;_shin=t.Lower;
                    _footCom=f?.Pose.Com??default;_shinCom=f?.LowerCom??default;_shoeR=f?.Pose.Box.FootR??default;_shinR=f?.LowerR??default;
                    _w=f?.Pose.W??default;_shinW=f?.LowerW??default;_net=f?.Motion.AppliedLinearA??default;
                    var tether=f?.Motion.Tether??default;_issued=tether.IssuedLocal;_raw=tether.Raw;
                    _selected=tether.SelectedCap;_base=tether.BaseCap;_kp=tether.Kp;_kd=tether.Kd;_baseline=tether.BaselineAppliedY;
                }
                internal void Append(StringBuilder b,int origin,int seed=0,RightPostPrecontactReplay.Timing timing=RightPostPrecontactReplay.Timing.StrongApproach,bool follow=false)
                {
                    if (follow) b.Append("\nRIGHT_SHOE_LOAD_FOLLOW_STEP_V042280/origin-local-shared-source=").Append(origin);
                    else if (seed!=0) b.Append(RightPostPrecontactReplay.ApproachTag(timing,"STEP")).Append("origin-seed-local-shared-source=").Append(origin).Append('|').Append(seed);
                    else b.Append("\nRIGHT_POST_PRECONTACT_STEP_V042240/origin-local-shared-source=").Append(origin);
                    b.Append('|').Append(Local).Append('|').Append(_shared).Append('|').Append(_source)
                        .Append("/dt-ageMs-fresh=").Append(Mm(_dt)).Append('|').Append(Mm(_age)).Append('|').Append(_fresh)
                        .Append("/renderDtMs-heldFixed-openDepth=").Append(Mm(_renderDt)).Append('|').Append(_heldRenders).Append('|').Append(_openDepth)
                        .Append("/motion-phase-strong-swing=").Append(_motion??"NA").Append('|').Append(_phase).Append('|').Append(_strong).Append('|').Append(_swing)
                        .Append("/sourceTangent-normalMps=").Append(N(_tangent)).Append('|').Append(N(_normal))
                        .Append("/speedStart-ms-strongStart-ms=").Append(_speedStart).Append('|').Append(Mm(_speedSec)).Append('|').Append(_strongStart).Append('|').Append(Mm(_strongSec))
                        .Append("/free-miss-depthLatch=").Append(_free).Append('|').Append(_miss).Append('|').Append(_latch)
                        .Append("/min-pred-gap-maxAbsNativeRayMm=").Append(Mm(_box)).Append('|').Append(Mm(_pred)).Append('|').Append(Mm(_gap)).Append('|').Append(Mm(_clear))
                        .Append("/hits-surface-five-qualified-centerMm-spreadMm=").Append(_hits).Append('|').Append(_floor).Append('|').Append(_five).Append('|').Append(_qualified).Append('|').Append(Mm(_center)).Append('|').Append(Mm(_spread))
                        .Append("/entry-held-ready-confirmed=").Append(_hasEntry).Append('|').Append(_held).Append('|').Append(_ready).Append('|').Append(_confirmed)
                        .Append("/geometry-net-pair=").Append(_geometry).Append('|').Append(_command).Append('|').Append(_pair)
                        .Append("/block=").Append(_blocked??"None");
                    if (_geometry)
                    {
                        b.Append("/shoeCom-ankle-w-r=");V(b,_footCom).Append('|');V(b,_foot).Append('|');V(b,_w).Append('|');Q(b,_shoeR);
                        b.Append("/shinCom-ankle-w-r=");V(b,_shinCom).Append('|');V(b,_shin).Append('|');V(b,_shinW).Append('|');Q(b,_shinR);
                    }
                    if (_command) { b.Append("/netA=");V(b,_net); }
                    if (_issued==Local)
                    {
                        b.Append("/rawA=");V(b,_raw);
                        b.Append("/Kp-Kd-baseCap-selectedCap-baselineY=").Append(N(_kp)).Append('|').Append(N(_kd)).Append('|').Append(N(_base)).Append('|').Append(N(_selected)).Append('|').Append(N(_baseline));
                    }
                }
            }
            private static StringBuilder V(StringBuilder b,Vector3 v)=>b.Append(N(v.x)).Append(',').Append(N(v.y)).Append(',').Append(N(v.z));
            private static void Q(StringBuilder b,Quaternion q)=>b.Append(N(q.x)).Append(',').Append(N(q.y)).Append(',').Append(N(q.z)).Append(',').Append(N(q.w));

            // The first 64 steps cover a 1 s interval at 60 Hz. For longer windows keep a
            // rolling eight-step prefix around the important events and always retain the tail.
            private const int Prefix=64,Tail=8,Landmarks=64,InputLimit=48;
            private readonly List<Point> _prefix=new(),_events=new();
            private readonly Point[] _ring=new Point[Tail];
            private readonly List<Seq.NativeInput> _inputs=new();
            private readonly Seq.NativeInput[] _priorInputs=new Seq.NativeInput[3];
            private int _total,_extraEvents,_inputsOmitted,_eventThrough,_lastInputRequest;
            private void KeepInput(in Seq.NativeInput input)
            {
                if (input.Local<=_lastInputRequest) return;
                _lastInputRequest=input.Local;
                if (_inputs.Count<InputLimit) _inputs.Add(input); else _inputsOmitted++;
            }
            private void Record(in Tick t,Frame f,bool free,bool crossing,string why,bool seed)
            {
                var row=new Point(t,f,this,free,why); _total++;
                if (_prefix.Count<Prefix) _prefix.Add(row);
                bool landmark=seed || crossing || t.Miss || t.Local==FirstStrong || t.Local==FirstDeep || t.Local==Source.First50 || !free;
                if (landmark)
                {
                    _eventThrough=t.Local+3;
                    for (int i=Math.Max(0,_total-1-Tail);i<_total-1;i++) KeepEvent(_ring[i%Tail]);
                }
                _ring[(_total-1)%Tail]=row;
                if (t.Local<=_eventThrough) KeepEvent(row);
                if (landmark)
                {
                    for (int n=Math.Max(Origin,t.Local-_priorInputs.Length);n<t.Local;n++)
                    {
                        ref readonly var prior=ref _priorInputs[n%_priorInputs.Length];
                        if (prior.Local==n) KeepInput(prior);
                    }
                }
                if (f?.Predicted==true)
                {
                    var input=new Seq.NativeInput(f);
                    _priorInputs[t.Local%_priorInputs.Length]=input;
                    if (t.Local==Origin || t.Local<=_eventThrough || (_trial!=null && t.Local-_trial.Seed<=RightReleaseShoeRotation.PulseSteps+3))
                        KeepInput(input);
                }
            }
            private void KeepEvent(in Point p)
            {
                if (p.Local==0 || p.Local<Origin+Prefix || (_events.Count>0 && p.Local<=_events[^1].Local)) return;
                if (_events.Count<Landmarks) _events.Add(p);else _extraEvents++;
            }
            internal void Append(StringBuilder b,Control control,RightFormalLoadAudit ledger)
            {
                b.Append("\nRIGHT_POST_PRECONTACT_WINDOW_V042240/origin-kind-preview-control=").Append(Origin).Append('|').Append(Kind).Append('|').Append(Preview).Append('|').Append(ControlId)
                    .Append("/epoch-root-foot-lower-floor=").Append(Epoch).Append('|').Append(Root).Append('|').Append(Foot).Append('|').Append(LowerId).Append('|').Append(Floor)
                    .Append("/last-freeSteps-missingMotion=").Append(Last).Append('|').Append(FreeSteps).Append('|').Append(MissingMotion)
                    .Append("/firstDeep-strong-miss=").Append(FirstDeep).Append('|').Append(FirstStrong).Append('|').Append(FirstMiss)
                    .Append("/speed50-maxMs-strong50-maxMs=").Append(Source.First50).Append('|').Append(Mm(Source.Longest)).Append('|').Append(NativeStrong.First50).Append('|').Append(Mm(NativeStrong.Longest))
                    .Append("/missSpeedStart-sameBout50=").Append(MissSourceStart).Append('|').Append(MissBout50)
                    .Append("/missSpeedOutcome-atMissMs-maxBoutMs-breakLocal=").Append(_missSpeedOutcome??"NoMiss").Append('|')
                    .Append(MissSourceStart!=0?Mm(_atMissSeconds):"NA").Append('|').Append(MissSourceStart!=0?Mm(_missLongest):"NA").Append('|').Append(_missBreak)
                    .Append("/crossPred-hit-falseAlarm-missed-unverified=").Append(Crossings).Append('|').Append(Hits).Append('|').Append(FalseAlarms).Append('|').Append(Missed).Append('|').Append(Unverified)
                    .Append("/seeds-omitted-firstBlock-local=").Append(Attempts).Append('|').Append(Omitted).Append('|').Append(FirstBlocked??"None").Append('|').Append(BlockAt)
                    .Append("/totalSteps-prefix-landmarks-extraLandmarkRequests-inputsOmitted=").Append(_total).Append('|').Append(_prefix.Count).Append('|').Append(_events.Count).Append('|').Append(_extraEvents).Append('|').Append(_inputsOmitted)
                    .Append("/end=").Append(End??"Open");
                // Count zero-exposure natural controls only at the immediately adjacent real entry.
                // A later contact on the same floor can belong to another free segment or gait bout.
                bool direct=_endsInSteadyOrdinary && End=="Formal" && control.Local==Last &&
                    control.Kind==RightFormalLoadAudit.Start.Ordinary;
                b.Append("\nRIGHT_POST_PRECONTACT_DEPTH_CONTROL_V042330/origin-signals-saved-omitted=")
                    .Append(Origin).Append('|').Append(_depthSignals).Append('|').Append(_depthCases?.Count??0)
                    .Append('|').Append(_depthSignals-(_depthCases?.Count??0))
                    .Append("/directSteadyOrdinary=").Append(direct?Last:0).Append("/actualOutcome-steps-Ns=");
                if (!direct || ledger?.AppendIntervalLoad(b,control.Step,control.Source,Last,Root,Foot,Floor,control.Kind)==null)
                    b.Append(direct?"Unknown|NA|NA":"NoDirectEntry|NA|NA");
                if (_depthCases!=null) foreach (var trial in _depthCases) trial.Append(b,Origin,ledger);
                _preparation.Append(b,Origin);
                foreach (var p in _prefix) p.Append(b,Origin);
                foreach (var p in _events) p.Append(b,Origin);
                for (int i=Math.Max(0,_total-Tail);i<_total;i++)
                {
                    var p=_ring[i%Tail];
                    if (p.Local>=Origin+Prefix && !_events.Exists(x=>x.Local==p.Local)) p.Append(b,Origin);
                }
                foreach (var input in _inputs) input.Append(b,Origin,true);
                foreach (var trial in _trials) trial.Append(b,Origin);
                AppendApproaches(b);
                AppendFalling(b);
                AppendPoseLead(b);
                AppendLoadFollows(b,control,ledger);
                _heightHistory?.Append(b,Origin,ControlId);
            }
        }
    }
}
