using System;
using System.Collections.Generic;
using System.Text;
using UnityEngine;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Point = MakemitAGA.ActiveRagdollLab.Physics.RightLandingCoordination.Point;
using Forecast = MakemitAGA.ActiveRagdollLab.Physics.RightFootLandingForecast;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // An independent observer. Signal uses only PRE_N and the original command FOR_N.
    // Depth/ordinary windows retrospectively check the preceding three possible starts.
    internal sealed partial class RightLandingSpeedReplay
    {
        internal enum Mark { Signal, DepthLatch, Ordinary }
        private const int Before=3, After=RightPreLatchReplay.MaxEndpoints, Limit=32;
        internal struct Row
        {
            internal Point P;
            internal LandingFootTraction.Input Law;
            internal Forecast.Result Native;
            internal Vector3 Com,V,W,ForecastGap;
            internal OrdinaryFootEntry.Sample Entry;
            internal OrdinaryFootEntry.Trail Trail;
            internal bool Free,Pose,Issued,HasTrend,Prepared,Pending,Quiet;
            internal string SeedGate;
            internal float NativeNextVy => (V.y+Law.Applied.y*P.Step.Dt)*MathF.Max(0f,1f-Law.Drag*P.Step.Dt);
            // Best one-solve clearance from cancelling downward translation alone, prior to any budget.
            internal float StopUpper => Issued ? Native.Box+MathF.Max(0f,-NativeNextVy)*P.Step.Dt : float.NaN;

            internal Row(in Tick previous,in Tick t,in Point point,in OrdinaryFootEntry.Trail trail,bool adjacent)
            {
                this=default; P=point; Entry=t.Entry; Trail=trail;
                Free=!t.Active && !t.Precontact && t.DescentShoe.Known && t.DescentShoe.Free;
                Pending=t.Miss || t.PendingMiss; Quiet=RightPostPrecontactReplay.SourceSpeed(t);
                var f=t.IssuedShoe;
                Pose=f?.Geometry==true && f.Matches(t) && f.Lower==P.Input.Lower;
                if (Pose)
                {
                    Com=f.Pose.Com; V=f.Pose.Velocity; W=f.Pose.W; Prepared=f.ApproachPrepared;
                    Issued=Free && f.Predicted; Native=f.Issued; Law=new LandingFootTraction.Input(f.Motion);
                    HasTrend=adjacent && previous.Step.Dt>0f && previous.Coordination.Lower==P.Input.Lower;
                    if (HasTrend) ForecastGap=Native.Foot-(t.Lower+(t.Lower-previous.Lower)*(t.Step.Dt/previous.Step.Dt));
                }
                SeedGate=CheckSeed(this);
            }
        }

        private static string CheckSeed(in Row r)
        {
            var p=r.P;
            if (!r.Free) return p.Formal || p.Precontact ? p.Owner : "NoFreeReceipt";
            if (r.Pending || p.Latch!=0) return "PriorDepthOrMiss";
            if (p.Phase is not (Phase.Swing or Phase.Approach)) return "Phase";
            if (!p.Fresh || !p.Five || !p.Qualified) return "SourceOrIdentity";
            if (!r.Issued || !r.HasTrend || !p.PoseKnown) return "MissingIssuedOrTrend";
            if (r.Prepared) return "ConcurrentAnklePreparation";
            // At most two nominal solves of approach. A falling corner can precede strong stance.
            if (!(r.Native.Box+MathF.Min(0f,r.Native.Box-p.Box.Box)<=RightReleaseDescent.Low)) return "NoDepthRisk";
            if (!p.NativeProbes()) return "NativeProbeMismatch";
            if ((p.Box.FootAnkle-p.Box.LowerAnkle).magnitude>StanceLoadAdmission.MaxAnchorMeters) return "SeedAnkleGap";
            return JointGate(p) ?? LawGate(r);
        }

        private static string JointGate(in Point p)
        {
            if (!p.Input.Joints || p.Input.Upper==0 || p.Input.Parent==0) return "MissingJointReceipts";
            return !(p.Input.HipGap>=0f && p.Input.HipGap<HipCharacterJointResponseIsolation.TetherAnchorValidityMeters &&
                p.Input.KneeDelta.magnitude<KneeCharacterJointResponseIsolation.TetherAnchorValidityMeters) ? "HardJointGap" : null;
        }
        private static string LawGate(in Row r) => r.Law.Valid && r.Law.Tether.IssuedLocal==r.P.Local &&
            MathF.Abs(r.Law.Tether.BaselineAppliedY-r.Law.Applied.y)<=.0001f ? null : "UnverifiedTether";

        private struct Scan
        {
            internal int Free, Missing, Signals, First, Last;
            internal int ShinEdges, ShinUnknown, ShinSignals, FirstShin, LastShin;
            internal bool FromBoundary;
        }
        private sealed class Window
        {
            internal Mark Kind;
            internal int At, Count, Preview;
            internal Scan BeforeOwner;
            internal bool Linked;
            internal string End;
            internal readonly Row[] Rows=new Row[Before+1+After];
        }

        private readonly Row[] _history=new Row[Before];
        private int _oldest,_length;
        private Point _last;
        private int _lastObserved,_preview;
        private bool _signal,_trailStartKnown;
        private Scan _freeScan,_previewScan;
        private OrdinaryFootEntry.Trail _trail;
        private readonly int[] _seen=new int[3];
        private readonly Window[] _open=new Window[3];
        private readonly List<Window> _windows=new();

        private Window Begin(Mark kind,in Row row)
        {
            int k=(int)kind;
            Finish(k,"NextLandmark");
            if (++_seen[k]>Limit) return null;
            var w=new Window { Kind=kind, At=row.P.Local, Count=Before+1 };
            for (int i=0;i<_length;i++) w.Rows[Before-_length+i]=_history[(_oldest+i)%Before];
            w.Rows[Before]=row; _windows.Add(w); _open[k]=w;
            return w;
        }
        private void Finish(int i,string reason)
        {
            if (_open[i]!=null) _open[i].End=reason;
            _open[i]=null;
        }
        private void ResetHistory(string reason)
        {
            EndShin(reason);
            for (int i=0;i<_open.Length;i++) Finish(i,reason);
            _last=default; _oldest=_length=0; _signal=_trailStartKnown=false; _trail=default;
        }
        internal void Cut(string reason)
        {
            ResetHistory(reason); _lastObserved=_preview=0; _freeScan=_previewScan=default;
        }
        internal void Observe(in Tick previous,in Tick t)
        {
            bool adjacent=_lastObserved!=0 && previous.Local==_lastObserved && Trace.Next(previous,t);
            if (_lastObserved!=0 && !adjacent) Cut("Discontinuity");
            _lastObserved=t.Local;
            bool steady=t.Motion=="STEADY";
            bool opening=t.Precontact && t.RightPrecontactOrigin==t.Local;
            bool handoff=t.Ordinary && t.Active && !t.Was && t.EventFloor==t.Floor;
            bool free=!t.Active && !t.Precontact;
            if (adjacent && free && (previous.Active || previous.Precontact))
                _freeScan=new Scan { FromBoundary=true };
            if (opening) { _preview=t.Local; _previewScan=_freeScan; }
            if (steady)
            {
                var p=new Point(t);
                if (_last.Local!=0 && (_last.Step.Epoch!=p.Step.Epoch || _last.Root!=p.Root || _last.Body!=p.Body ||
                    _last.Floor!=p.Floor || !_last.SameShape(p)))
                {
                    Cut("BodyOrShapeChanged"); _lastObserved=t.Local; adjacent=false;
                }
                if (!RightPostPrecontactReplay.EvaluatingEntry(t)) { _trail=default; _trailStartKnown=true; }
                else _trail.Observe(t.Entry,t.Entry.NativeInside,t.Entry.NativeSole);
                var row=new Row(previous,t,p,_trail,adjacent);
                if (p.Strong && p.HasEntry && !_trailStartKnown && row.SeedGate==null) row.SeedGate="MissingEntryPrefix";
                ObserveShin(previous,t,row,adjacent);
                if (free)
                {
                    _freeScan.Free++;
                    if (!row.Issued || !row.HasTrend || row.SeedGate=="MissingJointReceipts" ||
                        row.SeedGate=="NativeProbeMismatch" || row.SeedGate=="UnverifiedTether" || row.SeedGate=="MissingEntryPrefix") _freeScan.Missing++;
                    if (row.SeedGate==null)
                    { if (_freeScan.Signals++==0) _freeScan.First=t.Local; _freeScan.Last=t.Local; }
                }
                for (int i=0;i<_open.Length;i++)
                {
                    var w=_open[i]; if (w==null) continue;
                    w.Rows[w.Count++]=row;
                    if (!free || w.Count==w.Rows.Length) Finish(i,!free ? p.Owner : "Horizon");
                }
                if (row.SeedGate==null && !_signal) Begin(Mark.Signal,row);
                _signal=row.SeedGate==null;
                if (t.RightOpenDepth==t.Local && t.Local>0) Begin(Mark.DepthLatch,row);
                if (handoff)
                {
                    var w=Begin(Mark.Ordinary,row);
                    if (w!=null)
                    {
                        bool paired=adjacent && t.RightCloseReason==RightFootPrecontact.End.Handoff &&
                            t.RightCloseOrigin==_preview && _preview>0 && previous.Precontact && previous.RightPrecontactOrigin==_preview;
                        w.Linked=paired; w.Preview=paired?_preview:0;
                        w.BeforeOwner=paired?_previewScan:_freeScan;
                    }
                    Finish((int)Mark.Ordinary,"NativeFormal");
                }
                if (_length==Before) { _history[_oldest]=row; _oldest=(_oldest+1)%Before; }
                else { _history[(_oldest+_length)%Before]=row; _length++; }
                _last=p;
            }
            else if (_last.Local!=0) ResetHistory("MotionChanged");
            if (!t.Precontact) { _preview=0; _previewScan=default; }
            if (!free) _freeScan=default;
        }

        private static string N(double x) => RightFormalLoadAudit.Number(x);
        private static string Mm(float x) => N(1000d*x);
        internal void Append(StringBuilder b,RightFormalLoadAudit ledger)
        {
            b.Append("\nRIGHT_LANDING_SPEED_SUMMARY_V042380/seenSignal-depth-ordinary=").Append(_seen[0]).Append('|').Append(_seen[1]).Append('|').Append(_seen[2])
                .Append("/limitPerKind=").Append(Limit).Append("/saved=").Append(_windows.Count).Append("/authority=READ_ONLY");
            AppendShin(b);
            var emitted=new HashSet<(int epoch,int shared)>();
            foreach (var w in _windows)
            {
                ref readonly var p=ref w.Rows[Before].P;
                b.Append("\nRIGHT_LANDING_SPEED_WINDOW_V042380/kind-at=").Append(w.Kind).Append('|').Append(w.At)
                    .Append("/epoch-shared-source-root-body-floor=").Append(p.Step.Epoch).Append('|').Append(p.Step.Sequence).Append('|')
                    .Append(p.Source.Sequence).Append('|').Append(p.Root).Append('|').Append(p.Body).Append('|').Append(p.Floor)
                    .Append("/end=").Append(w.End??"Open").Append("/pairedPreview=").Append(w.Preview)
                    .Append("/priorFreeSteady-boundary-steps-missing-signals-first-last=");
                if (w.Kind==Mark.Ordinary && (w.Linked || w.Rows[Before-1].Free))
                {
                    var s=w.BeforeOwner; b.Append(s.FromBoundary).Append('|').Append(s.Free).Append('|').Append(s.Missing)
                        .Append('|').Append(s.Signals).Append('|').Append(s.First).Append('|').Append(s.Last);
                }
                else b.Append("NA");
                b.Append("/actualOutcome-joined-Ns=");
                if (w.Kind!=Mark.Ordinary) b.Append("NoNativeOrdinaryAtLandmark|NA|NA");
                else if (ledger?.AppendIntervalLoad(b,p.Step,p.Source,p.Local,p.Root,p.Body,p.Floor,RightFormalLoadAudit.Start.Ordinary)==null)
                    b.Append("Unknown|NA|NA");
                if (w.Kind==Mark.Ordinary) AppendShinControl(b,w,ledger);
                for (int i=0;i<w.Count;i++)
                {
                    ref readonly var row=ref w.Rows[i];
                    if (row.P.Local>0 && emitted.Add((row.P.Step.Epoch,row.P.Step.Sequence))) AppendInput(b,row);
                }
                if (w.Kind==Mark.Signal) AppendSeed(b,w,Before);
                else for (int i=0;i<Before;i++) AppendSeed(b,w,i);
            }
        }
    }
}
