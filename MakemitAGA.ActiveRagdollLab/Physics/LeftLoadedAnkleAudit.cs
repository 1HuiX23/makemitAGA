using System;
using System.Globalization;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;
using Rise = MakemitAGA.ActiveRagdollLab.Physics.LeftSupportAnkleRise;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // The full-load stream is independent of the printable rise-window prefix, tail
    // and window count. Sample and choose in PRE order. A real native gate has its own tap.
    internal sealed partial class LeftLoadedAnkleAudit
    {
        internal const int DetailCapacity=32;
        internal enum End { Open, Gate1, Gate2, Clear2, Release, LoadLost, MissingSolve, Restart, Clock, Stop, Fault, Gate3, Clear3 }

        private enum Geometry { NoChoice, Incomplete, WithinBoth, OverFirst, OverSecond, OverBoth }

        internal struct Points
        {
            internal bool Known;
            internal Quaternion SourceRotation;
            internal Vector3 Knee, Hip;
        }
        private struct Interval
        {
            internal bool Known;
            internal Rise.Solve Solve;
            internal Rise.PreRow Pre;
            internal Points Points;
            internal Frame End;
        }
        private struct Observation
        {
            internal Brake.Context Commands;
            internal Interval Interval;
            internal bool RightVisited, RightImpulseKnown;
            internal PhysicsStepContext RightEndStep;
            internal SourceStepContext RightEndSource;
            internal float RightImpulse, RightAnkle;
            internal bool RightAnkleKnown;
        }
        private struct Episode
        {
            internal Frame Start;
            internal Interval Earlier, Recent;
            internal Observation First, Second;
            internal float Rate, Forecast;
            internal Brake.Trial Trial;
            internal End End;
        }

        private readonly Episode[] _rows=new Episode[DetailCapacity];
        private readonly int[] _ends=new int[Enum.GetValues(typeof(End)).Length];
        private readonly int[] _choices=new int[Enum.GetValues(typeof(Brake.Status)).Length];
        private readonly int[] _geometry=new int[Enum.GetValues(typeof(Geometry)).Length];
        private Episode _queued;
        private int _previousSlot=-1;
        private Rise.PreRow _pre;
        private Interval _previous;
        private bool _pending, _hot, _closed, _open;
        private int _slot=-1, _schedules, _resolved, _missed, _faults, _pairs, _positive, _warnings, _gates, _unwarned;
        private PhysicsStepContext _lastGate;
        private Frame _lastScored;
        private int _unwarnedCovered, _streak, _longestStreak, _streaks;
        private readonly int[] _pairsByMotion=new int[3];
        private readonly Rolling _rolling, _reference, _lead, _point;
        private readonly LeadSequence _sequence, _turnConfirmed, _turnFive;
        internal LeftLoadedAnkleAudit(bool rolling=false,bool reference=false,Brake.Mode physical=Brake.Mode.Off,
            Brake.Mode upwardLimit=Brake.Mode.Off,Brake.Mode reserve=Brake.Mode.Off,bool leadCohort=false,bool pointForecast=false,bool turnPrefix=false)
        {
            PhysicalMode=physical;
            UpwardLimitMode=upwardLimit;
            ReserveMode=reserve;
            if (physical!=Brake.Mode.Off) _physical=new PhysicalEvent[DetailCapacity];
            if (pointForecast) _point=new Rolling(pointMode:true);
            if (turnPrefix)
            {
                _turnConfirmed=new LeadSequence(reserve,TurnLane.Confirmed);
                _turnFive=new LeadSequence(reserve,TurnLane.FiveLoads);
            }
            if (rolling) _rolling=new Rolling();
            if (reference) _reference=new Rolling(reference:true);
            if (leadCohort)
            {
                _lead=new Rolling(leadCohort:true);
                _sequence=new LeadSequence(reserve);
            }
        }
        internal bool NeedsJointPoints => _turnConfirmed?.Active==true || _turnFive?.Active==true || _sequence?.Active==true || _activePhysical>=0 || _open || _rolling?.NeedsPoints==true || _reference?.NeedsPoints==true || _lead?.NeedsPoints==true || _point?.NeedsPoints==true;
        internal bool WantsSettled => !_closed && _pending;
        internal bool HasHistory => !_closed && (_pending || _previous.Known || _open);
        internal int Warnings => _warnings;
        internal int Pairs => _pairs;
        internal int Positive => _positive;
        internal int Unwarned => _unwarned;
        internal int Count(End end) => _ends[(int)end];
        internal int Origin => _slot>=0 ? _rows[_slot].Start.Local : 0;
        internal float Forecast => _slot>=0 ? _rows[_slot].Forecast : float.NaN;
        internal Brake.Status Decision => _slot>=0 ? _rows[_slot].Trial.State : Brake.Status.Missing;

        private static bool Same(in Frame a,in Frame b) => a.ClockValid && b.ClockValid &&
            a.Step.Matches(b.Step) && a.Local==b.Local && a.Source.Matches(b.Source) &&
            a.Body==b.Body && a.Root==b.Root && a.Floor==b.Floor && a.Continuity==b.Continuity;

        // Lifecycle is observed before the ankle safety check. A real release can close
        // on the same PRE as a native gate, even when the normal command path never runs.
        internal void TurnRelease(in Rise.PreRow p)
        {
            if (_closed || p.Formal || p.Frame.Floor==0) return;
            _turnConfirmed?.ReleaseAt(p.Frame,p.Lower);
            _turnFive?.ReleaseAt(p.Frame,p.Lower);
        }

        internal void Pre(in Rise.PreRow p,bool restart=false)
        {
            if (_closed) return;
            if (_pending && Same(_pre.Frame,p.Frame) && _pre.Lower==p.Lower && _pre.Authorized==p.Authorized &&
                _pre.Full==p.Full && _pre.Reduced==p.Reduced && _pre.Formal==p.Formal && _pre.Known==p.Known) return;
            if (_pending) { _missed++; Break(End.MissingSolve); }
            if (_previous.Known && (!Same(_previous.End,p.Frame) || _previous.Pre.Lower!=p.Lower)) Break(End.Clock);
            // Reaching the normal scheduling path confirms that the gate did not fire at N+2.
            if (_open && _rows[_slot].Second.Interval.Known)
            {
                Finish(End.Clear2);
                if (_queued.Start.ClockValid && Same(_queued.Start,p.Frame)) Open(_queued);
                _queued=default;
            }
            _rolling?.NormalPre(p.Frame);
            _reference?.NormalPre(p.Frame);
            _lead?.NormalPre(p.Frame);
            _point?.NormalPre(p.Frame);
            // A returned half-weight pair still carries load. Keep the existing physical knee
            // controller on the same bout while keeping nominal exposure and replay credit separate.
            bool carryingWeight = p.Full || p.Reduced;
            if (restart || p.Ordinary || !p.Formal || (p.Known && !carryingWeight))
            {
                _usedPhysicalWindow=false;
                _pulseInBout=false;
            }
            if (restart || p.Ordinary) Break(End.Restart);
            if (!p.Formal || !p.Known || !carryingWeight)
            { Break(!p.Formal ? End.Release : End.LoadLost); return; }
            if (!p.Frame.ClockValid || p.Frame.Continuity<=0 || p.Frame.Floor==0 || p.Authorized!=p.Frame.Floor ||
                p.Lower==0 || p.Lower==p.Frame.Body) { Break(End.Clock); return; }
            _pre=p; _pending=true; _schedules++;
        }

        internal void Settle(in Frame f,int lower,int authorized,bool captured,in Rise.Solve s,in Points points,LeftTurnLoadPrefix.Signal turn=default)
        {
            if (!WantsSettled) return;
            if (Same(f,_pre.Frame) && lower==_pre.Lower && authorized==_pre.Authorized) return;
            _pending=false;
            if (!f.Follows(_pre.Frame) || lower!=_pre.Lower || authorized!=_pre.Authorized || authorized!=f.Floor)
            { _missed++; Break(End.Clock); return; }
            if (!captured || s.From!=_pre.Frame.Local || s.To!=f.Local || !HipPointPairMobility.V(s.Before) ||
                !HipPointPairMobility.V(s.After) || !float.IsFinite(s.Before.magnitude) || !float.IsFinite(s.After.magnitude))
            { _missed++; Break(End.MissingSolve); return; }
            var now=new Interval { Known=true, Pre=_pre, End=f, Solve=s, Points=points };
            _resolved++;
            if (_previous.Known && (!Same(_previous.End,_pre.Frame) ||
                (_previous.Solve.After-s.Before).sqrMagnitude>1e-10f)) Break(End.Clock);
            if (!_previous.Known) { _streak=0; _streaks++; }
            _streak++; _longestStreak=Math.Max(_longestStreak,_streak);
            if (_open)
            {
                ref var e=ref _rows[_slot];
                int advance=f.Local-e.Start.Local;
                if (advance==1) e.First.Interval=now;
                else if (advance==2 && e.First.Interval.Known) e.Second.Interval=now;
                else Break(End.MissingSolve);
            }
            _turnConfirmed?.Settle(now); _turnFive?.Settle(now);
            _sequence?.Settle(now);
            PhysicalInterval(now);
            _rolling?.Settle(now);
            _reference?.Settle(now);
            _lead?.Settle(now);
            _point?.Settle(now);
            _reference?.ObserveGround(now);
            _lead?.ObserveLeadInterval(now);
            if (_previous.Known && s.After.magnitude<Brake.Gate)
            {
                float prior=(_previous.Solve.After.magnitude-_previous.Solve.Before.magnitude)/_previous.Pre.Frame.Step.Dt;
                float last=(s.After.magnitude-s.Before.magnitude)/_pre.Frame.Step.Dt;
                float rate=MathF.Max(0f,MathF.Min(prior,last));
                float predicted=s.After.magnitude+2f*f.Step.Dt*rate;
                bool risk=float.IsFinite(predicted) && predicted>=Brake.Gate;
                _point?.SelectPoint(f,_previous,now,rate,predicted);
                _reference?.SelectReference(f,_previous,now,rate,predicted);
                if (_lead?.SelectLead(f,_previous,now,rate,predicted)==Rolling.LeadGroup.Early)
                    _sequence.Start(f,now,rate);
                _pairs++; _lastScored=f;
                _pairsByMotion[(int)FootLandingOpportunityAudit.ClassifySource(_pre.Motion)]++;
                if (risk)
                {
                    _positive++;
                    _rolling?.Open(f,_previous,now,rate,predicted);
                }
                if (risk && !_hot)
                {
                    BeginPhysical(f,now,rate,predicted);
                    var episode=new Episode { Start=f, Earlier=_previous, Recent=now, Rate=rate, Forecast=predicted };
                    if (!_open) Open(episode);
                    else if (_rows[_slot].Second.Interval.Known) _queued=episode;
                }
                _hot=risk;
            }
            _previous=now;
            if (turn.Local==f.Local && turn.Entry>0 && turn.Entry<f.Local && turn.Rate>0f && float.IsFinite(turn.Rate))
            {
                if (turn.Confirmed) _turnConfirmed?.Start(f,now,turn.Rate,turn.Entry);
                if (turn.FiveLoaded) _turnFive?.Start(f,now,turn.Rate,turn.Entry);
            }
        }

        private void Open(in Episode episode)
        {
            _previousSlot=_slot;
            _slot=Math.Min(_warnings++,DetailCapacity-1);
            _rows[_slot]=episode;
            _open=true;
        }

        private bool WantsLegacyContext(in PhysicsStepContext step,int local)
        {
            if (!_open || !_pending || !_pre.Frame.Step.Matches(step) || _pre.Frame.Local!=local) return false;
            ref var e=ref _rows[_slot];
            return (local==e.Start.Local && !e.First.Commands.Frame.ClockValid) ||
                (local==e.Start.Local+1 && !e.Second.Commands.Frame.ClockValid);
        }

        internal bool WantsContext(in PhysicsStepContext step,int local) => WantsLegacyContext(step,local) ||
            (_pending && _pre.Frame.Local==local && _pre.Frame.Step.Matches(step) && (_turnConfirmed?.WantsCommand(_pre.Frame)==true || _turnFive?.WantsCommand(_pre.Frame)==true || _sequence?.WantsCommand(_pre.Frame)==true || WantsPhysicalContext(_pre.Frame) || _rolling?.WantsContext(_pre.Frame)==true || _reference?.WantsContext(_pre.Frame)==true || _lead?.WantsContext(_pre.Frame)==true || _point?.WantsContext(_pre.Frame)==true));

        internal void Context(in Brake.Context c)
        {
            if (!WantsContext(c.Frame.Step,c.Frame.Local) || !Same(c.Frame,_pre.Frame) || c.Lower!=_pre.Lower) return;
            if (WantsPhysicalContext(c.Frame)) _physical[_activePhysical].Latest=new Observation { Commands=c };
            if (_sequence?.WantsCommand(c.Frame)==true || _turnConfirmed?.WantsCommand(c.Frame)==true || _turnFive?.WantsCommand(c.Frame)==true)
            {
                var native=NativePairAt(c);
                _sequence?.Command(c,native);
                _turnConfirmed?.Command(c,native);
                _turnFive?.Command(c,native);
            }
            Brake.Trial? edge=null;
            if (WantsLegacyContext(c.Frame.Step,c.Frame.Local))
            {
                ref var e=ref _rows[_slot];
                if (c.Frame.Local==e.Start.Local)
                {
                    var start=c;
                    start.HistoryGround=NonzeroGround(e.Earlier.Solve) && NonzeroGround(e.Recent.Solve);
                    e.First.Commands=start;
                    e.Trial=Brake.Choose(start,e.Recent.Solve.After,e.Rate);
                    edge=e.Trial;
                }
                else e.Second.Commands=c;
            }
            _rolling?.Context(c,edge);
            _reference?.Context(c,null);
            _lead?.Context(c,null);
            if (_point?.WantsContext(c.Frame)==true) _point.Context(c,null,NativePairAt(c));
        }
        private static bool NonzeroGround(in Rise.Solve s) =>
            s.ReadImpulse && float.IsFinite(s.GroundY) && s.GroundY!=0f;

        internal bool TrySchedule(in PhysicsStepContext step,int local,out Rise.PreRow p)
        { p=_pre; return WantsContext(step,local); }

        private static int PeerHorizon(in PhysicsStepContext step,in Episode e)
        {
            if (step.Epoch!=e.Start.Step.Epoch) return 0;
            int h=step.Sequence-e.Start.Step.Sequence;
            if (h==1 && !e.First.RightVisited && e.First.Commands.Right.Foot.Valid) return 1;
            if (h==2 && !e.Second.RightVisited && e.Second.Commands.Right.Foot.Valid) return 2;
            return 0;
        }
        private int PeerSlot(in PhysicsStepContext step,out int h)
        {
            h=0;
            if (_closed || _slot<0 || !step.Valid) return -1;
            h=PeerHorizon(step,_rows[_slot]);
            if (h!=0) return _slot;
            if (_previousSlot>=0 && _previousSlot!=_slot) h=PeerHorizon(step,_rows[_previousSlot]);
            return h==0 ? -1 : _previousSlot;
        }
        internal bool WantsPeer(in PhysicsStepContext step) => (!_closed && (_turnConfirmed?.WantsPeer(step)==true || _turnFive?.WantsPeer(step)==true || _sequence?.WantsPeer(step)==true)) || WantsPhysicalPeer(step) || PeerSlot(step,out _)>=0 || (!_closed && (_rolling?.WantsPeer(step)==true || _reference?.WantsPeer(step)==true || _lead?.WantsPeer(step)==true || _point?.WantsPeer(step)==true));
        internal void PeerSettled(in Frame f,bool captured,in Rise.Solve s)
        {
            if (_closed) return;
            if (WantsPhysicalPeer(f.Step)) RecordPhysicalPeer(f,captured,s);
            _sequence?.Peer(f,captured,s);
            _turnConfirmed?.Peer(f,captured,s); _turnFive?.Peer(f,captured,s);
            _rolling?.Peer(f,captured,s);
            _reference?.Peer(f,captured,s);
            _lead?.Peer(f,captured,s);
            _point?.Peer(f,captured,s);
            int slot=PeerSlot(f.Step,out int h);
            if (slot<0) return;
            ref var e=ref _rows[slot];
            ref var o=ref (h==1 ? ref e.First : ref e.Second);
            ReadPeer(ref o,f,captured,s);
        }

        private static void ReadPeer(ref Observation o,in Frame f,bool captured,in Rise.Solve s)
        {
            var peer=o.Commands.Right.Foot;
            var prev=new Frame { Step=peer.Step, Source=peer.Source, Local=peer.Local, Root=peer.Root,
                Body=peer.Body, Floor=peer.Floor, Continuity=peer.SourceContinuity };
            if (!f.Follows(prev)) return;
            o.RightVisited=true; o.RightEndStep=f.Step; o.RightEndSource=f.Source;
            o.RightAnkleKnown=captured && s.From==peer.Local && s.To==f.Local && HipPointPairMobility.V(s.After);
            if (o.RightAnkleKnown) { o.RightAnkle=s.After.magnitude; o.RightAnkleKnown=float.IsFinite(o.RightAnkle); }
            o.RightImpulseKnown=o.Commands.Right.Loaded && o.Commands.RightMask==LeftHandoffAudit.Load.Full &&
                captured && s.From==peer.Local && s.To==f.Local && s.ReadImpulse && float.IsFinite(s.GroundY);
            o.RightImpulse=s.GroundY;
        }

        internal void Gate(in Frame f,int lower)
        {
            if (_closed || _lastGate.Matches(f.Step)) return;
            _lastGate=f.Step; _gates++;
            _sequence?.Gate(f,lower);
            _turnConfirmed?.Gate(f,lower); _turnFive?.Gate(f,lower);
            bool physicalGate=_activePhysical>=0 && _physical[_activePhysical].Lower==lower &&
                _physical[_activePhysical].Last==f.Local && _previous.Known && Same(f,_previous.End);
            EndPhysical(End.Clock,physicalGate);
            _rolling?.Gate(f,lower);
            _reference?.Gate(f,lower);
            _lead?.Gate(f,lower); _point?.Gate(f,lower);
            bool matched=_open && _previous.Known && Same(f,_previous.End) && lower==_previous.Pre.Lower;
            int lead=matched ? f.Local-_rows[_slot].Start.Local : 0;
            if (lead==1 || lead==2) Finish(lead==1 ? End.Gate1 : End.Gate2);
            else
            {
                _unwarned++;
                if (_previous.Known && Same(f,_previous.End) && lower==_previous.Pre.Lower && _lastScored.ClockValid &&
                    f.Local>_lastScored.Local && f.Local-_lastScored.Local<=2) _unwarnedCovered++;
                if (_open) Finish(End.Clock);
            }
            if (_pending) _missed++;
            Break(End.Clock);
        }
        internal void Fault() { if (!_closed) { _faults++; if (_pending) _missed++; Break(End.Fault); } }
        internal void Seal()
        {
            if (_closed) return;
            if (_pending) _missed++;
            Break(End.Stop); _rolling?.Seal(); _reference?.Seal(); _lead?.Seal(); _point?.Seal(); _closed=true;
        }
        private void Break(End reason) { _sequence?.Break(reason); _turnConfirmed?.Break(reason); _turnFive?.Break(reason); EndPhysical(reason); _rolling?.Break(reason); _reference?.Break(reason); _lead?.Break(reason); _point?.Break(reason); if (_open) Finish(reason); _queued=default; _lastScored=default; _hot=false; _pending=false; _previous=default; }
        private void Finish(End reason)
        {
            ref var e=ref _rows[_slot];
            e.End=reason; _ends[(int)reason]++; _choices[(int)e.Trial.State]++; _geometry[(int)GeometryResult(e)]++; _open=false;
        }

        private static string N(float v) => float.IsFinite(v) ? v.ToString("G9",CultureInfo.InvariantCulture) : "NA";
        private static string Mm(float v) => N(v*1000f);
        private static string V(Vector3 v) => N(v.x)+","+N(v.y)+","+N(v.z);
        private static void IntervalRow(StringBuilder b,int origin,string role,in Interval i)
        {
            if (!i.Known) return;
            var s=i.Solve;
            b.Append("\nLEFT_LOADED_SOLVE_V041960/origin-role-pre-end=").Append(origin).Append('|').Append(role).Append('|').Append(s.From).Append('|').Append(s.To)
                .Append("/preSource-endSource-preSourceDtMs-endSourceDtMs=").Append(i.Pre.Frame.Source.Sequence).Append('|').Append(i.End.Source.Sequence)
                .Append('|').Append(Mm(i.Pre.Frame.Source.Dt)).Append('|').Append(Mm(i.End.Source.Dt))
                .Append("/motion-gait-strong-ageMs=").Append(i.Pre.Motion??"NA").Append('|').Append(i.Pre.Gait??"NA").Append('|')
                .Append(i.Pre.Frame.CurrentGait ? i.Pre.Strong.ToString() : "NA").Append('|').Append(Mm(i.Pre.Frame.Age))
                .Append("/sourceFootAngleDeg=").Append(PelvisParentFrame.Q(i.Pre.SourceRotation) && PelvisParentFrame.Q(i.Points.SourceRotation) ?
                    N(Quaternion.Angle(i.Pre.SourceRotation,i.Points.SourceRotation)) : "NA")
                .Append("/dtMs-gapBeforeAfterMm=").Append(Mm(i.Pre.Frame.Step.Dt)).Append('|').Append(Mm(s.Before.magnitude)).Append('|').Append(Mm(s.After.magnitude))
                .Append("/mask-groundWorldY_Ns=").Append((int)(i.Pre.Reduced ? LeftHandoffAudit.Load.Full | LeftHandoffAudit.Load.ReducedTransfer : LeftHandoffAudit.Load.Full)).Append('|').Append(s.ReadImpulse ? N(s.GroundY) : "NA")
                .Append("/lowerPoint-footPoint-relativeCom-relativeLeverMm=").Append(Mm(s.LowerY)).Append('|').Append(Mm(s.FootY)).Append('|').Append(Mm(s.ComY)).Append('|').Append(Mm(s.LeverY))
                .Append("/kneeJY_Ns-lowerPreVy-lowerPostVy=").Append(N(s.KneeImpulseY)).Append('|').Append(N(s.PreLowerVy)).Append('|').Append(N(s.PostLowerVy));
        }
        // Transpose a PRE-selected pulse onto the actual endpoint. Only the impulse and
        // anchor displacements of the unmodified native solve were measured. Never infer
        // the candidate's contact force, next controller command or right-foot trajectory.
        private static bool Conditional(in Episode e,int h,in Observation o,out Vector3 gap)
        {
            gap=default;
            var c=o.Commands; var i=o.Interval; var first=e.First.Commands;
            if (e.First.Interval.Pre.Reduced || (h==2 && e.Second.Interval.Pre.Reduced) ||
                e.First.Commands.OnPhysicalTrajectory || (h==2 && e.Second.Commands.OnPhysicalTrajectory)) return false;
            if (e.Trial.State!=Brake.Status.Feasible || !i.Known || !i.Points.Known ||
                !c.Commands || !Same(c.Frame,i.Pre.Frame) || c.Upper!=first.Upper || c.Lower!=first.Lower ||
                !c.Hips.Known || c.Hips.Parent!=first.Hips.Parent || c.Hips.Right!=first.Hips.Right ||
                c.LowerDrag!=first.LowerDrag || c.UpperDrag!=first.UpperDrag) return false;
            float dt=first.Frame.Step.Dt, next=h==1 ? 0f : i.Pre.Frame.Step.Dt;
            var lower=-Vector3.up*(e.Trial.DownA*Brake.Displacement(first.LowerDrag,dt,next));
            var upper=e.Trial.UpperDeltaA*Brake.Displacement(first.UpperDrag,dt,next);
            gap=new Vector3((i.Solve.After+lower).magnitude,(i.Points.Knee+lower-upper).magnitude,(i.Points.Hip+upper).magnitude);
            return HipPointPairMobility.V(gap);
        }
        private static Geometry GeometryResult(in Episode e)
        {
            if (e.Trial.State!=Brake.Status.Feasible) return Geometry.NoChoice;
            if (!Conditional(e,1,e.First,out var one) || !Conditional(e,2,e.Second,out var two)) return Geometry.Incomplete;
            var limits=e.First.Commands;
            bool first=one.x<Brake.Gate && one.y<limits.KneeLimit && one.z<limits.HipLimit;
            bool second=two.x<Brake.Gate && two.y<limits.KneeLimit && two.z<limits.HipLimit;
            return first ? (second ? Geometry.WithinBoth : Geometry.OverSecond) : (second ? Geometry.OverFirst : Geometry.OverBoth);
        }
        private static string NativeComparison(in Episode e)
        {
            if (!e.First.Interval.Known || !e.Second.Interval.Known) return "INCOMPLETE_HORIZON";
            if (e.First.Interval.Pre.Reduced || e.Second.Interval.Pre.Reduced) return "REDUCED_STATIC_TRANSFER";
            var a=e.First.Commands; var b=e.Second.Commands;
            if (!a.Frame.ClockValid || !b.Frame.Follows(a.Frame)) return "LEFT_CONTEXT_UNKNOWN";
            if (a.OnPhysicalTrajectory || b.OnPhysicalTrajectory) return "PHYSICAL_LEFT_BRAKE";
            if (a.Concurrent || b.Concurrent) return "CONCURRENT_ACTION";
            if (!a.LeftStrong || !b.LeftStrong || b.Frame.Age>FootContactGeometryLimits.RecoveryMaxSourceAgeSeconds) return "STANCE_OR_SOURCE_CHANGED";
            if (!Brake.PeerKnown(a) || !Brake.PeerKnown(b) || !b.Right.Foot.Follows(a.Right.Foot)) return "PEER_CONTEXT_UNKNOWN";
            if (!a.Hips.Bounded || !b.Hips.Bounded || a.Hips.Parent!=b.Hips.Parent || a.Hips.Left!=b.Hips.Left || a.Hips.Right!=b.Hips.Right) return "HIP_CONTEXT_CHANGED";
            if (a.RightMask!=b.RightMask || a.Right.Foot.Active!=b.Right.Foot.Active || a.Right.Foot.Precontact!=b.Right.Foot.Precontact) return "PEER_SUPPORT_CHANGED";
            if (!e.First.Interval.Solve.ReadImpulse || !e.Second.Interval.Solve.ReadImpulse) return "LEFT_IMPULSE_UNKNOWN";
            if (e.First.Interval.Solve.GroundY==0f || e.Second.Interval.Solve.GroundY==0f) return "LEFT_ZERO_GROUND_IMPULSE";
            if (!e.First.RightVisited || !e.Second.RightVisited) return "PEER_ENDPOINT_UNKNOWN";
            if (a.Right.Loaded && (!e.First.RightImpulseKnown || !e.Second.RightImpulseKnown)) return "PEER_IMPULSE_UNKNOWN";
            if (a.Right.Loaded && (e.First.RightImpulse==0f || e.Second.RightImpulse==0f)) return "PEER_ZERO_GROUND_IMPULSE";
            return "TWO_NATIVE_INTERVALS_MATCHED";
        }

        private static void Outcome(StringBuilder b,in Episode e,int h,in Observation o)
        {
            var c=o.Commands;
            var i=o.Interval;
            b.Append("\nLEFT_LOADED_READBACK_V041960/origin-h=").Append(e.Start.Local).Append('|').Append(h)
                .Append("/actualAnkle-knee-hipMm=").Append(i.Known ? Mm(i.Solve.After.magnitude) : "NA").Append('|')
                .Append(i.Points.Known ? Mm(i.Points.Knee.magnitude) : "NA").Append('|').Append(i.Points.Known ? Mm(i.Points.Hip.magnitude) : "NA")
                .Append("/prePeerLocal-body-mask-active-loaded-minMm-gapMm=").Append(c.Right.Foot.Valid ? c.Right.Foot.Local+"|"+c.Right.Foot.Body : "NA|NA")
                .Append('|').Append(c.PeerMaskKnown ? ((int)c.RightMask).ToString() : "NA").Append('|').Append(c.Right.Foot.Valid ? c.Right.Foot.Active.ToString() : "NA")
                .Append('|').Append(c.Right.Foot.Valid ? c.Right.Loaded.ToString() : "NA").Append('|').Append(c.Right.Geometry ? Mm(c.Right.Min) : "NA")
                .Append('|').Append(c.Right.Geometry ? Mm(c.Right.Gap) : "NA").Append("/peerEndpoint-groundY_Ns=").Append(o.RightVisited).Append('|')
                .Append(o.RightImpulseKnown ? N(o.RightImpulse) : "NA")
                .Append("/preUpper-pelvis-peerUpper-pulse-rightAction=").Append(c.Hips.Known ? c.Upper+"|"+c.Hips.Parent+"|"+c.Hips.Right : "NA|NA|NA")
                .Append('|').Append(c.Frame.ClockValid ? c.PelvisPulse.ToString() : "NA").Append('|').Append(c.Frame.ClockValid ? c.RightDecision.ToString() : "NA")
                .Append("/preSourceAgeMs-concurrent-hipL_N-R_N-Lratio-Rratio=").Append(c.Frame.ClockValid ? Mm(c.Frame.Age) : "NA")
                .Append('|').Append(c.Frame.ClockValid ? c.Concurrent.ToString() : "NA").Append('|').Append(c.Hips.Known ? N(c.Hips.LeftN)+"|"+N(c.Hips.RightN)+"|"+N(c.Hips.LeftRatio)+"|"+N(c.Hips.RightRatio) : "NA|NA|NA|NA");
            b.Append("/conditionalAnkle-knee-hipMm=");
            if (Conditional(e,h,o,out var shifted)) b.Append(Mm(shifted.x)).Append('|').Append(Mm(shifted.y)).Append('|').Append(Mm(shifted.z));
            else b.Append("NA|NA|NA");
        }

        internal void Append(StringBuilder b)
        {
            for (int j=0;j<Math.Min(_warnings,DetailCapacity);j++)
            {
                ref var e=ref _rows[j];
                var c=e.First.Commands; var t=e.Trial;
                b.Append("\nLEFT_LOADED_WARNING_V041960/epoch-shared-local-source-root-lower-foot-floor=").Append(e.Start.Step.Epoch).Append('|').Append(e.Start.Step.Sequence)
                    .Append('|').Append(e.Start.Local).Append('|').Append(e.Start.Source.Sequence).Append('|').Append(e.Start.Root).Append('|').Append(e.Recent.Pre.Lower)
                    .Append('|').Append(e.Start.Body).Append('|').Append(e.Start.Floor).Append("/gap-forecast2Mm=").Append(Mm(e.Recent.Solve.After.magnitude)).Append('|').Append(Mm(e.Forecast))
                    .Append("/rateMps=").Append(N(e.Rate)).Append("/end=").Append(e.End).Append("/candidate=").Append(t.State)
                    .Append("/conditionalGeometry=").Append(GeometryResult(e)).Append("/nativeComparison=").Append(NativeComparison(e))
                    .Append("/raw-issued-cap=").Append(c.Commands ? V(c.Raw)+"|"+V(c.Issued)+"|"+N(c.Cap) : "NA|NA|NA")
                    .Append("/ankleXYZm=").Append(V(e.Recent.Solve.After))
                    .Append("/preKneeXYZm-vMps=").Append(c.Commands ? V(c.Knee)+"|"+V(c.KneeV) : "NA|NA")
                    .Append("/preHipXYZm-vMps=").Append(c.Hips.Known ? V(c.Hip)+"|"+V(c.HipV) : "NA|NA")
                    .Append("/lowerUpperMassKg-lowerUpperDrag=").Append(c.Commands ? N(c.Mass)+"|"+N(c.UpperMass)+"|"+N(c.LowerDrag)+"|"+N(c.UpperDrag) : "NA|NA|NA|NA")
                    .Append("/normal-lowerV-knownLowerJ-kneeJ-upperJ-footIssuedA=").Append(c.Commands ? V(c.Normal)+"|"+V(c.LowerV)+"|"+V(c.KnownImpulse)+"|"+V(c.KneeImpulse)+"|"+V(c.UpperImpulse)+"|"+V(c.FootIssued) : "NA|NA|NA|NA|NA|NA")
                    .Append("/sphereDownA-speedLimitA-ankleNeededA=").Append(t.BudgetKnown ? N(t.Available)+"|"+N(t.VelocityLimit) : "NA|NA")
                    .Append('|').Append(t.AnkleNeedKnown ? N(t.AnkleNeed) : "NA")
                    .Append("/virtualNet-upperDeltaA=").Append(t.State==Brake.Status.Feasible ? V(t.Net)+"|"+V(t.UpperDeltaA) : "NA|NA")
                    .Append("/virtualAnkle1-2-knee1-2-hip1-2Mm=").Append(t.State==Brake.Status.Feasible ? Mm(t.Ankle1)+"|"+Mm(t.Ankle2)+"|"+Mm(t.Knee1)+"|"+Mm(t.Knee2)+"|"+Mm(t.Hip1)+"|"+Mm(t.Hip2) : "NA|NA|NA|NA|NA|NA");
                IntervalRow(b,e.Start.Local,"HISTORY1",e.Earlier); IntervalRow(b,e.Start.Local,"HISTORY2",e.Recent);
                IntervalRow(b,e.Start.Local,"NEXT1",e.First.Interval); IntervalRow(b,e.Start.Local,"NEXT2",e.Second.Interval);
                Outcome(b,e,1,e.First); Outcome(b,e,2,e.Second);
            }
            b.Append("\nLEFT_LOADED_SUMMARY_V041960/scheduled-resolved-missing=").Append(_schedules).Append('|').Append(_resolved).Append('|').Append(_missed)
                .Append("/fullStreaks-longest=").Append(_streaks).Append('|').Append(_longestStreak)
                .Append("/pairsIdle-moving-unknown=").Append(_pairsByMotion[(int)FootLandingOpportunityAudit.SourceKind.Idle]).Append('|')
                .Append(_pairsByMotion[(int)FootLandingOpportunityAudit.SourceKind.Motion]).Append('|').Append(_pairsByMotion[(int)FootLandingOpportunityAudit.SourceKind.Unknown])
                .Append("/pairs-positiveBoundaries-warnings=").Append(_pairs).Append('|').Append(_positive).Append('|').Append(_warnings)
                .Append("/nativeGates-unwarned=").Append(_gates).Append('|').Append(_unwarned)
                .Append("/unwarnedWithPair-withoutPair=").Append(_unwarnedCovered).Append('|').Append(_unwarned-_unwarnedCovered).Append("/faults-detailOmitted=").Append(_faults).Append('|').Append(Math.Max(0,_warnings-DetailCapacity))
                .Append("/closures=");
            foreach (End s in Enum.GetValues(typeof(End))) if (s is not (End.Open or End.Gate3 or End.Clear3)) b.Append(s).Append('=').Append(_ends[(int)s]).Append(',');
            b.Append("/choices=");
            foreach (Brake.Status s in Enum.GetValues(typeof(Brake.Status))) b.Append(s).Append('=').Append(_choices[(int)s]).Append(',');
            b.Append("/conditionalGeometry=");
            foreach (Geometry s in Enum.GetValues(typeof(Geometry))) b.Append(s).Append('=').Append(_geometry[(int)s]).Append(',');
            b.Append("/scope=ALL_LEFT_FULL_SCHEDULES/authority=READ_ONLY/conditional=FROZEN_OTHER_INPUTS_AND_CONTACT_RESPONSE");
            _rolling?.Append(b,_pairs);
            _reference?.Append(b,_pairs);
            _lead?.AppendLead(b);
            _point?.AppendPoint(b);
            _sequence?.Append(b);
            if (_turnConfirmed!=null)
            {
                var printed=new System.Collections.Generic.HashSet<(int Epoch,int Shared,int Root,int Lower,int Shoe,int Floor)>();
                _turnConfirmed.AppendTurn(b,printed);
                _turnFive.AppendTurn(b,printed);
            }
            AppendPhysical(b);
        }
    }
}
