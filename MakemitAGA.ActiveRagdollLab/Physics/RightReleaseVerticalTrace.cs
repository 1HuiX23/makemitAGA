using System;
using System.Collections.Generic;
using System.Text;
using UnityEngine;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;
using Frame = MakemitAGA.ActiveRagdollLab.Physics.RightReleaseIssuedSequence.Receipt;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // Causal upper bound at the COM actually predicted by the free shoe. For a COM
    // inside the box the normal of its nearest face maximizes the lowest corner.
    internal sealed class RightReleaseVerticalTrace
    {
        internal static float Ceiling(Frame f)
        {
            return f?.Predicted==true ? CeilingAt(f,f.Issued.Com.y) : float.NaN;
        }
        internal static float MeasuredCeiling(Frame f) => f?.Geometry==true ? CeilingAt(f,f.Pose.Com.y) : float.NaN;
        private static float CeilingAt(Frame f,float comY)
        {
            var p=f.Pose.Box;
            var center=Quaternion.Inverse(p.FootR)*(p.FootAnkle-f.Pose.Com)+p.Center;
            var d=new Vector3(MathF.Abs(center.x)-p.Half.x,MathF.Abs(center.y)-p.Half.y,MathF.Abs(center.z)-p.Half.z);
            // Outside, align the normal with the vector from the COM to the nearest point of the box.
            float support=MathF.Max(d.x,MathF.Max(d.y,d.z));
            if (support>0f) support=new Vector3(MathF.Max(0f,d.x),MathF.Max(0f,d.y),MathF.Max(0f,d.z)).magnitude;
            return comY-(p.FloorCenter.y+p.FloorHalf.y)+support;
        }

        internal struct Tether
        {
            internal bool Known;
            internal float Spring, Damper, Transport, Raw, Base, Net;
        }
        internal struct Sample
        {
            internal bool Known;
            internal int Lower;
            internal float ComY, Vy, LowerComY, LowerAnkleVy;
            internal Tether Command;
        }
        internal struct Point
        {
            internal int Local,Shared,Epoch,Source,Continuity,Root,Body,Floor,Lower;
            internal float Top,Box,LowerAnkle,FootAnkle,FootAnkleVy,Dt,Age;
            internal Vector3 FloorCenter,FloorHalf;
            internal float SourceTime,SourceDt,FixedTime,UnscaledTime;
            internal bool Formal,Precontact,Free,Stamped,HasBodyPose;
            internal Sample Sample;
            internal Point(in Tick t)
            {
                Local=t.Local; Shared=t.Step.Sequence; Epoch=t.Step.Epoch; Source=t.Source.Clock.Sequence; Continuity=t.Source.Continuity;
                Root=t.Source.Root; Body=t.Body; Floor=t.Floor; Sample=t.Vertical; Lower=t.Vertical.Lower; HasBodyPose=Sample.Known;
                FloorCenter=t.RightFloorCenter; FloorHalf=t.RightFloorHalf; SourceTime=t.Source.Clock.Time; SourceDt=t.Source.Clock.Dt;
                FixedTime=t.Step.FixedTime; UnscaledTime=t.Step.UnscaledTime;
                Stamped=t.Step.Valid && t.Source.Clock.Valid && t.Step.Epoch==t.Source.Clock.Epoch &&
                    t.Step.SourceSequence==Source && Root!=0 && Body!=0 && Floor!=0 && float.IsFinite(t.BoxMin);
                Top=t.RightFloorCenter.y+t.RightFloorHalf.y; Box=t.BoxMin; LowerAnkle=t.Lower.y; FootAnkle=t.Foot.y; FootAnkleVy=t.Velocity.y;
                Dt=t.Step.Dt; Age=t.Age; Formal=t.Active; Precontact=t.Precontact; Free=t.DescentShoe.Free && !Formal && !Precontact;
            }
            // Positions and shoe velocity are also stamped in a free-segment receipt. They can
            // close a height balance even when the separate shin point-velocity read is unavailable.
            internal static Point FromFreeReceipt(in Tick t,Frame f)
            {
                var p=new Point(t);
                if (!p.HasBodyPose && f?.Geometry==true && f.Lower!=0)
                {
                    p.Lower=p.Sample.Lower=f.Lower;p.Sample.ComY=f.Pose.Com.y;p.Sample.Vy=f.Pose.Velocity.y;
                    p.Sample.LowerComY=f.LowerCom.y;p.Sample.LowerAnkleVy=float.NaN;
                    p.HasBodyPose=float.IsFinite(p.Sample.ComY) && float.IsFinite(p.Sample.LowerComY);
                }
                return p;
            }
            internal bool Follows(in Point p) => Stamped && p.Stamped && Local==p.Local+1 && Shared==p.Shared+1 && Epoch==p.Epoch && Root==p.Root &&
                Body==p.Body && Floor==p.Floor && Lower!=0 && Lower==p.Lower && Continuity==p.Continuity &&
                Source>=p.Source && SourceTime>=p.SourceTime && (Source!=p.Source || (SourceTime==p.SourceTime && SourceDt==p.SourceDt)) &&
                FixedTime>=p.FixedTime && UnscaledTime>=p.UnscaledTime && (FloorCenter-p.FloorCenter).sqrMagnitude<=1e-12f &&
                (FloorHalf-p.FloorHalf).sqrMagnitude<=1e-12f;
        }

        // Only three immediately preceding formal PREs can enter a new release.
        internal sealed class FormalHistory
        {
            private readonly Point[] _points=new Point[3];
            private int _next,_count;
            internal void Add(in Tick t)
            {
                var p=new Point(t);
                if (!p.Formal || t.EventFloor!=t.Floor || !p.Stamped || !p.Sample.Known) { Clear(); return; }
                if (_count>0)
                {
                    var last=_points[(_next+2)%3];
                    if (p.Local==last.Local && p.Shared==last.Shared && p.Epoch==last.Epoch && p.Root==last.Root && p.Body==last.Body && p.Lower==last.Lower && p.Floor==last.Floor) return;
                    if (!p.Follows(last)) Clear();
                }
                _points[_next]=p; _next=(_next+1)%3;_count=Math.Min(3,_count+1);
            }
            internal void CopyTo(RightReleaseVerticalTrace target,in Tick release)
            {
                if (_count==0 || !new Point(release).Follows(_points[(_next+2)%3])) return;
                for(int i=0;i<_count;i++) target.TakeFormal(_points[(_next+3-_count+i)%3]);
            }
            internal void Clear() { _next=_count=0; }
        }
        internal struct Row
        {
            internal Point At;
            internal bool Predicted, Paired, Inside, IssuedInside;
            internal float Ceiling, InertiaTravel, CommandTravel, DragTravel, Expected, ActualCom, LowerCom, LowerAnchor, FootAnchor, Lever, ActualBox;
            internal void PairTo(in Point p)
            {
                if (p.Follows(At) && p.HasBodyPose && At.HasBodyPose)
                {
                    Paired=true;
                    ActualCom=p.Sample.ComY-At.Sample.ComY; LowerCom=p.Sample.LowerComY-At.Sample.LowerComY;
                    LowerAnchor=p.LowerAnkle-At.LowerAnkle; FootAnchor=p.FootAnkle-At.FootAnkle;
                    ActualBox=p.Box-At.Box;
                    Lever=ActualBox-ActualCom+(p.Top-At.Top);
                }
            }
            internal static Row ForFree(in Point p,in Tick t,Frame f)
            {
                var r=new Row { At=p,Inside=t.Inside,Ceiling=RightReleaseVerticalTrace.Ceiling(f) };
                if (f?.Predicted==true)
                {
                    var box=f.Pose.Box;
                    r.IssuedInside=FootBoxGeometry.Inside(f.Issued.Foot,f.Issued.R,box.Center,box.Half,box.FloorCenter,box.FloorHalf);
                }
                r.Predicted=f?.Predicted==true && p.HasBodyPose && float.IsFinite(p.Sample.Vy) && float.IsFinite(r.Ceiling);
                if (r.Predicted)
                {
                    // Unity first adds a*dt and then damps the resulting velocity.
                    r.InertiaTravel=p.Sample.Vy*p.Dt;
                    r.CommandTravel=f.Motion.AppliedLinearA.y*p.Dt*p.Dt;
                    float damp=MathF.Max(0f,1f-f.Motion.LinearDrag*p.Dt);
                    r.DragTravel=(damp-1f)*(r.InertiaTravel+r.CommandTravel);
                    r.Expected=r.InertiaTravel+r.CommandTravel+r.DragTravel;
                }
                return r;
            }
        }
        private readonly Row[] _recent=new Row[4];
        private int _recentNext,_recentCount;
        private Row _pending;
        private bool _hasPending;
        private readonly List<Row> _rows=new();
        internal int FirstImpossible,Seed,PrefixCount;
        internal float SeedCeiling=float.NaN;
        private void TakeFormal(in Point p)
        {
            var r=new Row { At=p }; Join(p); Save(r); PrefixCount++;
            _pending=r;_hasPending=true;
        }
        private void Save(in Row row)
        {
            // Lists contain a small release prefix and up to two short neighborhoods.
            for(int i=0;i<_rows.Count;i++) if (_rows[i].At.Local==row.At.Local) { _rows[i]=row; return; }
            _rows.Add(row);
        }
        private void Join(in Point p)
        {
            if (!_hasPending) return;
            var r=_pending; _hasPending=false;
            r.PairTo(p);
            if (_recentCount>0 && _recent[(_recentNext+3)%4].At.Local==r.At.Local) _recent[(_recentNext+3)%4]=r;
            for(int i=0;i<_rows.Count;i++) if (_rows[i].At.Local==r.At.Local) { _rows[i]=r;break; }
        }
        internal void Observe(in Tick t,Frame f,bool seed)
        {
            var p=new Point(t); Join(p);
            if (!p.Free) return;
            var r=Row.ForFree(p,t,f);
            bool first=FirstImpossible==0 && r.Inside && r.IssuedInside && r.Predicted && r.Ceiling<RightReleaseDescent.Low;
            if (first) FirstImpossible=t.Local;
            if (seed) { Seed=t.Local;SeedCeiling=r.Ceiling; }
            if (first || seed)
                for(int i=0;i<_recentCount;i++) Save(_recent[(_recentNext+4-_recentCount+i)%4]);
            if (_freeOrigin==0) _freeOrigin=p.Local;
            if (p.Local-_freeOrigin<4 || (FirstImpossible!=0 && p.Local-FirstImpossible<=3) || (Seed!=0 && p.Local-Seed<=3)) Save(r);
            _recent[_recentNext]=r;_recentNext=(_recentNext+1)%4;_recentCount=Math.Min(4,_recentCount+1);
            _pending=r;_hasPending=true;
        }
        private int _freeOrigin;
        internal void Close() { _hasPending=false; }
        private static string N(float v) => RightFormalLoadAudit.Number(v);
        private static string Mm(float v) => RightFormalLoadAudit.Number(1000d*v);
        internal void Append(StringBuilder b,int origin)
        {
            b.Append("\nRIGHT_RELEASE_BUDGET_HEIGHT_V042230/origin=").Append(origin).Append("/formalPrefix-firstImpossible-seed=").Append(PrefixCount)
                .Append('|').Append(FirstImpossible).Append('|').Append(Seed).Append("/seedCeilingMm=").Append(Mm(SeedCeiling))
                .Append("/authority=FIXED_ISSUED_COM_UNRESTRICTED_ROTATION_UPPER_BOUND");
            foreach(var row in _rows) AppendRow(b,origin,row);
        }
        internal static void AppendRow(StringBuilder b,int origin,in Row r,bool freeHistory=false)
        {
            var p=r.At; var a=p.Sample;var cmd=a.Command;
            b.Append(freeHistory?"\nRIGHT_FREE_HEIGHT_STEP_V042260/origin-issue-next=":"\nRIGHT_RELEASE_BUDGET_HEIGHT_STEP_V042230/origin-issue-next=").Append(origin).Append('|').Append(p.Local).Append('|').Append(r.Paired?p.Local+1:0)
                .Append("/shared-source=").Append(p.Shared).Append('|').Append(p.Source).Append("/owner=").Append(p.Formal?"Formal":p.Free?"Free":"Other")
                .Append("/dt-ageMs=").Append(Mm(p.Dt)).Append('|').Append(Mm(p.Age)).Append("/boxMm=").Append(Mm(p.Box));
            if (p.HasBodyPose) b.Append("/com-shinCom-shinAnkle-shoeAnkleAboveMm=").Append(Mm(a.ComY-p.Top)).Append('|').Append(Mm(a.LowerComY-p.Top))
                .Append('|').Append(Mm(p.LowerAnkle-p.Top)).Append('|').Append(Mm(p.FootAnkle-p.Top))
                .Append("/com-shinAnkle-shoeAnkleVy=").Append(N(a.Vy)).Append('|').Append(N(a.LowerAnkleVy)).Append('|').Append(N(p.FootAnkleVy));
            else b.Append("/bodyReading=Missing");
            if (cmd.Known) b.Append("/spring-damper-transport-raw-clampDelta-amendDelta-ownerNetAy=").Append(N(cmd.Spring)).Append('|').Append(N(cmd.Damper))
                .Append('|').Append(N(cmd.Transport)).Append('|').Append(N(cmd.Raw)).Append('|').Append(N(cmd.Base-cmd.Raw)).Append('|').Append(N(cmd.Net-cmd.Base)).Append('|').Append(N(cmd.Net));
            else b.Append("/tether=Missing");
            if (r.Predicted) b.Append("/insideStart-issued=").Append(r.Inside).Append('|').Append(r.IssuedInside)
                .Append("/inherited-accel-drag-expectedComDyMm=").Append(Mm(r.InertiaTravel)).Append('|').Append(Mm(r.CommandTravel))
                .Append('|').Append(Mm(r.DragTravel)).Append('|').Append(Mm(r.Expected)).Append("/nextCeilingMm=").Append(Mm(r.Ceiling));
            if (r.Paired) b.Append("/actualCom-shinCom-shinAnkle-shoeAnkle-leverAtCom-boxDyMm=").Append(Mm(r.ActualCom)).Append('|').Append(Mm(r.LowerCom))
                .Append('|').Append(Mm(r.LowerAnchor)).Append('|').Append(Mm(r.FootAnchor)).Append('|').Append(Mm(r.Lever)).Append('|').Append(Mm(r.ActualBox));
            if (r.Predicted && r.Paired) b.Append("/comClosureErrorMm=").Append(Mm(r.ActualCom-r.Expected));
        }
    }
}
