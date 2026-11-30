using System;
using System.Collections.Generic;
using System.Text;
using UnityEngine;
using Phase = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Phase;
using Trace = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace;
using Tick = MakemitAGA.ActiveRagdollLab.Physics.BilateralFootTransitionTrace.Tick;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightReleaseHeightReplay
    {
        [Flags] private enum Mark { None=0, FirstStrong=1, Precontact=2, NativeDecision=4, LaneCut=8 }

        // At most one first strong, one first precontact, one decision and three independent lane cuts.
        private readonly List<Boundary> _boundaries=new List<Boundary>();

        private readonly struct PlaneReading
        {
            internal readonly float Minimum;
            internal readonly bool Measured, Inside;

            internal PlaneReading(Vector3 ankle,Quaternion rotation,in Tick t)
            {
                var p=t.RightPose;
                Measured=HipPointPairMobility.V(ankle) && HipPointPairMobility.V(p.Center) &&
                    HipPointPairMobility.V(p.Half) && p.Half.x>0f && p.Half.y>0f && p.Half.z>0f &&
                    RightFootTorqueForecast.ValidRotation(rotation) && float.IsFinite(p.PlaneTop) &&
                    t.RightFloorHalf.x>0f && t.RightFloorHalf.z>0f &&
                    MathF.Abs(p.PlaneTop-(t.RightFloorCenter.y+t.RightFloorHalf.y))<=1e-6f;
                Minimum=Measured ? FootBoxGeometry.Minimum(ankle,rotation,p.Center,p.Half)-p.PlaneTop : float.NaN;
                Inside=Measured && FootBoxGeometry.Inside(ankle,rotation,p.Center,p.Half,t.RightFloorCenter,t.RightFloorHalf);
            }
            internal string Footprint => Measured ? Inside.ToString() : "NA";
        }

        private readonly struct Boundary
        {
            private readonly Mark _marks;
            private readonly Row _r;
            private readonly int _epoch,_root,_body,_floor,_held,_previousHalf,_cutLocal,_eventFloor,_depthLatch;
            private readonly bool _near,_inside,_qualified,_fresh,_formal,_pre,_halfRead,_activeAtStart;
            private readonly float _age,_sourceDt,_floorTop,_nativeRaw,_boxMin,_predicted;
            private readonly Phase _phase;
            private readonly string _motion,_outcome,_halfCut;
            private readonly FootGaitEvidence _gait;
            private readonly FootGroundIdentityReading _identity;
            private readonly OrdinaryFootEntry.Sample _entry;
            private readonly PlaneReading _animation,_goal;

            internal Boundary(Mark marks,in Tick t,in Row r,float raw,bool near,bool activeAtStart,int previousHalf,string halfCut,int cutLocal)
            {
                _marks=marks; _r=r; _nativeRaw=raw; _boxMin=t.BoxMin;
                _epoch=t.Step.Epoch; _root=t.Source.Root; _body=t.Body; _floor=t.Floor; _held=t.Held; _age=t.Age;
                _floorTop=t.RightFloorCenter.y+t.RightFloorHalf.y; _near=near; _fresh=t.Fresh; _inside=t.Inside;
                _qualified=t.QualifiedIdentity; _formal=t.Active; _pre=t.Precontact; _phase=t.Phase;
                _sourceDt=t.Source.Clock.Dt; _activeAtStart=activeAtStart;
                _eventFloor=t.EventFloor; _depthLatch=t.NativeDepthLatch; _predicted=t.RightPredictionKnown ? t.RightPredicted : float.NaN;
                _motion=t.Motion; _gait=t.Gait; _identity=t.RightIdentity; _entry=t.Entry;
                _animation=new PlaneReading(t.Target,t.RightPose.Source,t); _goal=new PlaneReading(t.Lower,t.RightPose.Control,t);
                _outcome=t.Active && t.Ordinary ? "Ordinary" : t.Active && t.Recovery ? "Recovery" : !t.Active && t.Miss ? "FirstMiss" : "None";
                _previousHalf=previousHalf; _halfCut=halfCut; _cutLocal=cutLocal; _halfRead=r.HalfRead;
            }

            internal void Append(StringBuilder b,int origin)
            {
                var r=_r;
                b.Append("\nRIGHT_RELEASE_HEIGHT_BOUNDARY_V042190/origin-local-shared-source=").Append(origin).Append('|')
                    .Append(r.Local).Append('|').Append(r.Shared).Append('|').Append(r.Source)
                    .Append("/marks=").Append(_marks).Append("/epoch-root-foot-floor=").Append(_epoch).Append('|')
                    .Append(_root).Append('|').Append(_body).Append('|').Append(_floor)
                    .Append("/physicsDt-ageMs-fresh-held=").Append(Mm(r.Dt)).Append('|').Append(Mm(_age)).Append('|').Append(_fresh).Append('|').Append(_held)
                    .Append("/sourceDtMs=").Append(Mm(_sourceDt))
                    .Append("/motion-phase-strong-swing=").Append(_motion??"NA").Append('|').Append(_phase).Append('|').Append(r.Strong).Append('|').Append(_gait.Swing)
                    .Append("/sourceNear-actualInside=").Append(_near).Append('|').Append(_inside)
                    .Append("/gaitRawStrong-clearanceMm-tangent-normalMps=").Append(_gait.Stance).Append('|').Append(Mm(_gait.Clearance))
                    .Append('|').Append(N(_gait.Tangent)).Append('|').Append(N(_gait.SignedNormal))
                    .Append("/hits-same-probeFloor-selected-qualified=").Append(_gait.Hits).Append('|').Append(_gait.Same)
                    .Append('|').Append(_gait.Surface).Append('|').Append(_gait.Surface!=0 && _gait.Surface==_floor).Append('|').Append(_qualified);
                _identity.Append(b,_floor);
                b.Append("/entryConfirmed-held-legacyReady=");
                if (_entry.Local==r.Local && _entry.Floor==_floor)
                    b.Append(_entry.Confirmed).Append('|').Append(_entry.IdentityHeld).Append('|').Append(_entry.LegacyReady);
                else b.Append("NA|NA|NA");
                b.Append("/pairedRef-actualRef=").Append(r.Reference).Append('|').Append(!float.IsFinite(r.Actual) ? "Unavailable" : r.Reference==Trace.Reference.Entry ? "Entry" : "SelectedPlane")
                    .Append("/pairedRaw-goal-actual-boxMm=").Append(Mm(_nativeRaw)).Append('|').Append(Mm(r.Goal)).Append('|').Append(Mm(r.Actual)).Append('|').Append(Mm(_boxMin))
                    .Append("/planeRaw-goalMm=").Append(Mm(_animation.Minimum)).Append('|').Append(Mm(_goal.Minimum))
                    .Append("/raw-goalInside=").Append(_animation.Footprint).Append('|').Append(_goal.Footprint)
                    .Append("/floorTopWorldM=").Append(N(_floorTop))
                    .Append("/nativeAnkleXYZ-normMm=").Append(Mm(r.GapVector.x)).Append('|').Append(Mm(r.GapVector.y)).Append('|').Append(Mm(r.GapVector.z)).Append('|').Append(Mm(r.NativeGap))
                    .Append("/nativeDecision-formal-pre=").Append(_outcome).Append('|').Append(_formal).Append('|').Append(_pre)
                    .Append("/eventFloor-depthLatch-nativePredMm=").Append(_eventFloor).Append('|').Append(_depthLatch).Append('|').Append(Mm(_predicted))
                    .Append("/halfEndpoint=").Append(!_halfRead ? "Unavailable" : _previousHalf>0 ? "Conditioned" : "NativeUnchanged")
                    .Append("/halfPreviousCommand-min-gapMm=").Append(_previousHalf).Append('|').Append(_halfRead ? Mm(r.HalfMin) : "NA")
                    .Append('|').Append(_halfRead ? Mm(r.HalfGap) : "NA")
                    .Append("/halfCut-local=").Append(_halfCut??"None").Append('|').Append(_cutLocal)
                    .Append("/freeCommand=").Append(_formal || _pre ? "ContactOwner" : !_activeAtStart ? "NotRequestedAfterCut" :
                        r.Command.Tether.IssuedLocal==r.Local ? "Stamped" : "MissingReceipt")
                    .Append("/commandStamp=").Append(r.Command.Tether.IssuedLocal==r.Local ? r.Local.ToString() : "NA");
            }
        }
    }
}
