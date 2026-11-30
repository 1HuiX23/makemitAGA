using Frame = MakemitAGA.ActiveRagdollLab.Physics.LeftReleaseContact.Frame;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal sealed partial class RightFootPrecontact
    {
        // Produced before the ordinary-entry lifecycle consumes LinkedOrigin. The longer-lived
        // link alone may span an unrelated interval after the original collider was disabled.
        internal readonly struct EntryProof
        {
            internal readonly Frame Entry;
            internal readonly int Origin, CloseLocal, Solves, Verified, Callbacks;
            internal readonly End Reason;
            internal readonly float CloseMinimum;
            private readonly bool _shallowExit;
            internal EntryProof(in Frame entry,int origin,End reason,int close,int solves,int verified,int callbacks,bool shallowExit=false,float closeMinimum=float.NaN)
            {
                Entry=entry; Origin=origin; Reason=reason; CloseLocal=close;
                Solves=solves; Verified=verified; Callbacks=callbacks; _shallowExit=shallowExit; CloseMinimum=closeMinimum;
            }
            private bool SameEntry(in Frame f,int linked) => Origin>0 && Origin==linked && Origin<CloseLocal &&
                Solves>0 && Verified==Solves && Callbacks>0 && f.ClockValid && f.Continuity>0 && f.Floor!=0 &&
                RightFirstReadyRescue.Same(Entry,f);
            internal bool Matches(in Frame f,int linked) => SameEntry(f,linked) &&
                (Reason==End.Handoff && CloseLocal==f.Local || Reason==End.ExtensionLimit && CloseLocal+1==f.Local);
            internal bool MatchesShallowExit(in Frame f,int linked) => _shallowExit && Reason==End.NearGroundExit &&
                CloseLocal+1==f.Local && LowerEdge(CloseMinimum) && SameEntry(f,linked);
        }
        // The collider still closes at the original limit. Only its verified provenance can cross
        // one off solve, and only for one additional tolerance unit below the lower edge.
        private static bool LowerEdge(float min) => min>=-2f*NearGroundZeroToleranceMeters && min< -NearGroundZeroToleranceMeters;
        private Sample _closedSample;
        private static bool SameFoot(in Sample a,in Sample b) => a.Body!=0 && a.Root!=0 && a.Continuity>0 &&
            a.Body==b.Body && a.Root==b.Root && a.Continuity==b.Continuity;

        internal EntryProof ProofAtEntry(in Frame entry)
        {
            var s=_last;
            if (Tracking || !s.Clock || !s.Geometry || !s.Fresh || !s.PhaseKnown || s.Lift ||
                _current.Origin==0 || LinkedOrigin!=_current.Origin || _current.Support!=s.Support || (entry.Floor!=0 && entry.Floor!=s.Support) ||
                _current.Solves<=0 || _current.VerifiedUnloaded!=_current.Solves || _current.LoadViolations!=0 ||
                !_current.StableFoot || _current.Callbacks==0 || _current.IdentifiedCallbacks!=_current.Callbacks ||
                _current.MissingImpulse!=0 || !SameFoot(_closedSample,s) || !SameFloor(_closedSample,s) ||
                !entry.Step.Matches(s.Step) || !entry.Source.Matches(s.Source) || entry.Local!=s.Local ||
                entry.Root!=s.Root || entry.Body!=s.Body || entry.Continuity!=s.Continuity) return default;
            bool handoff=_current.Reason==End.Handoff && _closedSample.Local==s.Local && _closedSample.Step.Matches(s.Step);
            bool adjacent=_current.Reason==End.ExtensionLimit && Adjacent(_closedSample,s);
            bool shallow=_current.Reason==End.NearGroundExit && _current.Extended && Adjacent(_closedSample,s) &&
                _closedSample.Fresh && _closedSample.PhaseKnown && !_closedSample.Lift && LowerEdge(_closedSample.Min) &&
                !s.Swing && s.Min>=0f && RightNearGroundCandidate.InBand(s.Min) &&
                RightNearGroundCandidate.InBand(s.Predicted);
            if (!(handoff || adjacent || shallow) || _current.Last!=_closedSample.Local ||
                _current.LastUnloadedLocal+1!=_closedSample.Local) return default;
            var exact=entry;
            // Before this lifecycle authorizes the collider, the retention frame may have no floor.
            exact.Floor=s.Support;
            return new EntryProof(exact,_current.Origin,_current.Reason,_current.Last,_current.Solves,
                _current.VerifiedUnloaded,_current.IdentifiedCallbacks,shallow,_closedSample.Min);
        }
    }
}
