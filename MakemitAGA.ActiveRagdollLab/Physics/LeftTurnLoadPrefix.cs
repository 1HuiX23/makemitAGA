using System;
using Rise = MakemitAGA.ActiveRagdollLab.Physics.LeftSupportAnkleRise;
using Brake = MakemitAGA.ActiveRagdollLab.Physics.LeftLoadedAnkleBrake;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // One prefix per moving ordinary left handoff after the paired release.
    // Only completed, consecutive positive full-load solves can supply history.
    internal struct LeftTurnLoadPrefix
    {
        internal const int ObservedLoads = 8;
        internal const int Lookahead = 6;
        internal struct Signal
        {
            internal bool Confirmed, FiveLoaded;
            internal int Entry, Local, Target;
            internal float Rate;
        }

        internal int Count, EligiblePairs, FirstWarning, FirstConfirmation, FirstFive;
        internal bool Broken;
        private int _last, _lastWarning;
        private bool _previousTurn;
        private float _previousRate, _previousLower;
        private UnityEngine.Vector3 _lastGap;

        internal static bool EligibleEntry(in Rise.PreRow p) =>
            p.Ordinary && p.Target>0 && p.Target<p.Frame.Local && Rise.IsMoving(p.Motion);
        internal static bool TurnOrStart(string motion) => motion is "TURN" or "ACCEL";

        internal void Cut() { if (Count<ObservedLoads) Broken=true; }

        internal Signal Observe(int entry,int firstLoad,in Rise.PreRow pre,in Rise.Solve s,float nextDt)
        {
            if (Broken || Count==ObservedLoads) return default;
            float dt=pre.Frame.Step.Dt;
            float before=s.Before.magnitude, after=s.After.magnitude;
            if (!pre.Full || !pre.Formal || !pre.Known || !s.ReadImpulse || !(s.GroundY>0f) ||
                !float.IsFinite(s.GroundY) || !s.PointPairKnown || !float.IsFinite(before) || !float.IsFinite(after) ||
                !(dt>0f && dt<=.1f && nextDt>0f && nextDt<=.1f) || s.From!=pre.Frame.Local || s.To!=s.From+1 ||
                s.From!=(Count==0 ? firstLoad : _last) || (Count>0 && (_lastGap-s.Before).sqrMagnitude>1e-10f) ||
                !float.IsFinite(s.ComY) || !float.IsFinite(s.LeverY) ||
                MathF.Abs(s.After.y-s.Before.y-(s.LowerY-s.FootY))>.00001f ||
                MathF.Abs(s.After.y-s.Before.y-(s.ComY+s.LeverY))>.00001f)
            { Cut(); return default; }

            Count++;
            bool turn=pre.Frame.CurrentGait && pre.Strong && TurnOrStart(pre.Motion) &&
                pre.Frame.Age>=0f && pre.Frame.Age<=FootContactGeometryLimits.RecoveryMaxSourceAgeSeconds;
            float radial=(after-before)/dt, lower=s.LowerY/dt;
            float radialRate=MathF.Min(_previousRate,radial);
            float rate=MathF.Min(radialRate,MathF.Min(_previousLower,lower));
            bool pair=_previousTurn && turn;
            if (pair) EligiblePairs++;
            _previousTurn=turn; _previousRate=radial; _previousLower=lower;
            _last=s.To; _lastGap=s.After;
            // The ordinary two-solve warning retains priority. A closing shoe alone cannot
            // supply the rising-lower signal. Each historical rate uses its own solve time.
            if (!pair || !(rate>0f && after+2f*nextDt*radialRate<Brake.Gate &&
                after+Lookahead*nextDt*rate>=Brake.Gate)) return default;
            if (FirstWarning==0) FirstWarning=s.To;
            bool persistent=_lastWarning==s.From;
            _lastWarning=s.To;
            if (!persistent) return default;
            var signal=new Signal { Entry=entry, Local=s.To, Rate=rate,
                Confirmed=FirstConfirmation==0, FiveLoaded=FirstFive==0 && Count>=5 };
            if (signal.Confirmed) FirstConfirmation=s.To;
            if (signal.FiveLoaded) FirstFive=s.To;
            return signal;
        }
    }
}
