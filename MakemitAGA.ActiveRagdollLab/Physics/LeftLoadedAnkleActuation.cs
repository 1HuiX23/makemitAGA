using UnityEngine;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    internal static partial class LeftLoadedAnkleBrake
    {
        internal enum Mode { Off, Observe, Apply }
        internal enum Issue { None, Rejected, OwnerUnavailable, Observed, Applied, LowerFault, UpperFault, PublishFault, EvidenceFault }

        internal static Mode ForArm(string arm) =>
            PelvisDynamicReceiverIsolation.IsDynamicHipArm(arm) ? Mode.Apply : Mode.Off;

        internal static Mode ReserveForArm(string arm) =>
            ForArm(arm);

        internal static bool Attempted(Issue issue) => issue is Issue.Applied or Issue.LowerFault or Issue.UpperFault or Issue.PublishFault or Issue.EvidenceFault;
        internal static bool Failed(Issue issue) => issue is Issue.LowerFault or Issue.UpperFault or Issue.PublishFault or Issue.EvidenceFault;

        // Both baseline commands have already returned from AddForce. Submit only the difference
        // to the two original COM force owners before this solve, with the original normal.
        internal interface IPair
        {
            bool Owns(in Context c);
            void AddLower(Vector3 acceleration);
            void AddUpper(Vector3 force);
            void Publish(in Context c,Vector3 net,Vector3 upperNetForce);
        }

        internal static bool ValidPair(in Context c,in Trial t) => PairForces(c,t,out _,out _,out _);
        private static bool PairForces(in Context c,in Trial t,out Vector3 delta,out Vector3 upperDelta,out Vector3 upperNet)
        {
            delta=-(t.LimitNormal ? c.Normal : Vector3.up)*t.DownA;
            upperDelta=-Vector3.Dot(delta,c.Normal)*c.Mass*c.Normal;
            upperNet=-Vector3.Dot(t.Net,c.Normal)*c.Mass*c.Normal;
            return (t.DownA>0f && t.DownA<=t.VelocityLimit && t.Net.magnitude<=c.Cap+.00001f) &&
                !(t.LimitNormal && (!RightUnloaded(c) || !(t.ExtraNormalA>=0f) || t.DownA!=Vector3.Dot(c.Issued,c.Normal)+t.ExtraNormalA)) &&
                Same(c.Issued+delta,t.Net) && Same(t.UpperDeltaA*c.UpperMass,upperDelta) &&
                Same((upperNet-upperDelta)*c.Frame.Step.Dt,c.UpperImpulse);
        }

        internal static Issue Submit(Mode mode,Mode live,in Context c,in Trial t,IPair pair)
        {
            if (mode==Mode.Off || mode!=live || t.State!=Status.Feasible) return Issue.Rejected;
            if (!PairForces(c,t,out var delta,out var upperDelta,out var upperNet)) return Issue.Rejected;
            try { if (pair==null || !pair.Owns(c)) return Issue.OwnerUnavailable; }
            catch { return Issue.OwnerUnavailable; }
            if (mode==Mode.Observe) return Issue.Observed;
            try { pair.AddLower(delta); }
            catch { return Issue.LowerFault; }
            try { pair.AddUpper(upperDelta); }
            catch { return Issue.UpperFault; }
            try { pair.Publish(c,t.Net,upperNet); }
            catch { return Issue.PublishFault; }
            return Issue.Applied;
        }
    }
}
