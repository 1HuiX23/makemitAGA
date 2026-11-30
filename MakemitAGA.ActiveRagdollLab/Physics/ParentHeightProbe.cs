using System;
using System.Globalization;
using System.Text;
using MakemitAGA.ActiveRagdollLab.Model;
using MakemitAGA.ActiveRagdollLab.Runtime;
using UnityEngine;
using Sample = MakemitAGA.ActiveRagdollLab.Physics.FootLandingOpportunityAudit.Sample;

namespace MakemitAGA.ActiveRagdollLab.Physics
{
    // One alternative COM command from the receiver's original N input. The live controller never
    // consumes this result. Frozen leg rotations and gaps describe geometry, not solver response.
    internal static partial class ParentHeightProbe
    {
        internal struct Input
        {
            internal PhysicsStepContext Step;
            internal string Arm;
            internal Vector3 Position, Velocity, Goal, GoalV, PreviousRequest, PreviousAllocated, SettledV;
            internal bool Feedback, ReceiverReady;
            internal Vector3 ActualCom, PositionError, VelocityError;
            internal float PositionLimit;
            internal SupportReferenceContext Support;
            internal float FloorY, SampledPelvisY;
            internal Vector3 CommittedPosition, CommittedV;
        }

    }
}
