using UnityEngine;

public sealed class BallVisualEqualizerSync : MonoBehaviour
{
    // ================================================================
    // Hybrid state
    // ================================================================

    public enum EqualizerPhase
    {
        Synchronized,
        ReleaseArmed,
        FreeFlight,
        LowerContact,
        HopperFlight,
        UpperContact,
        Reacquiring
    }


    [System.Serializable]
    private struct ReleaseFrame
    {
        public Vector3 position;
        public Vector3 velocity;
        public Vector3 angularVelocity;

        public float speed;
        public float kineticEnergy;
        public float sourceEnergy;
        public float envelopeEntryHeight;
    }


    [System.Serializable]
    private struct ContactFrame
    {
        public bool valid;
        public bool envelopeContact;

        public Vector3 point;
        public Vector3 normal;

        public Vector3 incidentVelocity;
        public Vector3 tangentVelocity;
        public Vector3 inwardNormalVelocity;

        public float speed;
        public float tangentSpeed;
        public float inwardNormalSpeed;
        public float outwardNormalSpeedAfterSolver;

        public float incidenceAngleDeg;

        public float totalKineticEnergy;
        public float tangentEnergy;
        public float normalEnergy;
        public float normalEnergyRatio;

        public float estimatedRestitution;
        public float normalImpulse;
    }


    // ================================================================
    // References
    // ================================================================

    [Header("References")]
    [SerializeField]
    private Rigidbody ballVisual;

    [SerializeField]
    private Rigidbody ballVisualEqualizer;

    [SerializeField]
    private SphereCollider ballVisualEqualizerCollider;

    [SerializeField]
    private BallVisualNegativeEnvelopeCollider negativeEnvelope;


    // ================================================================
    // Runtime - Read Only
    // ================================================================

    [Header("Runtime - Read Only")]
    [SerializeField]
    private bool synchronized = true;

    [SerializeField]
    private EqualizerPhase phase =
        EqualizerPhase.Synchronized;

    [SerializeField]
    private float phaseElapsed;

    [SerializeField]
    private ReleaseFrame releaseFrame;

    [SerializeField]
    private ContactFrame lastContactFrame;

    [SerializeField]
    private int lowerContactCount;

    [SerializeField]
    private int upperContactCount;

    [SerializeField]
    private float positionErrorToBallVisual;

    [SerializeField]
    private float velocityErrorToBallVisual;

    [SerializeField]
    private float currentKineticEnergy;


    // ================================================================
    // Public read only
    // ================================================================

    public bool IsSynchronized =>
        synchronized;

    public EqualizerPhase Phase =>
        phase;

    public float EqualizerMass =>
        ballVisualEqualizer
            ? Mathf.Max(
                0.0001f,
                ballVisualEqualizer.mass)
            : 1f;

    public float PositionErrorToBallVisual =>
        positionErrorToBallVisual;

    public float VelocityErrorToBallVisual =>
        velocityErrorToBallVisual;

    public float CurrentKineticEnergy =>
        currentKineticEnergy;


    // ================================================================
    // Unity
    // ================================================================

    private void Start()
    {
        ResolveReferences();

        if (!ballVisual ||
            !ballVisualEqualizer)
        {
            Debug.LogError(
                "[EQUALIZER] References are missing.",
                this);

            return;
        }

        ConfigureCollisionIgnore();

        // ------------------------------------------------------------
        // Initial ownership:
        // BallVisual owns the Equalizer completely.
        // ------------------------------------------------------------

        synchronized = true;

        ballVisualEqualizer.useGravity =
            false;

        ballVisualEqualizer.detectCollisions =
            false;

        ballVisualEqualizer.isKinematic =
            true;

        CopyBallVisualPose();

        TransitionTo(
            EqualizerPhase.Synchronized,
            "Start");

        LogPhysicsMaterialState(
            "START");
    }


    private void FixedUpdate()
    {
        phaseElapsed +=
            Mathf.Max(
                Time.fixedDeltaTime,
                0.000001f);

        if (!ballVisual ||
            !ballVisualEqualizer)
        {
            return;
        }

        // ------------------------------------------------------------
        // Synchronized:
        // Equalizer is not an independent plant yet.
        // BallVisual owns its pose.
        // ------------------------------------------------------------

        if (synchronized)
        {
            CopyBallVisualPose();
            UpdateObserver();
            return;
        }

        // ------------------------------------------------------------
        // Dynamic Hopper:
        // Do NOT overwrite position / velocity.
        // Unity Physics is the plant.
        // ------------------------------------------------------------

        UpdateObserver();
        UpdateDynamicPhaseFromContacts();
    }


    // ================================================================
    // Reference resolution
    // ================================================================

    private void ResolveReferences()
    {
        if (!ballVisualEqualizerCollider &&
            ballVisualEqualizer)
        {
            ballVisualEqualizerCollider =
                ballVisualEqualizer.GetComponent<
                    SphereCollider>();
        }

        if (!ballVisual)
        {
            GameObject ballVisualObject =
                GameObject.Find(
                    "BallVisual");

            if (ballVisualObject)
            {
                ballVisual =
                    ballVisualObject.GetComponent<
                        Rigidbody>();
            }
        }

        if (!negativeEnvelope)
        {
            negativeEnvelope =
                FindFirstObjectByType<
                    BallVisualNegativeEnvelopeCollider>();
        }
    }


    private void ConfigureCollisionIgnore()
    {
        if (!ballVisual ||
            !ballVisualEqualizerCollider)
        {
            return;
        }

        SphereCollider ballVisualCollider =
            ballVisual.GetComponent<
                SphereCollider>();

        if (!ballVisualCollider)
            return;

        Physics.IgnoreCollision(
            ballVisualCollider,
            ballVisualEqualizerCollider,
            true);
    }


    // ================================================================
    // Normal synchronization
    // ================================================================

    public void Equalize()
    {
        if (!synchronized)
            return;

        CopyBallVisualPose();
    }


    private void CopyBallVisualPose()
    {
        if (!ballVisual ||
            !ballVisualEqualizer)
        {
            return;
        }

        // ------------------------------------------------------------
        // Kinematic synchronized state:
        //
        // Do not write linearVelocity / angularVelocity here.
        // Unity rejects velocity assignment to a kinematic Rigidbody.
        //
        // Synchronization means:
        //
        //     x_E = x_B
        //     q_E = q_B
        //
        // Velocity is captured immediately before Release and is then
        // assigned after the Equalizer becomes Dynamic.
        // ------------------------------------------------------------

        ballVisualEqualizer.transform.SetPositionAndRotation(
            ballVisual.position,
            ballVisual.rotation);
    }


    // ================================================================
    // BallVisual -> Equalizer Handoff
    // ================================================================

    public bool ReleaseToEnvelopeSimulation(
        Vector3 equalizerLaunchVelocity,
        float sourceEnergyJoule,
        float envelopeEntryHeight)
    {
        ResolveReferences();

        // ------------------------------------------------------------
        // Previous Hopper -> next Incident reset map
        //
        // 以前は synchronized == false のまま次のSlopeへ入ると、
        //
        //     if (!synchronized) return false;
        //
        // で2回目以降のReleaseを全て拒否していた。
        //
        // その結果、
        //   - Equalizerは前SlopeのPhysics軌道を走り続ける
        //   - BallVisualとの距離が拡大する
        //   - 次のEnvelopeが生成されない
        //
        // 次のIncidentが要求された時点をHybrid SystemのReset Mapとし、
        // まずBallVisualへ完全再同期してから新しいEnvelopeをArmする。
        // ------------------------------------------------------------

        if (!synchronized)
        {
            ReacquireForNextIncident();
        }

        if (!synchronized)
        {
            Debug.LogWarning(
                "[EQUALIZER] Reacquire for next incident failed.",
                this);

            return false;
        }

        if (!ballVisual ||
            !ballVisualEqualizer ||
            !negativeEnvelope)
        {
            Debug.LogError(
                "[EQUALIZER] Release references are missing.",
                this);

            return false;
        }

        if (equalizerLaunchVelocity.sqrMagnitude <=
            0.000001f)
        {
            Debug.LogWarning(
                "[EQUALIZER] Launch velocity is zero.",
                this);

            return false;
        }


        // ------------------------------------------------------------
        // ① Reset map: exact synchronization immediately before release.
        // ------------------------------------------------------------

        CopyBallVisualPose();

        Vector3 releasePosition =
            ballVisual.position;

        Quaternion releaseRotation =
            ballVisual.rotation;

        Vector3 releaseAngularVelocity =
            ballVisual.angularVelocity;


        // ------------------------------------------------------------
        // ② Capture initial condition.
        //
        // This is a state snapshot, not a continuously updated target.
        // ------------------------------------------------------------

        float releaseSpeed =
            equalizerLaunchVelocity.magnitude;

        releaseFrame =
            new ReleaseFrame
            {
                position =
                    releasePosition,

                velocity =
                    equalizerLaunchVelocity,

                angularVelocity =
                    releaseAngularVelocity,

                speed =
                    releaseSpeed,

                kineticEnergy =
                    0.5f *
                    EqualizerMass *
                    releaseSpeed *
                    releaseSpeed,

                sourceEnergy =
                    Mathf.Max(
                        0f,
                        sourceEnergyJoule),

                envelopeEntryHeight =
                    Mathf.Max(
                        0f,
                        envelopeEntryHeight)
            };


        TransitionTo(
            EqualizerPhase.ReleaseArmed,
            "ReleaseRequested");


        // ------------------------------------------------------------
        // ③ Build / arm the envelope before ownership transfer.
        // ------------------------------------------------------------

        bool envelopeReady =
            negativeEnvelope.ArmFromBallVisualEnergy(
                sourceEnergyJoule,
                envelopeEntryHeight,
                equalizerLaunchVelocity);

        if (!envelopeReady)
        {
            TransitionTo(
                EqualizerPhase.Synchronized,
                "EnvelopeBuildFailed");

            Debug.LogWarning(
                "[EQUALIZER] Envelope could not be armed. " +
                "Synchronization is kept.",
                this);

            return false;
        }


        // ------------------------------------------------------------
        // ④ Ownership transfer:
        //
        // BallVisual -> Unity Physics
        // ------------------------------------------------------------

        synchronized =
            false;

        lowerContactCount =
            0;

        upperContactCount =
            0;

        ballVisualEqualizer.detectCollisions =
            true;

        ballVisualEqualizer.isKinematic =
            false;

        ballVisualEqualizer.useGravity =
            true;

        ballVisualEqualizer.position =
            releasePosition;

        ballVisualEqualizer.rotation =
            releaseRotation;

        ballVisualEqualizer.linearVelocity =
            equalizerLaunchVelocity;

        ballVisualEqualizer.angularVelocity =
            releaseAngularVelocity;

        ballVisualEqualizer.collisionDetectionMode =
            CollisionDetectionMode.ContinuousDynamic;

        ballVisualEqualizer.WakeUp();


        TransitionTo(
            EqualizerPhase.FreeFlight,
            "ReleasedToPhysics");


        Debug.Log(
            $"[EQUALIZER RELEASE FRAME] " +
            $"position={releaseFrame.position:F4} " +
            $"velocity={releaseFrame.velocity:F4} " +
            $"speed={releaseFrame.speed:F4}m/s " +
            $"kineticEnergy={releaseFrame.kineticEnergy:F4}J " +
            $"sourceEnergy={releaseFrame.sourceEnergy:F4}J " +
            $"entryHeight={releaseFrame.envelopeEntryHeight:F4}m",
            this);

        Debug.Log(
            $"[EQUALIZER PHYSICS STATE] " +
            $"kinematic={ballVisualEqualizer.isKinematic} " +
            $"gravity={ballVisualEqualizer.useGravity} " +
            $"detectCollisions={ballVisualEqualizer.detectCollisions} " +
            $"collisionMode={ballVisualEqualizer.collisionDetectionMode}",
            this);


        return true;
    }


    // ================================================================
    // Observer
    // ================================================================

    private void UpdateObserver()
    {
        if (!ballVisual ||
            !ballVisualEqualizer)
        {
            return;
        }

        positionErrorToBallVisual =
            Vector3.Distance(
                ballVisualEqualizer.position,
                ballVisual.position);

        velocityErrorToBallVisual =
            Vector3.Distance(
                ballVisualEqualizer.linearVelocity,
                ballVisual.linearVelocity);

        float speed =
            ballVisualEqualizer.linearVelocity.magnitude;

        currentKineticEnergy =
            0.5f *
            EqualizerMass *
            speed *
            speed;
    }


    // ================================================================
    // Modern vector decomposition
    // ================================================================

    private ContactFrame BuildContactFrame(
        Collision collision,
        ContactPoint contact,
        bool envelopeContact)
    {
        Vector3 normal =
            contact.normal.sqrMagnitude > 0.000001f
                ? contact.normal.normalized
                : Vector3.up;


        // ------------------------------------------------------------
        // Unity's Collision.relativeVelocity is opposite in sign to the
        // Equalizer's own incoming velocity for a static environment
        // in this callback, so use the negative value as the incoming
        // Equalizer velocity.
        // ------------------------------------------------------------

        Vector3 incidentVelocity =
            -collision.relativeVelocity;


        // ------------------------------------------------------------
        // Orthogonal decomposition
        //
        //     v = v_parallel + v_normal
        //
        // signed normal component:
        //
        //     v_n = dot(v, n)
        //
        // incoming normal speed:
        //
        //     v_in = max(0, -v_n)
        //
        // tangential vector:
        //
        //     v_parallel = v - v_n n
        // ------------------------------------------------------------

        float signedNormalSpeed =
            Vector3.Dot(
                incidentVelocity,
                normal);

        float inwardNormalSpeed =
            Mathf.Max(
                0f,
                -signedNormalSpeed);

        Vector3 tangentVelocity =
            incidentVelocity -
            normal *
            signedNormalSpeed;

        float tangentSpeed =
            tangentVelocity.magnitude;

        Vector3 inwardNormalVelocity =
            -normal *
            inwardNormalSpeed;

        float speed =
            incidentVelocity.magnitude;


        // ------------------------------------------------------------
        // Incidence angle
        //
        //     theta = atan2(v_in, |v_parallel|)
        //
        // Therefore:
        //
        //     v0 cos(theta) = |v_parallel|
        //     v0 sin(theta) = v_in
        // ------------------------------------------------------------

        float incidenceAngleDeg =
            Mathf.Atan2(
                inwardNormalSpeed,
                Mathf.Max(
                    tangentSpeed,
                    0.000001f)) *
            Mathf.Rad2Deg;


        // ------------------------------------------------------------
        // Energy decomposition
        //
        //     E_total = 1/2 m |v|^2
        //     E_parallel = 1/2 m |v_parallel|^2
        //     E_normal = 1/2 m v_in^2
        // ------------------------------------------------------------

        float mass =
            EqualizerMass;

        float totalEnergy =
            0.5f *
            mass *
            speed *
            speed;

        float tangentEnergy =
            0.5f *
            mass *
            tangentSpeed *
            tangentSpeed;

        float normalEnergy =
            0.5f *
            mass *
            inwardNormalSpeed *
            inwardNormalSpeed;

        float normalEnergyRatio =
            totalEnergy > 0.000001f
                ? normalEnergy / totalEnergy
                : 0f;


        // ------------------------------------------------------------
        // Post-solver observation.
        //
        // This does not overwrite Physics.
        // It estimates how much normal speed came back out.
        // ------------------------------------------------------------

        float outwardNormalSpeedAfterSolver =
            Mathf.Max(
                0f,
                Vector3.Dot(
                    ballVisualEqualizer.linearVelocity,
                    normal));

        float estimatedRestitution =
            inwardNormalSpeed > 0.0001f
                ? outwardNormalSpeedAfterSolver /
                  inwardNormalSpeed
                : 0f;

        float normalImpulse =
            Mathf.Abs(
                Vector3.Dot(
                    collision.impulse,
                    normal));


        return new ContactFrame
        {
            valid =
                true,

            envelopeContact =
                envelopeContact,

            point =
                contact.point,

            normal =
                normal,

            incidentVelocity =
                incidentVelocity,

            tangentVelocity =
                tangentVelocity,

            inwardNormalVelocity =
                inwardNormalVelocity,

            speed =
                speed,

            tangentSpeed =
                tangentSpeed,

            inwardNormalSpeed =
                inwardNormalSpeed,

            outwardNormalSpeedAfterSolver =
                outwardNormalSpeedAfterSolver,

            incidenceAngleDeg =
                incidenceAngleDeg,

            totalKineticEnergy =
                totalEnergy,

            tangentEnergy =
                tangentEnergy,

            normalEnergy =
                normalEnergy,

            normalEnergyRatio =
                normalEnergyRatio,

            estimatedRestitution =
                estimatedRestitution,

            normalImpulse =
                normalImpulse
        };
    }


    // ================================================================
    // Hybrid state machine
    // ================================================================

    private void UpdateDynamicPhaseFromContacts()
    {
        if (synchronized)
            return;

        if (upperContactCount > 0)
        {
            if (phase !=
                EqualizerPhase.UpperContact)
            {
                TransitionTo(
                    EqualizerPhase.UpperContact,
                    "EnvelopeContactActive");
            }

            return;
        }

        if (lowerContactCount > 0)
        {
            if (phase !=
                EqualizerPhase.LowerContact)
            {
                TransitionTo(
                    EqualizerPhase.LowerContact,
                    "LowerContactActive");
            }

            return;
        }

        if (phase ==
                EqualizerPhase.LowerContact ||
            phase ==
                EqualizerPhase.UpperContact)
        {
            TransitionTo(
                EqualizerPhase.HopperFlight,
                "BetweenContacts");

            return;
        }

        if (phase ==
            EqualizerPhase.FreeFlight)
        {
            return;
        }

        if (phase ==
            EqualizerPhase.HopperFlight)
        {
            return;
        }
    }


    private void TransitionTo(
        EqualizerPhase next,
        string reason)
    {
        if (phase == next)
            return;

        EqualizerPhase previous =
            phase;

        phase =
            next;

        phaseElapsed =
            0f;

        Debug.Log(
            $"[EQUALIZER PHASE] " +
            $"{previous} -> {next} " +
            $"reason={reason}",
            this);
    }


    // ================================================================
    // Re-synchronization
    // ================================================================

    private void ReacquireForNextIncident()
    {
        if (!ballVisual ||
            !ballVisualEqualizer)
        {
            return;
        }

        float distanceBeforeReset =
            Vector3.Distance(
                ballVisualEqualizer.position,
                ballVisual.position);

        float velocityErrorBeforeReset =
            Vector3.Distance(
                ballVisualEqualizer.linearVelocity,
                ballVisual.linearVelocity);

        TransitionTo(
            EqualizerPhase.Reacquiring,
            "NextIncidentRequested");

        // 現在のHopper Physicsを停止する。
        lowerContactCount =
            0;

        upperContactCount =
            0;

        ballVisualEqualizer.useGravity =
            false;

        ballVisualEqualizer.detectCollisions =
            false;

        // Dynamicのうちに残留速度を消す。
        if (!ballVisualEqualizer.isKinematic)
        {
            ballVisualEqualizer.linearVelocity =
                Vector3.zero;

            ballVisualEqualizer.angularVelocity =
                Vector3.zero;
        }

        ballVisualEqualizer.isKinematic =
            true;

        // Reset Map:
        //
        //     x_E^+ = x_B
        //     q_E^+ = q_B
        //
        // 次のRelease初速は、この直後に新しいIncident解から
        // 1回だけDynamic Rigidbodyへ書き込まれる。
        CopyBallVisualPose();

        Physics.SyncTransforms();

        synchronized =
            true;

        UpdateObserver();

        TransitionTo(
            EqualizerPhase.Synchronized,
            "NextIncidentReacquired");

        Debug.Log(
            $"[EQUALIZER NEXT INCIDENT REACQUIRE] " +
            $"distanceBefore={distanceBeforeReset:F4}m " +
            $"velocityErrorBefore={velocityErrorBeforeReset:F4}m/s " +
            $"positionAfter={ballVisualEqualizer.position:F4} " +
            $"ballVisualPosition={ballVisual.position:F4} " +
            $"positionErrorAfter={PositionErrorToBallVisual:F6}m",
            this);
    }


    public void ResumeSynchronization()
    {
        if (!ballVisual ||
            !ballVisualEqualizer)
        {
            return;
        }

        TransitionTo(
            EqualizerPhase.Reacquiring,
            "ResumeRequested");


        // ------------------------------------------------------------
        // Reset map:
        //
        // Dynamic Hopper -> Kinematic synchronized body
        // ------------------------------------------------------------

        lowerContactCount =
            0;

        upperContactCount =
            0;

        ballVisualEqualizer.useGravity =
            false;

        ballVisualEqualizer.detectCollisions =
            false;

        ballVisualEqualizer.linearVelocity =
            Vector3.zero;

        ballVisualEqualizer.angularVelocity =
            Vector3.zero;

        ballVisualEqualizer.isKinematic =
            true;

        CopyBallVisualPose();

        synchronized =
            true;

        TransitionTo(
            EqualizerPhase.Synchronized,
            "ReacquiredBallVisual");
    }


    // Existing external calls remain valid.
    public void ResumeSynchronization1()
    {
        ResumeSynchronization();
    }


    public void ResumeSynchronization2()
    {
        ResumeSynchronization();
    }


    // ================================================================
    // Collision classification
    // ================================================================

    private bool IsEnvelopeCollision(
        Collision collision)
    {
        if (!negativeEnvelope ||
            !collision.collider)
        {
            return false;
        }

        Transform colliderTransform =
            collision.collider.transform;

        return
            colliderTransform ==
                negativeEnvelope.transform ||
            colliderTransform.IsChildOf(
                negativeEnvelope.transform);
    }


    // ================================================================
    // Collision observer
    // ================================================================

    private void OnCollisionEnter(
        Collision collision)
    {
        if (synchronized ||
            !ballVisualEqualizer ||
            collision.contactCount <= 0)
        {
            return;
        }

        bool envelopeContact =
            IsEnvelopeCollision(
                collision);

        if (envelopeContact)
        {
            upperContactCount++;
        }
        else
        {
            lowerContactCount++;
        }


        ContactPoint contact =
            collision.GetContact(0);

        lastContactFrame =
            BuildContactFrame(
                collision,
                contact,
                envelopeContact);


        TransitionTo(
            envelopeContact
                ? EqualizerPhase.UpperContact
                : EqualizerPhase.LowerContact,
            envelopeContact
                ? "EnvelopeCollisionEnter"
                : "LowerCollisionEnter");


        Debug.Log(
            $"[EQUALIZER CONTACT FRAME] " +
            $"kind={(envelopeContact ? "UpperEnvelope" : "LowerBoundary")} " +
            $"other={collision.collider.name} " +
            $"position={ballVisualEqualizer.position:F4} " +
            $"point={lastContactFrame.point:F4} " +
            $"normal={lastContactFrame.normal:F4} " +
            $"incidentVelocity={lastContactFrame.incidentVelocity:F4} " +
            $"v0={lastContactFrame.speed:F4}m/s " +
            $"v0cos={lastContactFrame.tangentSpeed:F4}m/s " +
            $"v0sin={lastContactFrame.inwardNormalSpeed:F4}m/s " +
            $"angle={lastContactFrame.incidenceAngleDeg:F3}deg " +
            $"Et={lastContactFrame.tangentEnergy:F4}J " +
            $"En={lastContactFrame.normalEnergy:F4}J " +
            $"EnRatio={lastContactFrame.normalEnergyRatio:F4} " +
            $"outNormal={lastContactFrame.outwardNormalSpeedAfterSolver:F4}m/s " +
            $"eEstimate={lastContactFrame.estimatedRestitution:F4} " +
            $"normalImpulse={lastContactFrame.normalImpulse:F4}",
            this);
    }


    private void OnCollisionStay(
        Collision collision)
    {
        if (synchronized ||
            !ballVisualEqualizer)
        {
            return;
        }

        Debug.Log(
            $"[EQUALIZER COLLISION STAY] " +
            $"other={collision.collider.name} " +
            $"phase={phase} " +
            $"position={ballVisualEqualizer.position:F4} " +
            $"velocity={ballVisualEqualizer.linearVelocity:F4}",
            this);
    }


    private void OnCollisionExit(
        Collision collision)
    {
        if (synchronized)
            return;

        bool envelopeContact =
            IsEnvelopeCollision(
                collision);

        if (envelopeContact)
        {
            upperContactCount =
                Mathf.Max(
                    0,
                    upperContactCount - 1);
        }
        else
        {
            lowerContactCount =
                Mathf.Max(
                    0,
                    lowerContactCount - 1);
        }

        if (upperContactCount == 0 &&
            lowerContactCount == 0)
        {
            TransitionTo(
                EqualizerPhase.HopperFlight,
                "CollisionExit");
        }
    }


    // ================================================================
    // Physics material diagnostics
    // ================================================================

    private void LogPhysicsMaterialState(
        string phaseName)
    {
        Debug.Log(
            $"[EQUALIZER PHYSICS MATERIAL] " +
            $"phase={phaseName} " +
            $"{GetPhysicsMaterialState(ballVisualEqualizerCollider)}",
            this);
    }


    private string GetPhysicsMaterialState(
        Collider collider)
    {
        if (!collider)
            return "Collider=NULL";

        PhysicsMaterial material =
            collider.sharedMaterial;

        if (!material)
        {
            return
                $"Collider={collider.name} " +
                $"Material=None";
        }

        return
            $"Collider={collider.name} " +
            $"Material={material.name} " +
            $"StaticFriction={material.staticFriction:F3} " +
            $"DynamicFriction={material.dynamicFriction:F3} " +
            $"Bounciness={material.bounciness:F3} " +
            $"FrictionCombine={material.frictionCombine} " +
            $"BounceCombine={material.bounceCombine}";
    }
}
