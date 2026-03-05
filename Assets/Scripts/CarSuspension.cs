using UnityEngine;


[RequireComponent(typeof(Rigidbody))]
public class CarSuspension : MonoBehaviour
{
    [Header("Suspension Points")]
    [SerializeField] private Transform fl;
    [SerializeField] private Transform fr;
    [SerializeField] private Transform rl;
    [SerializeField] private Transform rr;

    [Header("Suspension Settings")]
    [SerializeField] private float restLength = 0.3f;
    [SerializeField] private float springTravel = 0.15f;
    [SerializeField] private float springStiffness = 35000f;
    [SerializeField] private float damperStiffness = 6000f;
    [SerializeField] private float wheelRadius = 0.35f;

    [Header("Anti-Roll Bar")]
    [SerializeField] private float frontAntiRollStiffness = 15000f;
    [SerializeField] private float rearAntiRollStiffness = 12000f;

    private Rigidbody _rb;

    private float _lastFLCompression;
    private float _lastFRCompression;
    private float _lastRLCompression;
    private float _lastRRCompression;

    private float _flSpringForce;
    private float _flDamperForce;
    private float _flTotalForce;

    private float _frSpringForce;
    private float _frDamperForce;
    private float _frTotalForce;

    private float _rlSpringForce;
    private float _rlDamperForce;
    private float _rlTotalForce;

    private float _rrSpringForce;
    private float _rrDamperForce;
    private float _rrTotalForce;

    private float _flHitDistance;
    private float _frHitDistance;
    private float _rlHitDistance;
    private float _rrHitDistance;

    private float _flCompression;
    private float _frCompression;
    private float _rlCompression;
    private float _rrCompression;

    public float FlSpringForce => _flSpringForce;
    public float FlDamperForce => _flDamperForce;
    public float FlTotalForce => _flTotalForce;

    public float FrSpringForce => _frSpringForce;
    public float FrDamperForce => _frDamperForce;
    public float FrTotalForce => _frTotalForce;

    public float RlSpringForce => _rlSpringForce;
    public float RlDamperForce => _rlDamperForce;
    public float RlTotalForce => _rlTotalForce;

    public float RrSpringForce => _rrSpringForce;
    public float RrDamperForce => _rrDamperForce;
    public float RrTotalForce => _rrTotalForce;

    public float FlHitDistance => _flHitDistance;
    public float FrHitDistance => _frHitDistance;
    public float RlHitDistance => _rlHitDistance;
    public float RrHitDistance => _rrHitDistance;

    public float FlCompression => _flCompression;
    public float FrCompression => _frCompression;
    public float RlCompression => _rlCompression;
    public float RrCompression => _rrCompression;

    public float CenterOfMassHeight => _rb != null ? _rb.worldCenterOfMass.y : 0f;

    private void Awake()
    {
        _rb = GetComponent<Rigidbody>();
    }

    private void FixedUpdate()
    {
        if (_rb == null)
            return;

        SimulateWheel(
            fl,
            ref _lastFLCompression,
            ref _flSpringForce, ref _flDamperForce, ref _flTotalForce,
            ref _flHitDistance, ref _flCompression
        );

        SimulateWheel(
            fr,
            ref _lastFRCompression,
            ref _frSpringForce, ref _frDamperForce, ref _frTotalForce,
            ref _frHitDistance, ref _frCompression
        );

        SimulateWheel(
            rl,
            ref _lastRLCompression,
            ref _rlSpringForce, ref _rlDamperForce, ref _rlTotalForce,
            ref _rlHitDistance, ref _rlCompression
        );

        SimulateWheel(
            rr,
            ref _lastRRCompression,
            ref _rrSpringForce, ref _rrDamperForce, ref _rrTotalForce,
            ref _rrHitDistance, ref _rrCompression
        );

        ApplyAntiRollBars();
    }

    private void SimulateWheel(
        Transform pivot,
        ref float lastCompression,
        ref float springForceOut,
        ref float damperForceOut,
        ref float totalForceOut,
        ref float hitDistanceOut,
        ref float compressionOut
    )
    {
        springForceOut = 0f;
        damperForceOut = 0f;
        totalForceOut = 0f;
        hitDistanceOut = restLength + springTravel + wheelRadius;
        compressionOut = 0f;

        if (pivot == null || _rb == null)
            return;

        Vector3 origin = pivot.position;
        Vector3 direction = -pivot.up;
        float maxDist = restLength + springTravel + wheelRadius;

        if (Physics.Raycast(origin, direction, out RaycastHit hit, maxDist))
        {
            hitDistanceOut = hit.distance;

            float currentLength = hit.distance - wheelRadius;
            currentLength = Mathf.Clamp(
                currentLength,
                restLength - springTravel,
                restLength + springTravel
            );

            float compression = restLength - currentLength;
            compressionOut = compression;

            float springForce = compression * springStiffness;
            float compressionVelocity = (compression - lastCompression) / Time.fixedDeltaTime;
            float damperForce = compressionVelocity * damperStiffness;
            lastCompression = compression;

            float totalForce = springForce + damperForce;

            springForceOut = springForce;
            damperForceOut = damperForce;
            totalForceOut = totalForce;

            Vector3 force = pivot.up * totalForce;
            _rb.AddForceAtPosition(force, pivot.position, ForceMode.Force);
        }
        else
        {
            lastCompression = 0f;
        }
    }

    private void ApplyAntiRollBars()
    {
        if (_rb == null)
            return;

        float frontDiff = _lastFLCompression - _lastFRCompression;
        float frontForce = frontDiff * frontAntiRollStiffness;

        if (fl != null && _lastFLCompression > 0f)
            _rb.AddForceAtPosition(-transform.up * frontForce, fl.position, ForceMode.Force);

        if (fr != null && _lastFRCompression > 0f)
            _rb.AddForceAtPosition(transform.up * frontForce, fr.position, ForceMode.Force);

        float rearDiff = _lastRLCompression - _lastRRCompression;
        float rearForce = rearDiff * rearAntiRollStiffness;

        if (rl != null && _lastRLCompression > 0f)
            _rb.AddForceAtPosition(-transform.up * rearForce, rl.position, ForceMode.Force);

        if (rr != null && _lastRRCompression > 0f)
            _rb.AddForceAtPosition(transform.up * rearForce, rr.position, ForceMode.Force);
    }
}
