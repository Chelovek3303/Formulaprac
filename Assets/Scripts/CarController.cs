using UnityEngine;
using UnityEngine.InputSystem;

[RequireComponent(typeof(Rigidbody))]
public class CarController : MonoBehaviour
{
    #region Inspector: Base physics

    [Header("Physics")]
    [SerializeField] private float _gravity = 9.81f;

    [Header("Wheel attachment points")]
    [SerializeField] private Transform _frontLeftWheel;
    [SerializeField] private Transform _frontRightWheel;
    [SerializeField] private Transform _rearLeftWheel;
    [SerializeField] private Transform _rearRightWheel;

    [Header("Weight distribution")]
    [Range(0f, 1f)]
    [SerializeField] private float _frontAxleShare = 0.5f;

    [Header("Steering")]
    [SerializeField] private float _maxSteerAngle = 20f;

    #endregion

    #region Inspector: Input

    [Header("Input (New Input System)")]
    [SerializeField] private InputActionReference _moveActionRef;
    [SerializeField] private InputActionReference _handbrakeActionRef;

    #endregion

    #region Inspector: Engine

    [Header("Engine RPM settings")]
    [SerializeField] private float _idleRpm = 1500f;
    [SerializeField] private float _maxRpm = 12000f;
    [SerializeField] private float _revLimiterRpm = 11500f;

    [Header("Engine torque curve")]
    [Tooltip("X = rpm, Y = максимальный момент при полном газе (Н*м).")]
    [SerializeField] private AnimationCurve _torqueCurve;

    [Header("Engine inertia & response")]
    [SerializeField] private float _flywheelInertia = 0.25f;
    [SerializeField] private float _throttleResponse = 6f;

    [Header("Engine losses & load")]
    [SerializeField] private float _engineFrictionCoeff = 0.03f;
    [SerializeField] private float _loadTorqueCoeff = 10f;

    [Header("Drivetrain")]
    [SerializeField] private float _gearRatio = 10f;
    [SerializeField] private float _drivetrainEfficiency = 0.9f;
    [SerializeField] private float _wheelRadius = 0.35f;

    #endregion

    #region Inspector: Tyres & brakes

    [Header("Rolling resistance")]
    [SerializeField] private float _rollingResistance = 0.7f;

    [Header("Tyre friction")]
    [SerializeField] private float _frictionCoefficient = 1.8f;
    [SerializeField] private float _lateralStiffness = 160f;

    [Header("Handbrake tuning")]
    [SerializeField] private float _handbrakeRollingMul = 6f;
    [SerializeField] private float _handbrakeRearStiffnessMul = 0.05f;

    #endregion

    #region Inspector: Aerodynamics

    [Header("Aerodynamics - Drag")]
    [SerializeField] private float _airDensity = 1.225f;
    [SerializeField] private float _dragCoefficient = 0.9f;
    [SerializeField] private float _frontalArea = 1.5f;

    [Header("Aerodynamics - Wing")]
    [SerializeField] private Transform _wingPoint;
    [SerializeField] private float _wingArea = 1.2f;
    [SerializeField] private float _wingAngleDeg = 18f;
    [SerializeField] private float _liftCoefficientSlope = 0.08f;

    [Header("Ground Effect")]
    [SerializeField] private Transform _geCenterPoint;
    [SerializeField] private float _groundEffectK = 8000f;
    [SerializeField] private float _groundEffectMaxForce = 15000f;
    [SerializeField] private float _groundEffectMinHeight = 0.05f;
    [SerializeField] private float _groundEffectMaxHeight = 0.6f;

    #endregion

    #region Runtime state

    private Rigidbody _rb;

    // steering visuals
    private Quaternion _frontLeftInitialLocalRot;
    private Quaternion _frontRightInitialLocalRot;

    // input
    private float _throttleInput;
    private float _steerInput;
    private bool _handbrakePressed;

    // static wheel loads
    private float _frontLeftNormalForce;
    private float _frontRightNormalForce;
    private float _rearLeftNormalForce;
    private float _rearRightNormalForce;

    // debug sums
    private float _sumRearFx;
    private float _sumFrontFy;

    // per-wheel lateral velocities
    private float _frontLeftVLat;
    private float _frontRightVLat;
    private float _rearLeftVLat;
    private float _rearRightVLat;

    // engine public state
    public float CurrentRpm { get; private set; }
    public float CurrentTorque { get; private set; }
    public float SmoothedThrottle { get; private set; }
    public float RevLimiterFactor { get; private set; } = 1f;

    // engine internals
    private float _invInertiaFactor;

    // aero debug state
    private float _dragForceMag;
    private float _downforceMag;
    private float _groundEffectForceMag;

    #endregion

    #region Unity events

    private void Awake()
    {
        CacheComponents();
        InitializeEngineState();
    }

    private void Start()
    {
        CacheInitialWheelRotations();
        ComputeStaticWheelLoads();
    }

    private void OnEnable()
    {
        EnableInputActions();
    }

    private void OnDisable()
    {
        DisableInputActions();
    }

    private void Update()
    {
        ReadInput();
        UpdateSteeringVisuals();
    }

    private void FixedUpdate()
    {
        ResetPerStepDebug();
        SimulateAllWheels();
        ApplyAerodynamics();
    }

    private void OnGUI()
    {
        DrawDebugOverlay();
    }

    #endregion

    #region Initialization

    private void CacheComponents()
    {
        _rb = GetComponent<Rigidbody>();
        if (_rb == null)
            Debug.LogError("CarController: Rigidbody not found!");
    }

    private void InitializeEngineState()
    {
        CurrentRpm = _idleRpm;
        _invInertiaFactor = 60f / (2f * Mathf.PI * Mathf.Max(_flywheelInertia, 0.0001f));
    }

    private void CacheInitialWheelRotations()
    {
        if (_frontLeftWheel != null)
            _frontLeftInitialLocalRot = _frontLeftWheel.localRotation;
        if (_frontRightWheel != null)
            _frontRightInitialLocalRot = _frontRightWheel.localRotation;
    }

    private void ComputeStaticWheelLoads()
    {
        if (_rb == null) return;

        float mass = _rb.mass;
        float totalWeight = mass * _gravity;

        float frontWeight = totalWeight * _frontAxleShare;
        float rearWeight = totalWeight * (1f - _frontAxleShare);

        _frontLeftNormalForce = frontWeight * 0.5f;
        _frontRightNormalForce = frontWeight * 0.5f;
        _rearLeftNormalForce = rearWeight * 0.5f;
        _rearRightNormalForce = rearWeight * 0.5f;
    }

    #endregion

    #region Input

    private void EnableInputActions()
    {
        if (_moveActionRef != null && _moveActionRef.action != null)
            _moveActionRef.action.Enable();
        if (_handbrakeActionRef != null && _handbrakeActionRef.action != null)
            _handbrakeActionRef.action.Enable();
    }

    private void DisableInputActions()
    {
        if (_moveActionRef != null && _moveActionRef.action != null)
            _moveActionRef.action.Disable();
        if (_handbrakeActionRef != null && _handbrakeActionRef.action != null)
            _handbrakeActionRef.action.Disable();
    }

    private void ReadInput()
    {
        if (_moveActionRef == null || _moveActionRef.action == null)
        {
            _throttleInput = 0f;
            _steerInput = 0f;
            _handbrakePressed = false;
            return;
        }

        Vector2 move = _moveActionRef.action.ReadValue<Vector2>();
        _steerInput = Mathf.Clamp(move.x, -1f, 1f);
        _throttleInput = Mathf.Clamp(move.y, -1f, 1f);

        if (_handbrakeActionRef != null && _handbrakeActionRef.action != null)
            _handbrakePressed = _handbrakeActionRef.action.IsPressed();
        else
            _handbrakePressed = false;
    }

    #endregion

    #region Steering

    private void UpdateSteeringVisuals()
    {
        float steerAngle = _maxSteerAngle * _steerInput;
        Quaternion steerRotation = Quaternion.Euler(0f, steerAngle, 0f);

        if (_frontLeftWheel != null)
            _frontLeftWheel.localRotation = _frontLeftInitialLocalRot * steerRotation;
        if (_frontRightWheel != null)
            _frontRightWheel.localRotation = _frontRightInitialLocalRot * steerRotation;
    }

    #endregion

    #region Engine simulation

    private float SimulateEngine(float throttleInput, float forwardSpeed, float deltaTime)
    {
        // сглаживание газа
        float targetThrottle = Mathf.Clamp01(throttleInput);
        SmoothedThrottle = Mathf.MoveTowards(
            SmoothedThrottle,
            targetThrottle,
            _throttleResponse * deltaTime
        );

        // срез по отсечке
        UpdateRevLimiterFactor();

        // крутящий момент по кривой и газу
        float maxTorqueAtRpm = _torqueCurve.Evaluate(CurrentRpm);
        float effectiveThrottle = SmoothedThrottle * RevLimiterFactor;
        float driveTorque = maxTorqueAtRpm * effectiveThrottle;

        // потери и нагрузка
        float frictionTorque = _engineFrictionCoeff * CurrentRpm;
        float loadTorque = _loadTorqueCoeff * Mathf.Abs(forwardSpeed);

        float netTorque = driveTorque - frictionTorque - loadTorque;
        float rpmDot = netTorque * _invInertiaFactor;

        // интеграция RPM
        CurrentRpm += rpmDot * deltaTime;
        if (CurrentRpm < _idleRpm) CurrentRpm = _idleRpm;
        if (CurrentRpm > _maxRpm) CurrentRpm = _maxRpm;

        CurrentTorque = driveTorque;
        return CurrentTorque;
    }

    private void UpdateRevLimiterFactor()
    {
        if (CurrentRpm <= _revLimiterRpm)
        {
            RevLimiterFactor = 1f;
            return;
        }

        if (CurrentRpm >= _maxRpm)
        {
            RevLimiterFactor = 0f;
            return;
        }

        float t = (CurrentRpm - _revLimiterRpm) / (_maxRpm - _revLimiterRpm);
        RevLimiterFactor = 1f - t;
    }

    #endregion

    #region Wheel simulation

    private void ResetPerStepDebug()
    {
        _sumRearFx = 0f;
        _sumFrontFy = 0f;
    }

    private void SimulateAllWheels()
    {
        ApplyWheelForces(_frontLeftWheel, _frontLeftNormalForce, isDriven: false, isRear: false);
        ApplyWheelForces(_frontRightWheel, _frontRightNormalForce, isDriven: false, isRear: false);
        ApplyWheelForces(_rearLeftWheel, _rearLeftNormalForce, isDriven: true, isRear: true);
        ApplyWheelForces(_rearRightWheel, _rearRightNormalForce, isDriven: true, isRear: true);
    }

    private void ApplyWheelForces(Transform wheel, float normalForce, bool isDriven, bool isRear)
    {
        if (wheel == null || _rb == null) return;

        Vector3 wheelPos = wheel.position;
        Vector3 wheelForward = -wheel.forward;
        Vector3 wheelRight = wheel.right;

        Vector3 v = _rb.GetPointVelocity(wheelPos);
        float vLong = Vector3.Dot(v, wheelForward);
        float vLat = Vector3.Dot(v, wheelRight);

        float Fx = 0f;
        float Fy = 0f;

        CacheLateralVelocityForDebug(wheel, vLat);

        if (isDriven)
        {
            Fx += ComputeDriveForce();
        }

        Fx += ComputeRollingResistance(vLong, isRear);
        Fy += ComputeLateralTyreForce(vLat, isRear);

        ClampForFrictionLimit(normalForce, ref Fx, ref Fy);
        AccumulateWheelForcesForDebug(isRear, Fx, Fy);

        Vector3 force = wheelForward * Fx + wheelRight * Fy;
        _rb.AddForceAtPosition(force, wheelPos, ForceMode.Force);
    }

    private void CacheLateralVelocityForDebug(Transform wheel, float vLat)
    {
        if (wheel == _frontLeftWheel) _frontLeftVLat = vLat;
        if (wheel == _frontRightWheel) _frontRightVLat = vLat;
        if (wheel == _rearLeftWheel) _rearLeftVLat = vLat;
        if (wheel == _rearRightWheel) _rearRightVLat = vLat;
    }

    private float ComputeDriveForce()
    {
        Vector3 bodyForward = -transform.forward;
        float speedAlongForward = Vector3.Dot(_rb.linearVelocity, bodyForward);

        float engineTorque = SimulateEngine(
            _throttleInput,
            speedAlongForward,
            Time.fixedDeltaTime
        );

        float totalWheelTorque = engineTorque * _gearRatio * _drivetrainEfficiency;
        float wheelTorque = totalWheelTorque * 0.5f; // два задних колеса

        return wheelTorque / _wheelRadius;
    }

    private float ComputeRollingResistance(float vLong, bool isRear)
    {
        float rolling = _rollingResistance;
        if (_handbrakePressed && isRear)
            rolling *= _handbrakeRollingMul;

        return -rolling * vLong;
    }

    private float ComputeLateralTyreForce(float vLat, bool isRear)
    {
        float latStiff = _lateralStiffness;
        if (_handbrakePressed && isRear)
            latStiff *= _handbrakeRearStiffnessMul;

        return -latStiff * vLat;
    }

    private void ClampForFrictionLimit(float normalForce, ref float Fx, ref float Fy)
    {
        float frictionLimit = _frictionCoefficient * normalForce;
        float forceLength = Mathf.Sqrt(Fx * Fx + Fy * Fy);

        if (forceLength <= frictionLimit || forceLength <= 1e-6f)
            return;

        float scale = frictionLimit / forceLength;
        Fx *= scale;
        Fy *= scale;
    }

    private void AccumulateWheelForcesForDebug(bool isRear, float Fx, float Fy)
    {
        if (isRear) _sumRearFx += Fx;
        else _sumFrontFy += Fy;
    }

    #endregion

    #region Aerodynamics

    private void ApplyAerodynamics()
    {
        Vector3 v = _rb.linearVelocity;
        float speed = v.magnitude;

        if (speed < 0.1f)
        {
            _dragForceMag = 0f;
            _downforceMag = 0f;
            _groundEffectForceMag = 0f;
            return;
        }

        ApplyDrag(v, speed);
        ApplyWingDownforce(speed);
        ApplyGroundEffect();
    }

    private void ApplyDrag(Vector3 velocity, float speed)
    {
        Vector3 vDir = velocity.normalized;
        float drag = 0.5f * _airDensity * _dragCoefficient * _frontalArea * speed * speed;
        Vector3 dragForce = -vDir * drag;

        _rb.AddForce(dragForce, ForceMode.Force);
        _dragForceMag = drag;
    }

    private void ApplyWingDownforce(float speed)
    {
        if (_wingPoint == null)
        {
            _downforceMag = 0f;
            return;
        }

        float angleRad = _wingAngleDeg * Mathf.Deg2Rad;
        float cl = _liftCoefficientSlope * angleRad;
        float down = 0.5f * _airDensity * cl * _wingArea * speed * speed;

        Vector3 df = -transform.up * down;
        _rb.AddForceAtPosition(df, _wingPoint.position, ForceMode.Force);

        _downforceMag = down;
    }

    private void ApplyGroundEffect()
    {
        if (_geCenterPoint == null)
        {
            _groundEffectForceMag = 0f;
            return;
        }

        if (Physics.Raycast(_geCenterPoint.position, -transform.up, out RaycastHit hit, 5f))
        {
            float h = Mathf.Clamp(hit.distance, _groundEffectMinHeight, _groundEffectMaxHeight);
            float ge = _groundEffectK / h;
            ge = Mathf.Clamp(ge, 0f, _groundEffectMaxForce);

            Vector3 geForce = -transform.up * ge;
            _rb.AddForceAtPosition(geForce, _geCenterPoint.position, ForceMode.Force);

            _groundEffectForceMag = ge;
        }
        else
        {
            _groundEffectForceMag = 0f;
        }
    }

    #endregion

    #region Debug GUI

    private void DrawDebugOverlay()
    {
        if (_rb == null) return;

        float speedMS = _rb.linearVelocity.magnitude;
        float speedKmh = speedMS * 3.6f;

        CarSuspension susp = GetComponent<CarSuspension>();

        GUI.color = Color.white;
        GUILayout.BeginArea(new Rect(10, 10, 380, 360), GUI.skin.label);

        GUILayout.Label($"Speed: {speedMS:F1} m/s ({speedKmh:F1} km/h)");
        GUILayout.Label($"RPM: {CurrentRpm:F0}");
        GUILayout.Label($"Drag: {_dragForceMag:F1} N");
        GUILayout.Label($"Downforce (wing): {_downforceMag:F1} N");
        GUILayout.Label($"Ground effect: {_groundEffectForceMag:F1} N");

        if (susp != null)
        {
            GUILayout.Label($"FL Susp: spring {susp.FlSpringForce:F0}  damp {susp.FlDamperForce:F0}  tot {susp.FlTotalForce:F0}");
            GUILayout.Label($"FR Susp: spring {susp.FrSpringForce:F0}  damp {susp.FrDamperForce:F0}  tot {susp.FrTotalForce:F0}");
            GUILayout.Label($"RL Susp: spring {susp.RlSpringForce:F0}  damp {susp.RlDamperForce:F0}  tot {susp.RlTotalForce:F0}");
            GUILayout.Label($"RR Susp: spring {susp.RrSpringForce:F0}  damp {susp.RrDamperForce:F0}  tot {susp.RrTotalForce:F0}");

            GUILayout.Label($"FL hit: {susp.FlHitDistance:F2}  comp: {susp.FlCompression:F3}");
            GUILayout.Label($"FR hit: {susp.FrHitDistance:F2}  comp: {susp.FrCompression:F3}");
            GUILayout.Label($"RL hit: {susp.RlHitDistance:F2}  comp: {susp.RlCompression:F3}");
            GUILayout.Label($"RR hit: {susp.RrHitDistance:F2}  comp: {susp.RrCompression:F3}");

            GUILayout.Label($"CoM height: {susp.CenterOfMassHeight:F2} m");
        }

        GUILayout.EndArea();
    }

    #endregion
}
