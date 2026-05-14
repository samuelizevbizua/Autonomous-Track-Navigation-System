using System;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using System.Threading.Tasks;


public class RobotController : MonoBehaviour
{
    // wheel colliders
    [SerializeField] private WheelCollider WheelColliderFrontLeft;
    [SerializeField] private WheelCollider WheelColliderFrontRight;
    [SerializeField] private WheelCollider WheelColliderBackLeft;
    [SerializeField] private WheelCollider WheelColliderBackRight;
    // transforms for the wheels
    [SerializeField] private Transform TransformWheelFrontLeft;
    [SerializeField] private Transform TransformWheelFrontRight;
    [SerializeField] private Transform TransformWheelBackLeft;
    [SerializeField] private Transform TransformWheelBackRight;

    // transforms for the sensors
    [SerializeField] private Transform RaycastSensorFront;
    [SerializeField] private Transform RaycastSensorLeft;
    [SerializeField] private Transform RaycastSensorRight;
    [SerializeField] private Transform EulerAnglesSensor;

    private Rigidbody rb;
    private float motorForce;
    private float brakeTorque;
    private float steerDirection;
    private float detectDistance;
    private float sideDetectDistance;
    private float nearEdgeThreshold;
    private float steerAngle;
    private float velocity;
    private float idealSpeed;
    private float kp;
    private float ki;
    private float kd;
    private float rollingResistanceCoeff;
    private float maxMotorTorque;
    private float maxBrakeTorque;
    private float maxDeltaTorque;
    private float minClimbTorque;
    private float speedIntegral;
    private float prevVelocity;
    private float steerVel;
    private float steerSmoothTime;
    private float maxSteerRate;
    private float avgWheelRadius;

    private void UpdateWheelPos(WheelCollider wheelCollider, Transform trans)
    {
        Vector3 pos;
        Quaternion rot;
        wheelCollider.GetWorldPose(out pos, out rot);
        trans.rotation = rot;
        trans.position = pos;
    }

    private float ComputeBias(float right, float left, float referenceWidth)
    {
        // Bias towards which side has more space (edges or obstacles)
        // Sign: +ve = more space on right (steer right), -ve = more space on left (steer left), 0 = balanced
        // Magnitude: strength of imbalance (0 = centered, closer to ±1 = strong imbalance)
        return Mathf.Clamp((right - left) / referenceWidth, -1f, 1f);
    }

    private float GetCasts(Transform sensor, float distance, string ObjectTag)
    {
        float closestDistance = distance;

        Vector3[] localDirections = new Vector3[40]
        {
            Vector3.forward,
            new Vector3(-0.015f, -0.015f, 1f),
            new Vector3(-0.015f, 0f, 1f),
            new Vector3(-0.015f, 0.015f, 1f),
            new Vector3(0f, -0.015f, 1f),
            new Vector3(0f, 0.015f, 1f),
            new Vector3(0.015f, -0.015f, 1f),
            new Vector3(0.015f, 0f, 1f),
            new Vector3(0.015f, 0.015f, 1f),
            new Vector3(-0.03f, -0.015f, 1f),
            new Vector3(-0.03f, 0f, 1f),
            new Vector3(-0.03f, 0.015f, 1f),
            new Vector3(0.03f, -0.015f, 1f),
            new Vector3(0.03f, 0f, 1f),
            new Vector3(0.03f, 0.015f, 1f),
            new Vector3(-0.015f, -0.03f, 1f),
            new Vector3(0f, -0.03f, 1f),
            new Vector3(0.015f, -0.03f, 1f),
            new Vector3(-0.015f, 0.03f, 1f),
            new Vector3(0.015f, 0.03f, 1f),
            new Vector3(-0.035f, -0.035f, 1f),
            new Vector3(-0.035f, 0f, 1f),
            new Vector3(-0.035f, 0.035f, 1f),
            new Vector3(0f, -0.035f, 1f),
            new Vector3(0f, 0.035f, 1f),
            new Vector3(0.035f, -0.035f, 1f),
            new Vector3(0.035f, 0f, 1f),
            new Vector3(0.035f, 0.035f, 1f),
            new Vector3(-0.045f, -0.045f, 1f),
            new Vector3(-0.045f, 0f, 1f),
            new Vector3(-0.045f, 0.045f, 1f),
            new Vector3(0f, -0.045f, 1f),
            new Vector3(0f, 0.045f, 1f),
            new Vector3(0.045f, -0.045f, 1f),
            new Vector3(0.045f, 0f, 1f),
            new Vector3(0.045f, 0.045f, 1f),
            new Vector3(-0.02f, -0.02f, 1f),
            new Vector3(-0.02f, 0.02f, 1f),
            new Vector3(0.02f, -0.02f, 1f),
            new Vector3(0.02f, 0.02f, 1f)
        };

        foreach (Vector3 localDir in localDirections)
        {
            Vector3 worldDir = sensor.TransformDirection(localDir.normalized);

            if (Physics.Raycast(sensor.position, worldDir, out RaycastHit hit, distance))
            {
                if (hit.collider.name.Contains(ObjectTag))
                    closestDistance = Mathf.Min(closestDistance, hit.distance);
            }

            Debug.DrawRay(sensor.position, worldDir * closestDistance, Color.red);
        }

        return closestDistance;
    }

    private void HandleWheels()
    {
        float clampedMotor = Mathf.Max(0f, motorForce);

        WheelColliderFrontLeft.motorTorque = clampedMotor;
        WheelColliderFrontRight.motorTorque = clampedMotor;
        WheelColliderBackLeft.motorTorque = clampedMotor;
        WheelColliderBackRight.motorTorque = clampedMotor;

        WheelColliderFrontLeft.brakeTorque = brakeTorque;
        WheelColliderFrontRight.brakeTorque = brakeTorque;
        WheelColliderBackLeft.brakeTorque = brakeTorque;
        WheelColliderBackRight.brakeTorque = brakeTorque;

        UpdateWheelPos(WheelColliderFrontLeft, TransformWheelFrontLeft);
        UpdateWheelPos(WheelColliderFrontRight, TransformWheelFrontRight);
        UpdateWheelPos(WheelColliderBackLeft, TransformWheelBackLeft);
        UpdateWheelPos(WheelColliderBackRight, TransformWheelBackRight);
    }

    private void HandleSteering()
    {
        float steerTo = steerAngle * steerDirection;
        WheelColliderFrontLeft.steerAngle = steerTo;
        WheelColliderFrontRight.steerAngle = steerTo;
    }

    private void AdjustSpeed()
    {
        // Measure current speed
        velocity = rb.linearVelocity.magnitude;

        // Get vehicle pitch angle (normalized to -180 to 180)
        float pitchDeg = EulerAnglesSensor.eulerAngles.x;
        if (pitchDeg > 180f) pitchDeg -= 360f;

        // Set target speed based on terrain
        if (pitchDeg <= -4f) idealSpeed = 3.0f;      // Slower uphill
        else if (pitchDeg >= 2f) idealSpeed = 2.0f;  // Faster downhill
        else idealSpeed = 2.5f;                       // Medium on flat

        // PID control
        float error = idealSpeed - velocity;
        speedIntegral = Mathf.Clamp(speedIntegral + error * Time.fixedDeltaTime, -2f, 2f);
        float derivative = (velocity - prevVelocity) / Time.fixedDeltaTime;

        // Physics compensation for slopes
        float pitchRad = pitchDeg * Mathf.Deg2Rad;
        float gravityForce = rb.mass * 9.81f * Mathf.Sin(pitchRad) * avgWheelRadius / 4f;
        float rollingForce = rollingResistanceCoeff * rb.mass * 9.81f * avgWheelRadius / 4f;

        float slopeTorque = 0f;
        if (error >= 0f)  // Too slow: assist uphill
            slopeTorque = Mathf.Max(-gravityForce + rollingForce, 0f);
        else  // Too fast: brake downhill
            slopeTorque = -Mathf.Max(gravityForce - rollingForce, 0f);

        // Combine PID + slope compensation
        float desiredTorque = kp * error + ki * speedIntegral - kd * derivative + slopeTorque;

        // Apply to motor or brake
        float targetMotor = desiredTorque > 0f ? Mathf.Min(desiredTorque, maxMotorTorque) : 0f;
        float targetBrake = desiredTorque < 0f ? Mathf.Min(-desiredTorque, maxBrakeTorque) : 0f;

        // Smooth torque changes (rate limiting)
        float motorDelta = Mathf.Clamp(targetMotor - motorForce, -maxDeltaTorque, maxDeltaTorque);
        float brakeDelta = Mathf.Clamp(targetBrake - brakeTorque, -maxDeltaTorque * 2f, maxDeltaTorque * 2f);
        motorForce = Mathf.Clamp(motorForce + motorDelta, 0f, maxMotorTorque);
        brakeTorque = Mathf.Clamp(brakeTorque + brakeDelta, 0f, maxBrakeTorque);

        // Extra torque boost when stuck on steep uphill
        if (pitchDeg <= -4f && velocity < 0.2f)
            motorForce = Mathf.Max(motorForce, minClimbTorque);

        prevVelocity = velocity;
    }

    private void HandleTrack()
    {
        RaycastHit frontHit;
        float leftSpace = GetCasts(RaycastSensorLeft, sideDetectDistance, "ED");
        float rightSpace = GetCasts(RaycastSensorRight, sideDetectDistance, "ED");

        float steerTarget = 0f;
        float minEdgeDistance = Mathf.Min(leftSpace, rightSpace);

        Debug.DrawRay(RaycastSensorFront.position, RaycastSensorFront.forward * detectDistance, Color.green);
        bool obstacleAhead = Physics.Raycast(RaycastSensorFront.position, RaycastSensorFront.forward, out frontHit, detectDistance)
            && frontHit.collider.name.Contains("Cube");

        if (obstacleAhead)
        {
            float obstacleBias = ComputeBias(rightSpace, leftSpace, leftSpace + rightSpace);
            float proximity = 1f - Mathf.Clamp01(frontHit.distance / detectDistance);
            float avoidanceStrength = Mathf.Lerp(0.5f, 1.5f, proximity);
            steerTarget = obstacleBias * avoidanceStrength;
        }
        else if (minEdgeDistance < nearEdgeThreshold)
        {
            float centeringBias = ComputeBias(rightSpace, leftSpace, leftSpace + rightSpace);
            float severity = 1f - Mathf.Clamp01(minEdgeDistance / nearEdgeThreshold);
            float strength = Mathf.Lerp(0.5f, 0.9f, severity);
            steerTarget = centeringBias * strength;
        }

        steerTarget = Mathf.Clamp(steerTarget, -1f, 1f);

        steerDirection = Mathf.SmoothDamp(
            steerDirection,
            steerTarget,
            ref steerVel,
            steerSmoothTime,
            maxSteerRate,
            Time.fixedDeltaTime
        );
    }

    private void Start()
    {
        motorForce = 1f;
        steerDirection = 0;
        steerAngle = 35f;
        detectDistance = 30f;
        sideDetectDistance = 30f;
        nearEdgeThreshold = 5.5f;
        rb = GetComponent<Rigidbody>();

        kp = 25f;
        ki = 8f;
        kd = 0.8f;
        rollingResistanceCoeff = 0.02f;
        maxMotorTorque = 600f;
        maxBrakeTorque = 700f;
        maxDeltaTorque = 30f;
        minClimbTorque = 120f;
        speedIntegral = 0f;
        prevVelocity = 0f;

        steerVel = 0f;
        steerSmoothTime = 0.12f;
        maxSteerRate = 3.5f;

        float sx = 8f; float sy = 60f; float sz = 0;
        RaycastSensorFront.Rotate(0, 0, 0);
        RaycastSensorLeft.Rotate(sx, -sy, sz);
        RaycastSensorRight.Rotate(sx, sy, sz);

        avgWheelRadius = (WheelColliderFrontLeft.radius + WheelColliderFrontRight.radius + WheelColliderBackLeft.radius + WheelColliderBackRight.radius) * 0.25f;
    }

    private void FixedUpdate()
    {
        HandleTrack();
        HandleSteering();
        HandleWheels();
        AdjustSpeed();
    }
}