import { useEffect, useRef, useState } from "react";
import * as ROSLIB from "roslib";
import {
  ArrowDown,
  ArrowLeft,
  ArrowRight,
  ArrowUp,
  Camera,
  RotateCcw,
  RotateCw,
} from "lucide-react";
import EStopButton from "../components/EStopButton";
import {
  MAX_ANGULAR_SPEED,
  MAX_LINEAR_SPEED,
  MIN_ANGULAR_SPEED,
  MIN_LINEAR_SPEED,
} from "../controls/robotControlConfig";
import { useRobotControls } from "../controls/useRobotControls";
import { useRos } from "../ros/useRos";
import {
  ARM_TRAJECTORY_TOPIC,
  CMD_VEL_TOPIC,
  TELEOP_PARAMETER,
  getCameraStreamUrl,
} from "../ros/rosConfig";
import { setBooleanParameter } from "../ros/rosParameters";

const arrow_size = 50;
const ARM_TRAJECTORY_TIME_SEC = 3;
const ARM_JOINT_MIN_DEG = -90;
const ARM_JOINT_MAX_DEG = 90;
const ARM_JOINT_STEP_DEG = 1;
const ARM_JOINTS = [
  {
    name: "shoulder_pan_joint",
    label: "Shoulder pan",
  },
  {
    name: "shoulder_lift_joint",
    label: "Shoulder lift",
  },
  {
    name: "elbow_joint",
    label: "Elbow",
  },
  {
    name: "wrist_joint",
    label: "Wrist",
  },
];

const ZERO_ARM_TARGETS = ARM_JOINTS.reduce(
  (targets, joint) => ({
    ...targets,
    [joint.name]: 0,
  }),
  {}
);

function degreesToRadians(degrees) {
  return (degrees * Math.PI) / 180;
}

function Teleoperation() {
  const { ros, connected } = useRos();
  const {
    estopActive,
    linearSpeed,
    setLinearSpeed,
    angularSpeed,
    setAngularSpeed,
    teleoperationEnabled,
    setTeleoperationEnabled,
    armTargets,
    setArmTargets,
  } = useRobotControls();
  const [teleoperationPending, setTeleoperationPending] = useState(false);
  const [teleoperationError, setTeleoperationError] = useState(false);

  const cmdVel = useRef(null);
  const armTrajectory = useRef(null);
  const moveTimer = useRef(null);
  const linearSpeedRef = useRef(linearSpeed);
  const angularSpeedRef = useRef(angularSpeed);

  const baseCameraUrl = getCameraStreamUrl("base");
  const armCameraUrl = getCameraStreamUrl("arm");
  const teleoperationToggleDisabled =
    !connected || estopActive || teleoperationPending;
  const baseControlsDisabled =
    teleoperationToggleDisabled || !teleoperationEnabled;
  const armControlsDisabled =
    teleoperationToggleDisabled || !teleoperationEnabled;
  const teleoperationToggleLabel = teleoperationPending
    ? "Teleoperation..."
    : teleoperationError
      ? "Teleoperation Failed"
      : teleoperationEnabled
        ? "Teleoperation On"
        : "Teleoperation Off";

  useEffect(() => {
    if (!ros) {
      return undefined;
    }

    cmdVel.current = new ROSLIB.Topic({
      ros,
      name: CMD_VEL_TOPIC,
      messageType: "geometry_msgs/msg/Twist",
    });

    armTrajectory.current = new ROSLIB.Topic({
      ros,
      name: ARM_TRAJECTORY_TOPIC,
      messageType: "trajectory_msgs/msg/JointTrajectory",
    });

    return () => {
      if (moveTimer.current) {
        clearInterval(moveTimer.current);
      }

      cmdVel.current = null;
      armTrajectory.current = null;
    };
  }, [ros]);

  useEffect(() => {
    linearSpeedRef.current = linearSpeed;
  }, [linearSpeed]);

  useEffect(() => {
    angularSpeedRef.current = angularSpeed;
  }, [angularSpeed]);

  function publishVelocity(linearX, linearY, angularZ) {
    console.log("Publishing velocity:", linearX, linearY, angularZ);

    if (!cmdVel.current) {
      console.log("cmdVel topic not ready yet");
      return;
    }

    const message = {
      linear: {
        x: linearX,
        y: linearY,
        z: 0.0,
      },
      angular: {
        x: 0.0,
        y: 0.0,
        z: angularZ,
      },
    };

    cmdVel.current.publish(message);
  }

  function publishDirectionalVelocity(linearXDirection, linearYDirection, angularZDirection) {
    publishVelocity(
      linearXDirection * linearSpeedRef.current,
      linearYDirection * linearSpeedRef.current,
      angularZDirection * angularSpeedRef.current
    );
  }

  function startMoving(linearXDirection, linearYDirection, angularZDirection) {
    if (baseControlsDisabled) {
      return;
    }

    stopRobot();

    publishDirectionalVelocity(linearXDirection, linearYDirection, angularZDirection);

    // Keep publishing while the button is held so ros_control receives fresh commands.
    moveTimer.current = setInterval(() => {
      publishDirectionalVelocity(
        linearXDirection,
        linearYDirection,
        angularZDirection
      );
    }, 100);
  }

  function stopRobot() {
    if (moveTimer.current) {
      clearInterval(moveTimer.current);
      moveTimer.current = null;
    }

    publishVelocity(0.0, 0.0, 0.0);
  }

  function updateArmTarget(jointName, value) {
    setArmTargets((currentTargets) => ({
      ...currentTargets,
      [jointName]: Number(value),
    }));
  }

  function resetArmTargets() {
    setArmTargets(ZERO_ARM_TARGETS);
  }

  function publishArmTrajectory() {
    if (armControlsDisabled) {
      return;
    }

    if (!armTrajectory.current) {
      return;
    }

    const positions = ARM_JOINTS.map((joint) =>
      degreesToRadians(armTargets[joint.name])
    );
    const message = {
      joint_names: ARM_JOINTS.map((joint) => joint.name),
      points: [
        {
          positions,
          time_from_start: {
            sec: ARM_TRAJECTORY_TIME_SEC,
            nanosec: 0,
          },
        },
      ],
    };

    armTrajectory.current.publish(message);
  }

  function stopAllMotion() {
    stopRobot();
  }

  async function toggleTeleoperation() {
    if (!ros || teleoperationToggleDisabled) {
      return;
    }

    const nextEnabled = !teleoperationEnabled;

    setTeleoperationPending(true);
    setTeleoperationError(false);

    if (!nextEnabled) {
      stopAllMotion();
    }

    try {
      await setBooleanParameter(ros, TELEOP_PARAMETER, nextEnabled);
      setTeleoperationEnabled(nextEnabled);
    } catch (error) {
      console.error("Failed to set teleoperation parameter:", error);
      setTeleoperationError(true);
    } finally {
      setTeleoperationPending(false);
    }
  }

  return (
    <div className="page">
      <div className="panel teleop-panel">
        <div className="teleop-buttons">
          <button
            disabled={baseControlsDisabled}
            onPointerDown={() => startMoving(0.0, 0.0, 1.0)}
            onPointerUp={stopRobot}
            onPointerLeave={stopRobot}
          >
            <RotateCcw size={arrow_size} />
          </button>

          <button
            disabled={baseControlsDisabled}
            onPointerDown={() => startMoving(1.0, 0.0, 0.0)}
            onPointerUp={stopRobot}
            onPointerLeave={stopRobot}
          >
            <ArrowUp size={arrow_size} />
          </button>

          <button
            disabled={baseControlsDisabled}
            onPointerDown={() => startMoving(0.0, 0.0, -1.0)}
            onPointerUp={stopRobot}
            onPointerLeave={stopRobot}
          >
            <RotateCw size={arrow_size} />
          </button>

          <button
            disabled={baseControlsDisabled}
            onPointerDown={() => startMoving(0.0, 1.0, 0.0)}
            onPointerUp={stopRobot}
            onPointerLeave={stopRobot}
          >
            <ArrowLeft size={arrow_size} />
          </button>

          <button
            disabled={baseControlsDisabled}
            onPointerDown={() => startMoving(-1.0, 0.0, 0.0)}
            onPointerUp={stopRobot}
            onPointerLeave={stopRobot}
          >
            <ArrowDown size={arrow_size} />
          </button>

          <button
            disabled={baseControlsDisabled}
            onPointerDown={() => startMoving(0.0, -1.0, 0.0)}
            onPointerUp={stopRobot}
            onPointerLeave={stopRobot}
          >
            <ArrowRight size={arrow_size} />
          </button>
        </div>

        <div className="camera-feed teleop-camera-feed">
          {connected ? (
            <img
              src={baseCameraUrl}
              className="camera-image"
              alt="Base camera feed"
            />
          ) : (
            <div className="camera-placeholder">
              <Camera size={100} />
            </div>
          )}
        </div>
      </div>

      <div className="middle-teleop-panel">
        <button
          type="button"
          className={`teleoperation-toggle ${
            teleoperationEnabled ? "teleoperation-toggle-active" : ""
          }`}
          disabled={teleoperationToggleDisabled}
          aria-pressed={teleoperationEnabled}
          onClick={toggleTeleoperation}
        >
          {teleoperationToggleLabel}
        </button>

        <div className="base-speed-controls">
          <label>
            <span>Linear: {linearSpeed.toFixed(2)} m/s</span>
            <input
              type="range"
              min={MIN_LINEAR_SPEED}
              max={MAX_LINEAR_SPEED}
              step="0.01"
              value={linearSpeed}
              onChange={(event) =>
                setLinearSpeed(Number(event.target.value))
              }
            />
          </label>

          <label>
            <span>Angular: {angularSpeed.toFixed(2)} rad/s</span>
            <input
              type="range"
              min={MIN_ANGULAR_SPEED}
              max={MAX_ANGULAR_SPEED}
              step="0.01"
              value={angularSpeed}
              onChange={(event) =>
                setAngularSpeed(Number(event.target.value))
              }
            />
          </label>
        </div>

        <EStopButton onActivate={stopAllMotion} />
      </div>

      <div className="panel arm-teleop-panel">
        <div className="arm-slider-panel">
          <div className="arm-slider-list">
            {ARM_JOINTS.map((joint) => (
              <label key={joint.name} className="arm-slider-row">
                <span className="arm-slider-header">
                  <span>{joint.label}</span>
                  <span>{armTargets[joint.name]} deg</span>
                </span>
                <input
                  type="range"
                  min={ARM_JOINT_MIN_DEG}
                  max={ARM_JOINT_MAX_DEG}
                  step={ARM_JOINT_STEP_DEG}
                  value={armTargets[joint.name]}
                  disabled={armControlsDisabled}
                  onChange={(event) =>
                    updateArmTarget(joint.name, event.target.value)
                  }
                />
                <span className="arm-slider-range">
                  <span>{ARM_JOINT_MIN_DEG} deg</span>
                  <span>{ARM_JOINT_MAX_DEG} deg</span>
                </span>
              </label>
            ))}
          </div>

          <div className="arm-trajectory-actions">
            <button
              disabled={armControlsDisabled}
              onClick={publishArmTrajectory}
            >
              Send Arm Pose
            </button>
            <button
              disabled={armControlsDisabled}
              onClick={resetArmTargets}
            >
              Reset Targets
            </button>
          </div>
        </div>

        <div className="camera-feed teleop-camera-feed">
          {connected ? (
            <img
              src={armCameraUrl}
              className="camera-image"
              alt="Arm camera feed"
            />
          ) : (
            <div className="camera-placeholder">
              <Camera size={100} />
            </div>
          )}
        </div>
      </div>
    </div>
  );
}

export default Teleoperation;
