import { useEffect, useMemo, useState } from "react";
import * as ROSLIB from "roslib";
import {
  DEFAULT_ANGULAR_SPEED,
  DEFAULT_LINEAR_SPEED,
  MAX_ANGULAR_SPEED,
  MAX_LINEAR_SPEED,
  MIN_ANGULAR_SPEED,
  MIN_LINEAR_SPEED,
} from "./robotControlConfig";
import { RobotControlContext } from "./RobotControlContextValue";
import { useRos } from "../ros/useRos";
import {
  INSPECT_PLANT_PARAMETER,
  PARAMETER_EVENTS_TOPIC,
} from "../ros/rosConfig";
import { getBooleanParameter } from "../ros/rosParameters";

const DEFAULT_ARM_TARGETS = {
  shoulder_pan_joint: 0,
  shoulder_lift_joint: 0,
  elbow_joint: 0,
  wrist_joint: 0,
};

function clamp(value, min, max) {
  return Math.min(max, Math.max(min, value));
}

export function RobotControlProvider({ children }) {
  const { ros, connected } = useRos();
  const [estopActive, setEstopActive] = useState(false);
  const [linearSpeed, setLinearSpeedValue] = useState(() =>
    clamp(DEFAULT_LINEAR_SPEED, MIN_LINEAR_SPEED, MAX_LINEAR_SPEED)
  );
  const [angularSpeed, setAngularSpeedValue] = useState(() =>
    clamp(DEFAULT_ANGULAR_SPEED, MIN_ANGULAR_SPEED, MAX_ANGULAR_SPEED)
  );
  const [teleoperationEnabled, setTeleoperationEnabled] = useState(false);
  const [armTargets, setArmTargets] = useState(DEFAULT_ARM_TARGETS);
  const [inspectedPlanterId, setInspectedPlanterId] = useState(null);
  const [indicativeControlEnabled, setIndicativeControlEnabled] =
    useState(false);

  function setLinearSpeed(nextSpeed) {
    setLinearSpeedValue(clamp(nextSpeed, MIN_LINEAR_SPEED, MAX_LINEAR_SPEED));
  }

  function setAngularSpeed(nextSpeed) {
    setAngularSpeedValue(clamp(nextSpeed, MIN_ANGULAR_SPEED, MAX_ANGULAR_SPEED));
  }

  useEffect(() => {
    if (!ros || !connected) {
      return undefined;
    }

    let active = true;
    const parameterEventsTopic = new ROSLIB.Topic({
      ros,
      name: PARAMETER_EVENTS_TOPIC,
      messageType: "rcl_interfaces/msg/ParameterEvent",
    });

    function applyIndicativeParameter(value) {
      if (!active) {
        return;
      }

      setIndicativeControlEnabled(value);

      if (!value) {
        setInspectedPlanterId(null);
      }
    }

    parameterEventsTopic.subscribe((message) => {
      if (message.node !== "/fsm_node") {
        return;
      }

      const parameters = [
        ...(message.new_parameters || []),
        ...(message.changed_parameters || []),
      ];
      const inspectParameter = parameters.find(
        (parameter) => parameter.name === INSPECT_PLANT_PARAMETER
      );

      if (inspectParameter?.value?.type === 1) {
        applyIndicativeParameter(inspectParameter.value.bool_value);
      }
    });

    getBooleanParameter(ros, INSPECT_PLANT_PARAMETER)
      .then(applyIndicativeParameter)
      .catch((error) => {
        console.error("Failed to read indicative control parameter:", error);
      });

    return () => {
      active = false;
      parameterEventsTopic.unsubscribe();
    };
  }, [connected, ros]);

  const value = useMemo(
    () => ({
      estopActive,
      setEstopActive,
      linearSpeed,
      setLinearSpeed,
      angularSpeed,
      setAngularSpeed,
      teleoperationEnabled,
      setTeleoperationEnabled,
      armTargets,
      setArmTargets,
      inspectedPlanterId,
      setInspectedPlanterId,
      indicativeControlEnabled,
      setIndicativeControlEnabled,
    }),
    [
      angularSpeed,
      armTargets,
      estopActive,
      indicativeControlEnabled,
      inspectedPlanterId,
      linearSpeed,
      teleoperationEnabled,
    ]
  );

  return (
    <RobotControlContext.Provider value={value}>
      {children}
    </RobotControlContext.Provider>
  );
}
