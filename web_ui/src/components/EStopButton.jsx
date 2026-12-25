import { useEffect, useRef } from "react";
import * as ROSLIB from "roslib";
import { useRobotControls } from "../controls/useRobotControls";
import { useRos } from "../ros/useRos";
import { ESTOP_TOPIC } from "../ros/rosConfig";

function EStopButton({ onActivate }) {
  const { ros } = useRos();
  const { estopActive, setEstopActive } = useRobotControls();
  const estopTopicRef = useRef(null);

  useEffect(() => {
    if (!ros) {
      estopTopicRef.current = null;
      return undefined;
    }

    estopTopicRef.current = new ROSLIB.Topic({
      ros,
      name: ESTOP_TOPIC,
      messageType: "std_msgs/msg/Int32",
    });

    return () => {
      estopTopicRef.current = null;
    };
  }, [ros]);

  function publishEStop(nextActive) {
    if (!estopTopicRef.current) {
      console.log("E-Stop topic not ready yet");
      return;
    }

    estopTopicRef.current.publish({ data: nextActive ? 1 : 0 });
  }

  function toggleEStop() {
    const nextActive = !estopActive;

    // Every page uses the same toggle semantics: 1 active, 0 inactive.
    setEstopActive(nextActive);
    publishEStop(nextActive);

    if (nextActive && onActivate) {
      onActivate();
    }
  }

  return (
    <button
      className={`estop-button ${estopActive ? "estop-active" : ""}`}
      onClick={toggleEStop}
    >
      {estopActive ? "E-Stop Active" : "E-Stop"}
    </button>
  );
}

export default EStopButton;
