import { useEffect, useState } from "react";
import * as ROSLIB from "roslib";
import { Camera } from "lucide-react";
import EStopButton from "../components/EStopButton";
import PointCloudViewer from "../components/PointCloudViewer";
import { useGreenhouseData } from "../data/useGreenhouseData";
import { useRos } from "../ros/useRos";
import {
  BATTERY_TOPIC,
  getCameraStreamUrl,
  PING_SENSOR_TOPICS,
} from "../ros/rosConfig";

const FSM_STATES = [
  "IDLE",
  "MAPPING",
  "PATROLLING",
  "INVESTIGATING",
  "SCANNING",
  "TELEOPERATION",
  "ESTOP",
];
const FSM_START_SERVICE_NAMES = [
  "/fsm_node/set_parameters",
];
const ROS_PARAMETER_BOOL = 1;
const MAX_ERROR_LOG_ENTRIES = 30;
const CAMERA_LABELS = {
  base: "Base",
  arm: "Arm",
  armYolo: "Arm YOLO",
};

function formatRange(value) {
  if (typeof value !== "number" || Number.isNaN(value)) {
    return "-- m";
  }

  return `${value.toFixed(2)} m`;
}

function formatBatteryPercentage(value) {
  if (typeof value !== "number" || Number.isNaN(value)) {
    return "--";
  }

  const percentage = value <= 1 ? value * 100 : value;

  return `${Math.round(percentage)}%`;
}

function formatUpdateTime(timestamp) {
  if (!timestamp) {
    return "Waiting for FSM...";
  }

  return `Updated ${timestamp.toLocaleTimeString([], {
    hour: "2-digit",
    minute: "2-digit",
    second: "2-digit",
  })}`;
}

function parseFsmMode(modeMessage) {
  const rawMode = (modeMessage || "").trim();
  const normalizedMode = rawMode.toUpperCase();

  if (!rawMode) {
    return {
      state: null,
      detail: "Waiting for FSM...",
    };
  }

  if (normalizedMode.includes("EMERGENCY STOP")) {
    return {
      state: "ESTOP",
      detail: "Emergency stop active",
    };
  }

  if (normalizedMode.includes("MANUAL CONTROL")) {
    return {
      state: "TELEOPERATION",
      detail: rawMode,
    };
  }

  if (normalizedMode.includes("INDICATIVE CONTROL")) {
    const boxMatch = rawMode.match(/box\s+(-?\d+)/i);

    return {
      state: "INVESTIGATING",
      detail: boxMatch ? `Indicative Control: Box ${boxMatch[1]}` : rawMode,
    };
  }

  if (normalizedMode.includes("PATROLLING")) {
    const boxMatch = rawMode.match(/box\s+(-?\d+)/i);

    return {
      state: "PATROLLING",
      detail: boxMatch ? `Box ${boxMatch[1]}` : rawMode,
    };
  }

  if (normalizedMode.includes("INVESTIGATING")) {
    const boxMatch = rawMode.match(/box\s+(-?\d+)/i);

    return {
      state: "INVESTIGATING",
      detail: boxMatch ? `Box ${boxMatch[1]}` : rawMode,
    };
  }

  if (normalizedMode.includes("MAPPING")) {
    return { state: "MAPPING", detail: rawMode };
  }

  if (normalizedMode.includes("SCANNING")) {
    return { state: "SCANNING", detail: rawMode };
  }

  if (normalizedMode.includes("IDLE")) {
    return { state: "IDLE", detail: rawMode };
  }

  return {
    state: "UNKNOWN",
    detail: rawMode,
  };
}

function formatLogTime(timestamp) {
  return timestamp.toLocaleTimeString([], {
    hour: "2-digit",
    minute: "2-digit",
    second: "2-digit",
  });
}

function FsmStartButton({ ros, addLogEntry }) {
  const [pending, setPending] = useState(false);
  const [accepted, setAccepted] = useState(false);
  const label = pending
    ? "Starting..."
    : accepted
      ? "Start requested"
      : "Start";

  function callStartService(serviceName) {
    return new Promise((resolve, reject) => {
      const service = new ROSLIB.Service({
        ros,
        name: serviceName,
        serviceType: "rcl_interfaces/srv/SetParameters",
      });

      service.callService(
        {
          parameters: [
            {
              name: "START",
              value: {
                type: ROS_PARAMETER_BOOL,
                bool_value: true,
              },
            },
          ],
        },
        (response) => {
          const result = response?.results?.[0];

          if (result && result.successful === false) {
            reject(new Error(result.reason || "START parameter rejected"));
            return;
          }

          resolve();
        },
        (error) => reject(new Error(String(error)))
      );
    });
  }

  async function requestFsmStart() {
    if (!ros || pending || accepted) {
      return;
    }

    setPending(true);
    addLogEntry("info", "Start requested");

    try {
      let lastError = null;

      for (const serviceName of FSM_START_SERVICE_NAMES) {
        try {
          await callStartService(serviceName);
          setAccepted(true);
          addLogEntry("success", "Start accepted");
          return;
        } catch (error) {
          lastError = error;
        }
      }

      throw lastError || new Error("START parameter service unavailable");
    } catch (error) {
      addLogEntry("error", `Start failed: ${error.message}`);
    } finally {
      setPending(false);
    }
  }

  return (
    <button
      className="fsm-start-button"
      disabled={pending || accepted}
      onClick={requestFsmStart}
    >
      {label}
    </button>
  );
}

function Diagnostics({ selectedCamera, setSelectedCamera }) {
  const [pingRanges, setPingRanges] = useState({});
  const [batteryPercentage, setBatteryPercentage] = useState(null);
  const [errorLogEntries, setErrorLogEntries] = useState([]);
  const { ros, connected } = useRos();
  const {
    fsmMode,
    fsmUpdatedAt,
    captureEvents,
  } = useGreenhouseData();

  const cameraUrl = getCameraStreamUrl(selectedCamera);
  const visibleLogEntries = [...captureEvents, ...errorLogEntries]
    .sort((left, right) => right.timestamp - left.timestamp)
    .slice(0, MAX_ERROR_LOG_ENTRIES);
  const visiblePingRanges = connected ? pingRanges : {};
  const visibleBatteryPercentage = connected ? batteryPercentage : null;
  const fsmStatus = connected
    ? parseFsmMode(fsmMode)
    : { state: null, detail: "ROS disconnected" };
  const showStartButton = connected && fsmStatus.state === "IDLE";

  function addLogEntry(level, message) {
    setErrorLogEntries((currentEntries) => [
      {
        id: `${Date.now()}-${Math.random()}`,
        level,
        message,
        timestamp: new Date(),
      },
      ...currentEntries,
    ].slice(0, MAX_ERROR_LOG_ENTRIES));
  }

  useEffect(() => {
    if (!ros) {
      return undefined;
    }

    // Each range sensor has its own ROS topic, but the UI stores them by key.
    const topics = PING_SENSOR_TOPICS.map((sensor) => {
      const topic = new ROSLIB.Topic({
        ros,
        name: sensor.topic,
        messageType: "sensor_msgs/msg/Range",
        throttle_rate: 100,
      });

      topic.subscribe((message) => {
        setPingRanges((currentRanges) => ({
          ...currentRanges,
          [sensor.key]: message.range,
        }));
      });

      return topic;
    });

    return () => {
      topics.forEach((topic) => topic.unsubscribe());
    };
  }, [ros]);

  useEffect(() => {
    if (!ros) {
      return undefined;
    }

    // BatteryState percentage is reported as a 0-1 ratio by power_watcher.
    const batteryTopic = new ROSLIB.Topic({
      ros,
      name: BATTERY_TOPIC,
      messageType: "sensor_msgs/msg/BatteryState",
      throttle_rate: 1000,
    });

    batteryTopic.subscribe((message) => {
      setBatteryPercentage(message.percentage);
    });

    return () => {
      batteryTopic.unsubscribe();
    };
  }, [ros]);

  return (
    <div className="page">
      <div className="panel-grid">
        <section className="panel robot-status-panel">
          <h2>Robot Status</h2>
          <div className="fsm-state-grid">
            {FSM_STATES.map((state) => (
              <span
                key={state}
                className={`fsm-state-chip ${
                  fsmStatus.state === state ? "fsm-state-active" : ""
                } ${state === "ESTOP" ? "fsm-state-estop" : ""}`}
              >
                {state}
              </span>
            ))}
          </div>

          <div className="fsm-state-detail">
            <strong>{fsmStatus.state || "No State"}</strong>
            <span>{fsmStatus.detail}</span>
            <small>
              {connected ? formatUpdateTime(fsmUpdatedAt) : "Disconnected"}
            </small>
            {showStartButton && (
              <FsmStartButton ros={ros} addLogEntry={addLogEntry} />
            )}
          </div>
        </section>

        <section className="panel error-log-panel">
          <h2>Error Log</h2>
          {visibleLogEntries.length === 0 ? (
            <p className="error-log-empty">No events yet</p>
          ) : (
            <div className="error-log-list">
              {visibleLogEntries.map((entry) => (
                <div
                  key={entry.id}
                  className={`error-log-entry error-log-${entry.level}`}
                >
                  <span>{formatLogTime(entry.timestamp)}</span>
                  <strong>{entry.message}</strong>
                </div>
              ))}
            </div>
          )}
        </section>

        <section className="panel camera-panel">
          <h2>Camera Feed</h2>
          <div className="camera-controls">
            <button className={selectedCamera === "base" ? "overlay-selected" : ""} onClick={() => setSelectedCamera("base")}>Base</button>
            <button className={selectedCamera === "arm" ? "overlay-selected" : ""} onClick={() => setSelectedCamera("arm")}>Arm</button>
            <button className={selectedCamera === "armYolo" ? "overlay-selected" : ""} onClick={() => setSelectedCamera("armYolo")}>Arm YOLO</button>
          </div>
          <div className="camera-feed">
            {connected ? (
              <img src={cameraUrl} alt={`${CAMERA_LABELS[selectedCamera]} camera feed`} className="camera-image" />
            ) : (
              <div className="camera-placeholder">
                <Camera size={100} />
              </div>
            )}
          </div>
        </section>

        <section className="panel lidar-panel">
          <h2>LIDAR (Point Cloud)</h2>
          <PointCloudViewer />
        </section>
      </div>

      <section className="bottom-panels">
        <section className="panel">
          <h3>Ping Sensor</h3>
          <div className="ping-sensor-grid">
            {PING_SENSOR_TOPICS.map((sensor) => (
              <div key={sensor.key} className="ping-sensor-reading">
                <span>{sensor.label}</span>
                <strong>{formatRange(visiblePingRanges[sensor.key])}</strong>
              </div>
            ))}
          </div>
        </section>

        <section className="panel battery-status-panel">
          <h3>Battery Status</h3>
          <strong>{formatBatteryPercentage(visibleBatteryPercentage)}</strong>
        </section>

        <EStopButton />
      </section>
    </div>
  );
}

export default Diagnostics;
