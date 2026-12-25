import { useEffect, useMemo, useRef, useState } from "react";
import * as ROSLIB from "roslib";
import { Trash2 } from "lucide-react";
import EStopButton from "../components/EStopButton";
import { useRobotControls } from "../controls/useRobotControls";
import { useRos } from "../ros/useRos";
import { getPlanterById, getPlanterTimeline } from "../data/greenhouseData";
import { useGreenhouseData } from "../data/useGreenhouseData";
import {
  BOXES_TOPIC,
  INSPECT_PLANT_PARAMETER,
  INSPECT_PLANTER_TOPIC,
  MAP_TOPIC,
  ODOM_TOPIC,
} from "../ros/rosConfig";
import { setBooleanParameter } from "../ros/rosParameters";
import "../App.css";

const MAX_ODOM_STEP_METERS = 1.5;
const OVERLAY_BUTTONS = [
  { key: "temperature", label: "Temperature" },
  { key: "humidity", label: "Humidity" },
  { key: "soilMoisture", label: "Soil Moisture" },
  { key: "light", label: "Light" },
  { key: "co2", label: "CO2" },
  { key: "flowerCount", label: "Flower Count" },
  { key: "flowerColor", label: "Flower Color" },
  { key: "flaggedPests", label: "Flagged Pests" },
];
const HEATMAP_COLORS = {
  hot: { fill: "rgba(254, 202, 202, 0.70)", stroke: "#b91c1c", text: "#7f1d1d" },
  warm: { fill: "rgba(254, 215, 170, 0.70)", stroke: "#c2410c", text: "#7c2d12" },
  cool: { fill: "rgba(191, 219, 254, 0.70)", stroke: "#1d4ed8", text: "#1e3a8a" },
  dry: { fill: "rgba(253, 230, 138, 0.70)", stroke: "#a16207", text: "#713f12" },
  normal: { fill: "rgba(187, 247, 208, 0.70)", stroke: "#15803d", text: "#14532d" },
  wet: { fill: "rgba(186, 230, 253, 0.70)", stroke: "#0369a1", text: "#0c4a6e" },
  alert: { fill: "rgba(254, 202, 202, 0.78)", stroke: "#dc2626", text: "#7f1d1d" },
  red: { fill: "rgba(252, 165, 165, 0.70)", stroke: "#b91c1c", text: "#7f1d1d" },
  yellow: { fill: "rgba(254, 240, 138, 0.70)", stroke: "#ca8a04", text: "#713f12" },
  green: { fill: "rgba(134, 239, 172, 0.70)", stroke: "#16a34a", text: "#14532d" },
  blue: { fill: "rgba(147, 197, 253, 0.70)", stroke: "#2563eb", text: "#1e3a8a" },
  purple: { fill: "rgba(216, 180, 254, 0.70)", stroke: "#9333ea", text: "#581c87" },
  pink: { fill: "rgba(251, 207, 232, 0.76)", stroke: "#db2777", text: "#831843" },
  white: { fill: "rgba(255, 255, 255, 0.76)", stroke: "#6b7280", text: "#374151" },
  neutral: { fill: "rgba(209, 213, 219, 0.62)", stroke: "#4b5563", text: "#374151" },
};

function getYawFromQuaternion(quaternion = {}) {
  const x = quaternion.x || 0;
  const y = quaternion.y || 0;
  const z = quaternion.z || 0;
  const w = quaternion.w || 1;

  return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
}

function formatNumber(value, digits = 2) {
  if (typeof value !== "number" || Number.isNaN(value)) {
    return "--";
  }

  return value.toFixed(digits);
}

function getPlanterHeatmapKey(planter, overlay) {
  if (!planter) {
    return "neutral";
  }

  const value = planter[overlay];

  if (value === undefined || value === null) {
    return "neutral";
  }

  if (overlay === "temperature") {
    if (value > 24) return "hot";
    if (value > 23) return "warm";
    return "cool";
  }

  if (overlay === "humidity") {
    if (value > 63) return "wet";
    if (value < 60) return "dry";
    return "normal";
  }

  if (overlay === "soilMoisture") {
    if (value < 35) return "dry";
    if (value > 48) return "wet";
    return "normal";
  }

  if (overlay === "light") {
    if (value < 600 + (1100 - 600) / 3) return "cool";
    if (value < 600 + ((1100 - 600) * 2) / 3) return "warm";
    return "hot";
  }

  if (overlay === "co2") {
    if (value < 300 + (800 - 300) / 3) return "cool";
    if (value < 300 + ((800 - 300) * 2) / 3) return "warm";
    return "hot";
  }

  if (overlay === "flaggedPests") {
    return value > 0 ? "alert" : "normal";
  }

  if (overlay === "flowerCount") {
    if (value < 10) return "dry";
    if (value > 13) return "wet";
    return "normal";
  }

  if (overlay === "flowerColor") {
    return typeof value === "string" ? value.toLowerCase() : "neutral";
  }

  return "normal";
}

function DigitalTwin() {
  const canvasRef = useRef(null);
  const mapRef = useRef(null);
  const robotRef = useRef(null);
  const boxesRef = useRef([]);
  const inspectPlanterTopicRef = useRef(null);
  const selectedBoxIdRef = useRef(null);
  const selectedOverlayRef = useRef("temperature");
  const selectedTimestampRef = useRef(null);
  const planterReadingsRef = useRef([]);
  const drawFrameRef = useRef(null);
  const layoutRef = useRef({
    scale: 1,
    offsetX: 0,
    offsetY: 0,
    displayWidth: 0,
    displayHeight: 0,
  });

  const { ros, connected } = useRos();
  const { clearPlanterData, planterReadings } = useGreenhouseData();
  const {
    indicativeControlEnabled,
    setIndicativeControlEnabled,
    inspectedPlanterId,
    setInspectedPlanterId,
  } = useRobotControls();
  const [selectedOverlay, setSelectedOverlay] = useState("temperature");
  const [selectedBoxId, setSelectedBoxId] = useState(null);
  const [indicativePending, setIndicativePending] = useState(false);
  const [indicativeError, setIndicativeError] = useState(false);
  const [selectedTimelineIndex, setSelectedTimelineIndex] = useState(null);

  const planterTimeline = useMemo(
    () => getPlanterTimeline(planterReadings),
    [planterReadings]
  );
  const latestTimelineIndex = Math.max(0, planterTimeline.length - 1);
  const visibleTimelineIndex =
    selectedTimelineIndex === null
      ? latestTimelineIndex
      : Math.min(selectedTimelineIndex, latestTimelineIndex);
  const selectedTimelineTick =
    planterTimeline[visibleTimelineIndex] ||
    planterTimeline[latestTimelineIndex];
  const selectedTimestamp = selectedTimelineTick?.timestamp;
  const selectedPlanter = getPlanterById(
    selectedBoxId,
    selectedTimestamp,
    planterReadings
  );
  const selectedPlanterLabel = selectedPlanter?.label || (
    selectedBoxId ? `Planter ${selectedBoxId}` : "None"
  );
  const indicativeActive = indicativeControlEnabled;
  const indicativeButtonDisabled =
    !connected || indicativePending || (!selectedBoxId && !indicativeActive);
  const indicativeButtonLabel = indicativePending
    ? "Indicative Control..."
    : indicativeError
      ? "Indicative Failed"
      : indicativeActive
        ? inspectedPlanterId !== null
          ? `Stop Indicative: Box ${inspectedPlanterId}`
          : "Stop Indicative Control"
        : "Indicative Control";

  function selectBox(boxId) {
    selectedBoxIdRef.current = boxId;
    setSelectedBoxId(boxId);
    scheduleDraw();
  }

  function selectTimelineIndex(timelineIndex) {
    // The timeline replays the latest reading available for each planter.
    selectedTimestampRef.current = planterTimeline[timelineIndex]?.timestamp;
    setSelectedTimelineIndex(timelineIndex);
    scheduleDraw();
  }

  function clearStoredPlanterData() {
    if (
      planterReadings.length === 0 ||
      !window.confirm("Clear all saved planter data?")
    ) {
      return;
    }

    clearPlanterData();
    selectedTimestampRef.current = null;
    setSelectedTimelineIndex(null);
    scheduleDraw();
  }

  function publishInspectPlanter(planterId) {
    if (!inspectPlanterTopicRef.current) {
      throw new Error("Indicative box ID topic is not ready yet");
    }

    inspectPlanterTopicRef.current.publish({ data: planterId });
  }

  async function toggleInspectPlanter() {
    if (!ros || indicativeButtonDisabled) {
      return;
    }

    const nextActive = !indicativeActive;
    const targetPlanterId = selectedBoxId;

    setIndicativePending(true);
    setIndicativeError(false);

    try {
      if (nextActive) {
        publishInspectPlanter(targetPlanterId);
      }

      await setBooleanParameter(ros, INSPECT_PLANT_PARAMETER, nextActive);
      setIndicativeControlEnabled(nextActive);
      setInspectedPlanterId(nextActive ? targetPlanterId : null);
    } catch (error) {
      console.error("Failed to set indicative control parameter:", error);
      setIndicativeError(true);
    } finally {
      setIndicativePending(false);
    }
  }

  function worldToCanvas(x, y) {
    const map = mapRef.current;
    const layout = layoutRef.current;

    if (!map) {
      return null;
    }

    const origin = map.info.origin.position;
    const resolution = map.info.resolution;
    const mapX = (x - origin.x) / resolution;
    const mapY = (y - origin.y) / resolution;

    // Rotate the north-up occupancy grid clockwise for a wider dashboard view.
    return {
      x: layout.offsetX + mapY * layout.scale,
      y: layout.offsetY + mapX * layout.scale,
    };
  }

  function drawRobot(context) {
    const robot = robotRef.current;

    if (!robot) {
      return;
    }

    const point = worldToCanvas(robot.x, robot.y);

    if (!point) {
      return;
    }

    const radius = 9;

    context.save();
    context.translate(point.x, point.y);
    context.rotate((Math.PI / 2) - robot.yaw);
    context.fillStyle = "#FE5D26";
    context.strokeStyle = "#1f2937";
    context.lineWidth = 2;
    context.beginPath();
    context.moveTo(radius + 5, 0);
    context.lineTo(-radius, -radius);
    context.lineTo(-radius, radius);
    context.closePath();
    context.fill();
    context.stroke();
    context.restore();
  }

  function drawBoxes(context) {
    boxesRef.current.forEach((box) => {
      const center = box.pose?.position || box.center;
      const dimensions = box.outer_dimensions;

      if (!center || !dimensions) {
        return;
      }

      const yaw = getYawFromQuaternion(box.pose?.orientation);
      const halfLength = (dimensions.x || 0) / 2;
      const halfWidth = (dimensions.y || 0) / 2;
      const corners = [
        { x: halfLength, y: halfWidth },
        { x: halfLength, y: -halfWidth },
        { x: -halfLength, y: -halfWidth },
        { x: -halfLength, y: halfWidth },
      ].map((corner) => {
        const worldX =
          center.x + corner.x * Math.cos(yaw) - corner.y * Math.sin(yaw);
        const worldY =
          center.y + corner.x * Math.sin(yaw) + corner.y * Math.cos(yaw);

        return worldToCanvas(worldX, worldY);
      });

      if (corners.some((corner) => !corner)) {
        return;
      }

      const selected = box.detection_id === selectedBoxIdRef.current;
      const planter = getPlanterById(
        box.detection_id,
        selectedTimestampRef.current,
        planterReadingsRef.current
      );
      const overlay = selectedOverlayRef.current;
      const heatmapKey = getPlanterHeatmapKey(planter, overlay);
      const colors = HEATMAP_COLORS[heatmapKey] || HEATMAP_COLORS.neutral;

      context.save();
      context.strokeStyle = selected ? "#FE5D26" : colors.stroke;
      context.fillStyle = selected ? "rgba(254, 93, 38, 0.24)" : colors.fill;
      context.lineWidth = selected ? 4 : 2;
      context.beginPath();
      context.moveTo(corners[0].x, corners[0].y);
      corners.slice(1).forEach((corner) => context.lineTo(corner.x, corner.y));
      context.closePath();
      context.fill();
      context.stroke();

      context.restore();
    });
  }

  function drawMap() {
    const canvas = canvasRef.current;
    const map = mapRef.current;

    if (!canvas) {
      return;
    }

    const context = canvas.getContext("2d");
    const rect = canvas.getBoundingClientRect();
    const pixelRatio = window.devicePixelRatio || 1;
    const width = Math.max(1, Math.floor(rect.width * pixelRatio));
    const height = Math.max(1, Math.floor(rect.height * pixelRatio));

    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }

    context.setTransform(pixelRatio, 0, 0, pixelRatio, 0, 0);
    context.clearRect(0, 0, rect.width, rect.height);
    context.fillStyle = "#f4f4f2";
    context.fillRect(0, 0, rect.width, rect.height);

    if (!map) {
      context.fillStyle = "#4b5563";
      context.font = "16px Andale Mono, monospace";
      context.fillText("Waiting for /map...", 24, 36);
      return;
    }

    const mapWidth = map.info.width;
    const mapHeight = map.info.height;
    const displayWidth = mapHeight;
    const displayHeight = mapWidth;
    const scale = Math.min(
      rect.width / displayWidth,
      rect.height / displayHeight
    );
    const drawWidth = displayWidth * scale;
    const drawHeight = displayHeight * scale;
    const offsetX = (rect.width - drawWidth) / 2;
    const offsetY = (rect.height - drawHeight) / 2;

    layoutRef.current = {
      scale,
      offsetX,
      offsetY,
      displayWidth,
      displayHeight,
    };

    const image = context.createImageData(displayWidth, displayHeight);

    // OccupancyGrid data is converted directly into pixels for fast redraws.
    for (let y = 0; y < mapHeight; y += 1) {
      for (let x = 0; x < mapWidth; x += 1) {
        const sourceIndex = x + y * mapWidth;
        const targetX = y;
        const targetY = x;
        const targetIndex = (targetX + targetY * displayWidth) * 4;
        const value = map.data[sourceIndex];

        let shade;

        if (value < 0) {
          shade = 178;
        } else if (value > 65) {
          shade = 34;
        } else if (value <= 20) {
          shade = 246;
        } else {
          shade = 130;
        }

        image.data[targetIndex] = shade;
        image.data[targetIndex + 1] = shade;
        image.data[targetIndex + 2] = shade;
        image.data[targetIndex + 3] = 255;
      }
    }

    const offscreen = document.createElement("canvas");
    offscreen.width = displayWidth;
    offscreen.height = displayHeight;
    offscreen.getContext("2d").putImageData(image, 0, 0);

    context.imageSmoothingEnabled = false;
    context.drawImage(offscreen, offsetX, offsetY, drawWidth, drawHeight);
    context.strokeStyle = "#111827";
    context.lineWidth = 1;
    context.strokeRect(offsetX, offsetY, drawWidth, drawHeight);

    drawBoxes(context);
    drawRobot(context);
  }

  function scheduleDraw() {
    if (drawFrameRef.current) {
      return;
    }

    drawFrameRef.current = window.requestAnimationFrame(() => {
      drawFrameRef.current = null;
      drawMap();
    });
  }

  function handleCanvasClick(event) {
    const canvas = canvasRef.current;

    if (!canvas || boxesRef.current.length === 0) {
      return;
    }

    const rect = canvas.getBoundingClientRect();
    const click = {
      x: event.clientX - rect.left,
      y: event.clientY - rect.top,
    };

    let nearestBox = null;
    let nearestDistance = Infinity;

    boxesRef.current.forEach((box) => {
      const center = box.pose?.position || box.center;
      const point = center ? worldToCanvas(center.x, center.y) : null;

      if (!point) {
        return;
      }

      const distance = Math.hypot(point.x - click.x, point.y - click.y);

      if (distance < nearestDistance) {
        nearestBox = box;
        nearestDistance = distance;
      }
    });

    if (nearestBox && nearestDistance < 50) {
      selectBox(nearestBox.detection_id);
    } else {
      selectBox(null);
    }
  }

  useEffect(() => {
    if (!ros) {
      return undefined;
    }

    // ROS callbacks update refs, then a single animation-frame draw paints the map.
    const mapTopic = new ROSLIB.Topic({
      ros,
      name: MAP_TOPIC,
      messageType: "nav_msgs/msg/OccupancyGrid",
      throttle_rate: 500,
    });

    const odomTopic = new ROSLIB.Topic({
      ros,
      name: ODOM_TOPIC,
      messageType: "nav_msgs/msg/Odometry",
      throttle_rate: 100,
    });

    const boxesTopic = new ROSLIB.Topic({
      ros,
      name: BOXES_TOPIC,
      messageType: "greenhouse_box_detector/msg/GreenhouseBoxDetectionArray",
      throttle_rate: 500,
    });

    inspectPlanterTopicRef.current = new ROSLIB.Topic({
      ros,
      name: INSPECT_PLANTER_TOPIC,
      messageType: "std_msgs/msg/Int32",
    });

    mapTopic.subscribe((message) => {
      mapRef.current = message;
      scheduleDraw();
    });

    odomTopic.subscribe((message) => {
      const pose = message.pose?.pose;

      if (!pose) {
        return;
      }

      const nextPose = {
        x: pose.position.x,
        y: pose.position.y,
        yaw: getYawFromQuaternion(pose.orientation),
      };
      const currentPose = robotRef.current;

      if (currentPose) {
        const odomStep = Math.hypot(
          nextPose.x - currentPose.x,
          nextPose.y - currentPose.y
        );

        if (odomStep > MAX_ODOM_STEP_METERS) {
          return;
        }
      }

      robotRef.current = nextPose;
      scheduleDraw();
    });

    boxesTopic.subscribe((message) => {
      const detections = message.detections || [];
      boxesRef.current = detections;
      scheduleDraw();
    });

    return () => {
      mapTopic.unsubscribe();
      odomTopic.unsubscribe();
      boxesTopic.unsubscribe();
      inspectPlanterTopicRef.current = null;

      if (drawFrameRef.current) {
        window.cancelAnimationFrame(drawFrameRef.current);
      }
    };
    // drawMap reads from refs, so scheduleDraw is intentionally not a dependency.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [ros]);

  useEffect(() => {
    const canvas = canvasRef.current;

    if (!canvas || typeof ResizeObserver === "undefined") {
      scheduleDraw();
      return undefined;
    }

    const observer = new ResizeObserver(() => scheduleDraw());
    observer.observe(canvas);
    scheduleDraw();

    return () => observer.disconnect();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  useEffect(() => {
    selectedBoxIdRef.current = selectedBoxId;
    scheduleDraw();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [selectedBoxId]);

  useEffect(() => {
    selectedOverlayRef.current = selectedOverlay;
    scheduleDraw();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [selectedOverlay]);

  useEffect(() => {
    planterReadingsRef.current = planterReadings;
    selectedTimestampRef.current =
      planterTimeline[visibleTimelineIndex]?.timestamp || null;
    scheduleDraw();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [planterReadings, planterTimeline, visibleTimelineIndex]);

  return (
    <div className="page">
      <section className="heatmap_layout">
        <section className="panel map-status-panel">
          <h3>Overlays</h3>
          {OVERLAY_BUTTONS.map((button) => (
            <button
              key={button.key}
              className={selectedOverlay === button.key ? "overlay-selected" : ""}
              onClick={() => setSelectedOverlay(button.key)}
            >
              {button.label}
            </button>
          ))}
        </section>

        <section className="map-card">
          <div className="map ros-map">
            <canvas
              ref={canvasRef}
              className="ros-map-canvas"
              onClick={handleCanvasClick}
            />
          </div>

          <div className="timeline-control">
            <div className="timeline-control-header">
              <span>Timeline</span>
              <div className="timeline-header-actions">
                <strong>
                  {selectedTimelineTick?.label || "No inspections"}
                </strong>
                <button
                  type="button"
                  className="timeline-clear-button"
                  title="Clear planter data"
                  aria-label="Clear planter data"
                  disabled={planterReadings.length === 0}
                  onClick={clearStoredPlanterData}
                >
                  <Trash2 size={16} aria-hidden="true" />
                </button>
              </div>
            </div>

            <input
              type="range"
              min="0"
              max={latestTimelineIndex}
              step="1"
              value={visibleTimelineIndex}
              disabled={planterTimeline.length === 0}
              onChange={(event) =>
                selectTimelineIndex(Number(event.target.value))
              }
              aria-label="Planter data timeline"
            />

            <div className="timeline-ticks">
              {planterTimeline.map((snapshot) => (
                <span key={snapshot.timestamp}>{snapshot.label}</span>
              ))}
            </div>
          </div>
        </section>
      </section>

      <section className="bottom-panel">
        <section className="panel planter-details map-details">
          <div className="planter-details-info">
            <p>
              <strong>Planter:</strong>{" "}
              {selectedPlanterLabel}
            </p>

            <p>
              <strong>Last Updated:</strong>{" "}
              {selectedPlanter?.lastUpdated || "--"}
            </p>

            <p>
              <strong>Temperature:</strong>{" "}
              {selectedPlanter?.temperature !== undefined
                ? `${formatNumber(selectedPlanter.temperature)} °C`
                : "--"}
            </p>

            <p>
              <strong>Humidity:</strong>{" "}
              {selectedPlanter?.humidity !== undefined
                ? `${selectedPlanter.humidity} %`
                : "--"}
            </p>

            <p>
              <strong>Soil Moisture:</strong>{" "}
              {selectedPlanter?.soilMoisture !== undefined
                ? `${formatNumber(selectedPlanter.soilMoisture)} %`
                : "--"}
            </p>

            <p>
              <strong>Light:</strong>{" "}
              {selectedPlanter?.light !== undefined
                ? `${formatNumber(selectedPlanter.light)} lux`
                : "--"}
            </p>

            <p>
              <strong>CO2:</strong>{" "}
              {selectedPlanter?.co2 !== undefined
                ? `${formatNumber(selectedPlanter.co2)} ppm`
                : "--"}
            </p>

            <p>
              <strong>Flower Count:</strong>{" "}
              {selectedPlanter?.flowerCount ?? "--"}
            </p>

            <p>
              <strong>Flower Color:</strong>{" "}
              {selectedPlanter?.flowerColor || "--"}
            </p>

            <p>
              <strong>Captured Views:</strong>{" "}
              {selectedPlanter?.captureCount ?? "--"}
            </p>

            <p>
              <strong>Number of Pink Flowers:</strong>{" "}
              {selectedPlanter?.pinkFlowerCount ?? "--"}
            </p>

            <p>
              <strong>Number of Red Flowers:</strong>{" "}
              {selectedPlanter?.redFlowerCount ?? "--"}
            </p>

            <p>
              <strong>Number of White Flowers:</strong>{" "}
              {selectedPlanter?.whiteFlowerCount ?? "--"}
            </p>

            <p>
              <strong>Flagged Pests:</strong>{" "}
              {selectedPlanter?.flaggedPests ?? "--"}
            </p>
          </div>

          <button
            className={`inspect-btn ${
              indicativeActive ? "overlay-selected" : ""
            }`}
            disabled={indicativeButtonDisabled}
            onClick={toggleInspectPlanter}
          >
            {indicativeButtonLabel}
          </button>
        </section>

        <EStopButton />
      </section>
    </div>
  );
}

export default DigitalTwin;
