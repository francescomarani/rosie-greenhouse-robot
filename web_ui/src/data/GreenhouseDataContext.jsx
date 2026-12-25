import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import * as ROSLIB from "roslib";
import { useRos } from "../ros/useRos";
import {
  FSM_MODE_TOPIC,
  GREENHOUSE_SENSOR_DATA_TOPIC,
  INSPECTION_STATUS_TOPIC,
  YOLO_BOUNDING_BOXES_TOPIC,
} from "../ros/rosConfig";
import { GreenhouseDataContext } from "./GreenhouseDataContextValue";

const MAX_CAPTURE_EVENTS = 30;
const SENSOR_SAVE_INTERVAL_MS = 5000;
const PLANTER_READINGS_STORAGE_KEY = "greenhouse.planterReadings.v1";
const EMPTY_COUNTS = {
  insect: 0,
  redFlower: 0,
  whiteFlower: 0,
  pinkFlower: 0,
};
const SENSOR_FIELDS = {
  temperature: "temperature",
  humidity: "humidity",
  light: "light",
  co2: "co2",
  soil_moisture: "soilMoisture",
};

function loadStoredPlanterReadings() {
  try {
    const storedReadings = window.localStorage.getItem(
      PLANTER_READINGS_STORAGE_KEY
    );

    if (!storedReadings) {
      return [];
    }

    const parsedReadings = JSON.parse(storedReadings);
    return Array.isArray(parsedReadings) ? parsedReadings : [];
  } catch {
    return [];
  }
}

function parseActiveBoxId(mode) {
  const rawMode = (mode || "").trim();

  if (
    !/^Patrolling;\s*Box\s+/i.test(rawMode) &&
    !/^Indicative Control:\s*Inspecting Box\s+/i.test(rawMode)
  ) {
    return null;
  }

  const match = rawMode.match(/Box\s+(\d+)/i);
  return match ? Number(match[1]) : null;
}

function parseSensorData(rawMessage) {
  const rawData = (rawMessage || "").trim();

  if (!rawData || rawData === "-1" || /^Error:/i.test(rawData)) {
    return null;
  }

  const dataMatch = rawData.match(/\bData:\s*(\{.*\})\s*$/);
  if (!dataMatch) {
    return null;
  }

  const sensorData = {};

  Object.entries(SENSOR_FIELDS).forEach(([sourceField, targetField]) => {
    const valueMatch = dataMatch[1].match(
      new RegExp(
        `['"]?${sourceField}['"]?\\s*:\\s*` +
          `(-?(?:\\d+\\.?\\d*|\\.\\d+)(?:[eE][+-]?\\d+)?)`
      )
    );

    if (!valueMatch) {
      return;
    }

    const value = Number(valueMatch[1]);
    if (Number.isFinite(value)) {
      sensorData[targetField] =
        targetField === "soilMoisture" && value <= 1 ? value * 100 : value;
    }
  });

  return Object.keys(sensorData).length > 0 ? sensorData : null;
}

function getLatestPlanterReading(readings, planterId) {
  for (let index = readings.length - 1; index >= 0; index -= 1) {
    if (readings[index].planterId === planterId) {
      return readings[index];
    }
  }

  return null;
}

function sensorValuesChanged(previousReading, sensorData) {
  return Object.entries(sensorData).some(
    ([field, value]) => previousReading?.[field] !== value
  );
}

function dominantFlowerColor(counts) {
  const flowers = [
    ["Red", counts.redFlower],
    ["White", counts.whiteFlower],
    ["Pink", counts.pinkFlower],
  ];
  const dominant = flowers.reduce(
    (current, candidate) =>
      candidate[1] > current[1] ? candidate : current,
    ["None", 0]
  );

  return dominant[0];
}

function createAccumulator(boxId) {
  return {
    boxId,
    attempts: 0,
    successfulCaptures: 0,
    counts: { ...EMPTY_COUNTS },
    captureTimestamps: [],
  };
}

export function GreenhouseDataProvider({ children }) {
  const { ros } = useRos();
  const [fsmMode, setFsmMode] = useState("");
  const [fsmUpdatedAt, setFsmUpdatedAt] = useState(null);
  const [planterReadings, setPlanterReadings] = useState(
    loadStoredPlanterReadings
  );
  const [captureEvents, setCaptureEvents] = useState([]);
  const planterReadingsRef = useRef(planterReadings);
  const activeBoxIdRef = useRef(null);
  const armedCaptureRef = useRef(null);
  const accumulatorRef = useRef(null);
  const lastSensorSaveRef = useRef({});
  const pendingSensorDataRef = useRef({});
  const sensorFlushTimersRef = useRef({});

  const clearPlanterData = useCallback(() => {
    Object.values(sensorFlushTimersRef.current).forEach((timerId) => {
      window.clearTimeout(timerId);
    });

    sensorFlushTimersRef.current = {};
    pendingSensorDataRef.current = {};
    lastSensorSaveRef.current = {};
    armedCaptureRef.current = null;
    accumulatorRef.current = null;
    planterReadingsRef.current = [];
    setPlanterReadings([]);

    try {
      window.localStorage.removeItem(PLANTER_READINGS_STORAGE_KEY);
    } catch {
      // In-memory data is still cleared if browser storage is unavailable.
    }
  }, []);

  useEffect(() => {
    if (!ros) {
      return undefined;
    }

    function addCaptureEvent(level, message, timestamp = new Date()) {
      setCaptureEvents((currentEvents) => [
        {
          id: `${timestamp.getTime()}-${Math.random()}`,
          level,
          message,
          timestamp,
        },
        ...currentEvents,
      ].slice(0, MAX_CAPTURE_EVENTS));
    }

    function resetInspection() {
      armedCaptureRef.current = null;
      accumulatorRef.current = null;
    }

    function appendReading(reading) {
      const nextReadings = [...planterReadingsRef.current, reading];
      planterReadingsRef.current = nextReadings;
      setPlanterReadings(nextReadings);

      persistReadings(nextReadings);
    }

    function persistReadings(readings) {
      try {
        window.localStorage.setItem(
          PLANTER_READINGS_STORAGE_KEY,
          JSON.stringify(readings)
        );
      } catch {
        addCaptureEvent(
          "error",
          "Unable to save greenhouse readings in browser storage"
        );
      }
    }

    function saveSensorSnapshot(boxId) {
      const pendingSensorData = pendingSensorDataRef.current[boxId];
      if (!pendingSensorData) {
        return;
      }

      const previousReading = getLatestPlanterReading(
        planterReadingsRef.current,
        boxId
      );
      if (!sensorValuesChanged(previousReading, pendingSensorData)) {
        delete pendingSensorDataRef.current[boxId];
        return;
      }

      const savedAt = new Date();
      const reading = {
        ...(previousReading || {}),
        ...pendingSensorData,
        planterId: boxId,
        timestamp: previousReading?.timestamp || savedAt.toISOString(),
        lastUpdatedAt: savedAt.toISOString(),
      };

      if (previousReading) {
        const readingIndex = planterReadingsRef.current.lastIndexOf(
          previousReading
        );
        const nextReadings = [...planterReadingsRef.current];
        nextReadings[readingIndex] = reading;
        planterReadingsRef.current = nextReadings;
        setPlanterReadings(nextReadings);
        persistReadings(nextReadings);
      } else {
        appendReading(reading);
      }

      lastSensorSaveRef.current[boxId] = savedAt.getTime();
      delete pendingSensorDataRef.current[boxId];
    }

    const fsmTopic = new ROSLIB.Topic({
      ros,
      name: FSM_MODE_TOPIC,
      messageType: "std_msgs/msg/String",
      throttle_rate: 200,
    });
    const inspectionTopic = new ROSLIB.Topic({
      ros,
      name: INSPECTION_STATUS_TOPIC,
      messageType: "std_msgs/msg/String",
    });
    const yoloTopic = new ROSLIB.Topic({
      ros,
      name: YOLO_BOUNDING_BOXES_TOPIC,
      messageType: "std_msgs/msg/Float32MultiArray",
    });
    const greenhouseSensorTopic = new ROSLIB.Topic({
      ros,
      name: GREENHOUSE_SENSOR_DATA_TOPIC,
      messageType: "std_msgs/msg/String",
    });

    fsmTopic.subscribe((message) => {
      const nextMode = message.data || "";
      setFsmMode(nextMode);
      setFsmUpdatedAt(new Date());

      activeBoxIdRef.current = parseActiveBoxId(nextMode);
    });

    inspectionTopic.subscribe((message) => {
      const status = message.data || "";
      const statusMatch = status.match(
        /^Inspection state:\s*([^|]+?)\s*\|\s*(.+)$/
      );

      if (!statusMatch) {
        return;
      }

      const state = statusMatch[1].trim().toUpperCase();
      const detail = statusMatch[2].trim();

      if (state === "INSIDE_VIEW") {
        const boxId = activeBoxIdRef.current;

        if (boxId === null) {
          armedCaptureRef.current = null;
          addCaptureEvent(
            "error",
            "YOLO capture skipped: /fsm/mode has no active box"
          );
          return;
        }

        if (accumulatorRef.current?.boxId !== boxId) {
          accumulatorRef.current = createAccumulator(boxId);
        }

        accumulatorRef.current.attempts += 1;
        const attempt = accumulatorRef.current.attempts;
        armedCaptureRef.current = { boxId, attempt };
        addCaptureEvent(
          "info",
          `YOLO capture armed for Box ${boxId}, view ${attempt}`
        );
        return;
      }

      armedCaptureRef.current = null;

      if (state === "DONE" && detail === "inspection_complete") {
        const accumulator = accumulatorRef.current;

        if (!accumulator || accumulator.successfulCaptures === 0) {
          addCaptureEvent(
            "error",
            "Inspection completed without captured YOLO data"
          );
          resetInspection();
          return;
        }

        const timestamp = new Date().toISOString();
        const counts = accumulator.counts;
        const previousReading = getLatestPlanterReading(
          planterReadingsRef.current,
          accumulator.boxId
        );
        const reading = {
          ...(previousReading || {}),
          planterId: accumulator.boxId,
          timestamp,
          lastUpdatedAt: timestamp,
          captureCount: accumulator.successfulCaptures,
          attemptedViews: accumulator.attempts,
          captureTimestamps: accumulator.captureTimestamps,
          insectCount: counts.insect,
          redFlowerCount: counts.redFlower,
          whiteFlowerCount: counts.whiteFlower,
          pinkFlowerCount: counts.pinkFlower,
          flowerCount:
            counts.redFlower + counts.whiteFlower + counts.pinkFlower,
          flowerColor: dominantFlowerColor(counts),
          flaggedPests: counts.insect,
        };

        appendReading(reading);

        addCaptureEvent(
          "success",
          `Saved Box ${accumulator.boxId}: ${accumulator.successfulCaptures} captured views`
        );
        resetInspection();
        return;
      }

      if (
        state === "FAILED" ||
        (state === "DONE" && detail !== "inspection_complete")
      ) {
        if (accumulatorRef.current) {
          addCaptureEvent(
            "error",
            `Discarded Box ${accumulatorRef.current.boxId} capture data: ${detail}`
          );
        }
        resetInspection();
      }
    });

    yoloTopic.subscribe((message) => {
      const armedCapture = armedCaptureRef.current;

      if (!armedCapture) {
        return;
      }

      const values = Array.from(message.data || [], Number);
      if (
        values.length !== 4 ||
        values.some((value) => !Number.isFinite(value) || value < 0)
      ) {
        addCaptureEvent(
          "error",
          `YOLO capture rejected for Box ${armedCapture.boxId}: expected four nonnegative counts`
        );
        return;
      }

      const captureCounts = {
        insect: values[0],
        redFlower: values[1],
        whiteFlower: values[2],
        pinkFlower: values[3],
      };

      const accumulator = accumulatorRef.current;
      if (!accumulator || accumulator.boxId !== armedCapture.boxId) {
        armedCaptureRef.current = null;
        return;
      }

      Object.keys(EMPTY_COUNTS).forEach((field) => {
        accumulator.counts[field] += captureCounts[field];
      });

      const capturedAt = new Date();
      accumulator.successfulCaptures += 1;
      accumulator.captureTimestamps.push(capturedAt.toISOString());
      armedCaptureRef.current = null;

      addCaptureEvent(
        "success",
        `Captured Box ${armedCapture.boxId}, view ${armedCapture.attempt}: ` +
          `${captureCounts.insect} insect, ${captureCounts.redFlower} red, ` +
          `${captureCounts.whiteFlower} white, ${captureCounts.pinkFlower} pink`,
        capturedAt
      );
    });

    greenhouseSensorTopic.subscribe((message) => {
      const boxId = activeBoxIdRef.current;
      const sensorData = parseSensorData(message.data);

      if (boxId === null || !sensorData) {
        return;
      }

      const previousReading = getLatestPlanterReading(
        planterReadingsRef.current,
        boxId
      );
      const pendingSensorData = {
        ...(pendingSensorDataRef.current[boxId] || {}),
        ...sensorData,
      };
      pendingSensorDataRef.current[boxId] = pendingSensorData;

      if (!sensorValuesChanged(previousReading, pendingSensorData)) {
        delete pendingSensorDataRef.current[boxId];
        return;
      }

      const receivedAt = new Date();
      const lastSavedAt = lastSensorSaveRef.current[boxId] || 0;
      const elapsed = receivedAt.getTime() - lastSavedAt;

      if (elapsed >= SENSOR_SAVE_INTERVAL_MS) {
        saveSensorSnapshot(boxId);
        return;
      }

      if (!sensorFlushTimersRef.current[boxId]) {
        sensorFlushTimersRef.current[boxId] = window.setTimeout(() => {
          delete sensorFlushTimersRef.current[boxId];
          saveSensorSnapshot(boxId);
        }, SENSOR_SAVE_INTERVAL_MS - elapsed);
      }
    });

    return () => {
      fsmTopic.unsubscribe();
      inspectionTopic.unsubscribe();
      yoloTopic.unsubscribe();
      greenhouseSensorTopic.unsubscribe();
      Object.values(sensorFlushTimersRef.current).forEach((timerId) => {
        window.clearTimeout(timerId);
      });
      sensorFlushTimersRef.current = {};
      pendingSensorDataRef.current = {};
    };
  }, [ros]);

  const value = useMemo(
    () => ({
      fsmMode,
      fsmUpdatedAt,
      planterReadings,
      captureEvents,
      clearPlanterData,
    }),
    [
      captureEvents,
      clearPlanterData,
      fsmMode,
      fsmUpdatedAt,
      planterReadings,
    ]
  );

  return (
    <GreenhouseDataContext.Provider value={value}>
      {children}
    </GreenhouseDataContext.Provider>
  );
}
