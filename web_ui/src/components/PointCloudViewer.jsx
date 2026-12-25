import { useEffect, useMemo, useRef, useState } from "react";
import * as ROSLIB from "roslib";
import * as THREE from "three";
import { Canvas } from "@react-three/fiber";
import { OrbitControls } from "@react-three/drei";
import { useRos } from "../ros/useRos";
import { LIDAR_YAW_OFFSET_RADIANS, SCAN_TOPIC } from "../ros/rosConfig";

function formatMessageTime(message) {
  const stamp = message?.header?.stamp;

  if (!stamp) {
    return "--";
  }

  return `${stamp.sec}.${String(stamp.nanosec || 0).padStart(9, "0")}`;
}

function getIntensityRange(intensities) {
  let min = Infinity;
  let max = -Infinity;

  intensities.forEach((intensity) => {
    if (!Number.isFinite(intensity)) {
      return;
    }

    min = Math.min(min, intensity);
    max = Math.max(max, intensity);
  });

  if (!Number.isFinite(min) || !Number.isFinite(max) || min === max) {
    return null;
  }

  return { min, max };
}

function getIntensityColor(intensity, range) {
  if (!range || !Number.isFinite(intensity)) {
    return [0.15, 0.39, 0.92];
  }

  const ratio = Math.min(
    1,
    Math.max(0, (intensity - range.min) / (range.max - range.min))
  );

  return [
    0.12 + ratio * 0.88,
    0.38 + ratio * 0.44,
    0.96 - ratio * 0.72,
  ];
}

function decodeLaserScan(message) {
  const ranges = message.ranges || [];
  const intensities = message.intensities || [];
  const intensityRange = getIntensityRange(intensities);
  const points = [];
  const colors = [];
  const rangeMin = message.range_min || 0;
  const rangeMax = message.range_max || Infinity;

  // LaserScan is polar data; convert each valid ray into a point on the X/Z plane.
  ranges.forEach((range, index) => {
    if (!Number.isFinite(range) || range < rangeMin || range > rangeMax) {
      return;
    }

    const angle =
      message.angle_min +
      index * message.angle_increment +
      LIDAR_YAW_OFFSET_RADIANS;
    points.push(range * Math.cos(angle), 0, range * Math.sin(angle));
    colors.push(...getIntensityColor(intensities[index], intensityRange));
  });

  return {
    positions: new Float32Array(points),
    colors: new Float32Array(colors),
    count: points.length / 3,
    stamp: formatMessageTime(message),
    status: intensityRange ? "LaserScan + intensity" : "LaserScan",
  };
}

function ForwardArrow() {
  const arrowRef = useRef(null);

  useEffect(() => {
    if (!arrowRef.current) {
      return;
    }

    arrowRef.current.setDirection(new THREE.Vector3(1, 0, 0));
  }, []);

  return (
    <arrowHelper
      ref={arrowRef}
      args={[
        new THREE.Vector3(1, 0, 0),
        new THREE.Vector3(0, 0.03, 0),
        0.85,
        "#FE5D26",
        0.22,
        0.13,
      ]}
    />
  );
}

function PointSet({ positions, colors }) {
  const geometry = useMemo(() => {
    const bufferGeometry = new THREE.BufferGeometry();
    bufferGeometry.setAttribute(
      "position",
      new THREE.BufferAttribute(positions, 3)
    );
    bufferGeometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));

    return bufferGeometry;
  }, [colors, positions]);

  return (
    <points geometry={geometry}>
      <pointsMaterial size={0.055} sizeAttenuation vertexColors />
    </points>
  );
}

function PointCloudScene({ frame }) {
  return (
    <Canvas camera={{ position: [0, 5.2, 7.5], fov: 55 }}>
      <color attach="background" args={["#f4f4f2"]} />
      <ambientLight intensity={0.8} />
      <ForwardArrow />
      {frame.positions.length > 0 && (
        <PointSet positions={frame.positions} colors={frame.colors} />
      )}
      <OrbitControls makeDefault enableDamping dampingFactor={0.08} />
    </Canvas>
  );
}

function PointCloudViewer() {
  const { ros, connected } = useRos();
  const pausedRef = useRef(false);
  const [paused, setPaused] = useState(false);
  const [frame, setFrame] = useState({
    positions: new Float32Array(),
    colors: new Float32Array(),
    count: 0,
    stamp: "--",
    status: "Waiting",
  });
  const [error, setError] = useState("");
  const displayedStatus = connected
    ? paused
      ? "Paused"
      : frame.status
    : "Disconnected";

  useEffect(() => {
    pausedRef.current = paused;
  }, [paused]);

  useEffect(() => {
    if (!ros) {
      return undefined;
    }

    // Subscribe to /scan and keep only the latest decoded frame in React state.
    const topic = new ROSLIB.Topic({
      ros,
      name: SCAN_TOPIC,
      messageType: "sensor_msgs/msg/LaserScan",
      throttle_rate: 150,
    });

    topic.subscribe((message) => {
      if (pausedRef.current) {
        // Pausing freezes the current visualization without dropping the subscription.
        return;
      }

      try {
        setFrame(decodeLaserScan(message));
        setError("");
      } catch (decodeError) {
        setError(decodeError.message);
      }
    });

    return () => {
      topic.unsubscribe();
    };
  }, [ros]);

  function togglePaused() {
    setPaused((currentPaused) => !currentPaused);
  }

  return (
    <div className="point-cloud-viewer">
      <div className="point-cloud-controls">
        <button
          className={paused ? "overlay-selected" : ""}
          onClick={togglePaused}
        >
          {paused ? "Resume" : "Pause"}
        </button>
      </div>

      <div className="point-cloud-canvas">
        <PointCloudScene frame={frame} />
      </div>

      <div className="point-cloud-status">
        <span>{displayedStatus}</span>
        <span>{frame.count} points</span>
        <span>{frame.stamp}</span>
      </div>

      {error && <p className="point-cloud-error">{error}</p>}
    </div>
  );
}

export default PointCloudViewer;
