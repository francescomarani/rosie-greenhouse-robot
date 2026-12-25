const configuredRobotHost = import.meta.env.VITE_ROBOT_HOST || "auto";
const ROBOT_HOST =
  configuredRobotHost === "auto" ? window.location.hostname : configuredRobotHost;

export const ROSBRIDGE_URL = `ws://${ROBOT_HOST}:9090`;

export const MAP_TOPIC = "/map";
export const ODOM_TOPIC = "/odom";
export const BOXES_TOPIC = "/tracked_greenhouse_boxes";
export const CMD_VEL_TOPIC = import.meta.env.VITE_CMD_VEL_TOPIC || "/cmd_vel";
export const INSPECT_PLANTER_TOPIC =
  import.meta.env.VITE_INDICATIVE_BOX_ID_TOPIC || "/indicative_box_id";
export const ESTOP_TOPIC = "/e_stop";
export const SCAN_TOPIC = "/scan";
export const BATTERY_TOPIC = "/io/power/power_watcher";
export const FSM_MODE_TOPIC = "/fsm/mode";
export const INSPECTION_STATUS_TOPIC = "/inspection/status";
export const YOLO_BOUNDING_BOXES_TOPIC = "/yolo/bounding_boxes_data";
export const GREENHOUSE_SENSOR_DATA_TOPIC = "/greenhouse_sensor_data";
export const FSM_PARAMETER_SERVICE_NAMES = [
  "/fsm_node/set_parameters",
];
export const FSM_GET_PARAMETER_SERVICE_NAMES = [
  "/fsm_node/get_parameters",
];
export const PARAMETER_EVENTS_TOPIC = "/parameter_events";
export const TELEOP_PARAMETER = "teleop";
export const INSPECT_PLANT_PARAMETER = "inspect_plant";
export const ARM_TRAJECTORY_TOPIC =
  import.meta.env.VITE_ARM_TRAJECTORY_TOPIC ||
  "/mirte_master_arm_controller/joint_trajectory";

export const BASE_CAMERA_TOPIC =
  import.meta.env.VITE_BASE_CAMERA_TOPIC || "/camera/image_raw";
export const ARM_CAMERA_TOPIC =
  import.meta.env.VITE_ARM_CAMERA_TOPIC || "/mirte/arm_camera/image_raw";
export const ARM_YOLO_CAMERA_TOPIC =
  import.meta.env.VITE_ARM_YOLO_CAMERA_TOPIC ||
  "/yolo/image_with_bounding_boxes";

export const PING_SENSOR_TOPICS = [
  {
    key: "backLeft",
    label: "Back Left",
    topic: import.meta.env.VITE_PING_BACK_LEFT_TOPIC || "/mirte/distance/rear_left",
  },
  {
    key: "backRight",
    label: "Back Right",
    topic:
      import.meta.env.VITE_PING_BACK_RIGHT_TOPIC || "/mirte/distance/rear_right",
  },
];

export const CAMERA_STREAM_HOST = ROBOT_HOST;
export const STREAM_PORT = Number(import.meta.env.VITE_STREAM_PORT || 8080);
export const LIDAR_YAW_OFFSET_RADIANS =
  (Number(import.meta.env.VITE_LIDAR_YAW_OFFSET_DEG || 0) * Math.PI) / 180;

const CAMERA_STREAMS = {
  base: {
    topic: BASE_CAMERA_TOPIC,
    port: STREAM_PORT,
  },
  arm: {
    topic: ARM_CAMERA_TOPIC,
    port: STREAM_PORT,
  },
  armYolo: {
    topic: ARM_YOLO_CAMERA_TOPIC,
    port: STREAM_PORT,
  },
};

export function getCameraStreamUrl(cameraKey) {
  const stream = CAMERA_STREAMS[cameraKey];

  if (!stream) {
    return "";
  }

  return `http://${CAMERA_STREAM_HOST}:${stream.port}/stream?topic=${stream.topic}`;
}
