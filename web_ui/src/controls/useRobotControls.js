import { useContext } from "react";
import { RobotControlContext } from "./RobotControlContextValue";

export function useRobotControls() {
  const context = useContext(RobotControlContext);

  if (!context) {
    throw new Error("useRobotControls must be used inside RobotControlProvider");
  }

  return context;
}
