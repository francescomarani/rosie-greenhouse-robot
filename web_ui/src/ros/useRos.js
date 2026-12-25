import { useContext } from "react";
import { RosContext } from "./RosContextValue";

export function useRos() {
  const context = useContext(RosContext);

  if (!context) {
    throw new Error("useRos must be used inside RosProvider");
  }

  return context;
}
