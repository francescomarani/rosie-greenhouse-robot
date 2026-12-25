import { useEffect, useMemo, useState } from "react";
import * as ROSLIB from "roslib";
import { ROSBRIDGE_URL } from "./rosConfig";
import { RosContext } from "./RosContextValue";

export function RosProvider({ children }) {
  const [ros] = useState(() => new ROSLIB.Ros({ url: ROSBRIDGE_URL }));
  const [connected, setConnected] = useState(false);
  const [status, setStatus] = useState("Connecting to rosbridge...");

  useEffect(() => {
    // One shared rosbridge connection feeds all page-level publishers/subscribers.
    ros.on("connection", () => {
      setConnected(true);
      setStatus("Connected to rosbridge");
    });

    ros.on("error", (error) => {
      console.log("Rosbridge error:", error);
      setConnected(false);
      setStatus("Rosbridge error");
    });

    ros.on("close", () => {
      setConnected(false);
      setStatus("Rosbridge disconnected");
    });

    return () => {
      ros.close();
    };
  }, [ros]);

  const value = useMemo(
    () => ({
      ros,
      connected,
      status,
      url: ROSBRIDGE_URL,
    }),
    [connected, ros, status]
  );

  return <RosContext.Provider value={value}>{children}</RosContext.Provider>;
}
