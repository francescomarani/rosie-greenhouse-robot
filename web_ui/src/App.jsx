import { useState } from "react";
import DigitalTwin from "./pages/DigitalTwin";
import Teleoperation from "./pages/Teleoperation";
import Navbar from "./components/Navbar";
import Diagnostics from "./pages/Diagnostics";
import { RobotControlProvider } from "./controls/RobotControlContext";
import { GreenhouseDataProvider } from "./data/GreenhouseDataContext";
import { RosProvider } from "./ros/RosContext";

import "./App.css";

function App() {
  const [page, setPage] = useState("digitalTwin");
  const [diagnosticsCamera, setDiagnosticsCamera] = useState("base");

  return (
    <RosProvider>
      <RobotControlProvider>
        <GreenhouseDataProvider>
          {/* Keep page selection local until routing becomes necessary. */}
          <Navbar page={page} setPage={setPage} />

          {page === "digitalTwin" && <DigitalTwin />}
          {page === "teleoperation" && <Teleoperation />}
          {page === "diagnostics" && (
            <Diagnostics
              selectedCamera={diagnosticsCamera}
              setSelectedCamera={setDiagnosticsCamera}
            />
          )}
        </GreenhouseDataProvider>
      </RobotControlProvider>
    </RosProvider>
  );
}

export default App;
