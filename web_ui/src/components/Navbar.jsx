import { useRos } from "../ros/useRos";

function Navbar({ page, setPage }) {
  const { connected } = useRos();

  return (
    <div className="navbar">
      <button
        className={page === "digitalTwin" ? "navbar-selected" : ""}
        onClick={() => setPage("digitalTwin")}
      >
        Digital Twin
      </button>

      <button
        className={page === "teleoperation" ? "navbar-selected" : ""}
        onClick={() => setPage("teleoperation")}
      >
        Teleoperation
      </button>

      <button
        className={page === "diagnostics" ? "navbar-selected" : ""}
        onClick={() => setPage("diagnostics")}
      >
        Diagnostics
      </button>

      <div className="navbar-status">
        <p>
          <strong>ROS Status:</strong> {connected ? "Connected" : "Disconnected"}
        </p>
      </div>
    </div>
  );
}

export default Navbar;
