import * as ROSLIB from "roslib";
import {
  FSM_GET_PARAMETER_SERVICE_NAMES,
  FSM_PARAMETER_SERVICE_NAMES,
} from "./rosConfig";

const ROS_PARAMETER_BOOL = 1;

function setBooleanParameterOnService(ros, serviceName, parameterName, value) {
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
            name: parameterName,
            value: {
              type: ROS_PARAMETER_BOOL,
              bool_value: value,
            },
          },
        ],
      },
      (response) => {
        const result = response?.results?.[0];

        if (result && result.successful === false) {
          reject(new Error(result.reason || `${parameterName} rejected`));
          return;
        }

        resolve();
      },
      (error) => reject(new Error(String(error)))
    );
  });
}

export async function setBooleanParameter(ros, parameterName, value) {
  if (!ros) {
    throw new Error("ROS is not connected");
  }

  let lastError = null;

  for (const serviceName of FSM_PARAMETER_SERVICE_NAMES) {
    try {
      await setBooleanParameterOnService(ros, serviceName, parameterName, value);
      return;
    } catch (error) {
      lastError = error;
    }
  }

  throw lastError || new Error(`${parameterName} parameter service unavailable`);
}

function getBooleanParameterFromService(ros, serviceName, parameterName) {
  return new Promise((resolve, reject) => {
    const service = new ROSLIB.Service({
      ros,
      name: serviceName,
      serviceType: "rcl_interfaces/srv/GetParameters",
    });

    service.callService(
      { names: [parameterName] },
      (response) => {
        const value = response?.values?.[0];

        if (!value || value.type !== ROS_PARAMETER_BOOL) {
          reject(new Error(`${parameterName} is not a boolean parameter`));
          return;
        }

        resolve(value.bool_value);
      },
      (error) => reject(new Error(String(error)))
    );
  });
}

export async function getBooleanParameter(ros, parameterName) {
  if (!ros) {
    throw new Error("ROS is not connected");
  }

  let lastError = null;

  for (const serviceName of FSM_GET_PARAMETER_SERVICE_NAMES) {
    try {
      return await getBooleanParameterFromService(
        ros,
        serviceName,
        parameterName
      );
    } catch (error) {
      lastError = error;
    }
  }

  throw lastError || new Error(`${parameterName} parameter service unavailable`);
}
