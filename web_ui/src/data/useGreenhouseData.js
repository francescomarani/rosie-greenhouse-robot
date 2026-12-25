import { useContext } from "react";
import { GreenhouseDataContext } from "./GreenhouseDataContextValue";

export function useGreenhouseData() {
  const context = useContext(GreenhouseDataContext);

  if (!context) {
    throw new Error(
      "useGreenhouseData must be used inside GreenhouseDataProvider"
    );
  }

  return context;
}
